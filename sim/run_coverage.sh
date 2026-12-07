#!/bin/bash

set -e
set -o pipefail

# Load Mentor environment if not already available
if ! command -v vlib >/dev/null 2>&1; then
    module load mentor/suite
    exec mentor-run bash "$0" "$@"
fi

# Navigate to project root
cd "$(dirname "$0")/.."

# Create separate coverage directory and library
mkdir -p coverage
cd coverage

if [ ! -d work ]; then
    vlib work
fi

# Compile RTL with code coverage enabled
vlog -sv +cover=bcesft ../rtl/*.sv

# Compile simulation models
vlog -sv +incdir+../sim ../sim/ADC128S_FC.sv \
    ../sim/SPI_ADC128S.sv ../sim/SegwayModel.sv

# Compile testbench
vlog -sv +incdir+../sim ../sim/UART_tx.sv ../sim/Segway_tb.sv

# Run test suite and generate coverage reports
vsim -c -coverage -voptargs="+acc" work.Segway_tb \
    -do "coverage save -onexit Segway_coverage.ucdb; run -all; coverage report -summary; coverage report -details -output Segway_coverage_report.txt; quit -f" \
    | tee Segway_coverage.log

# Verify all tests passed
grep -q "ALL SEGWAY TESTS PASSED" Segway_coverage.log

echo "Code coverage analysis completed successfully."
