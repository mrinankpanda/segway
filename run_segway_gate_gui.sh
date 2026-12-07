#!/usr/bin/env bash
set -e

# Run from the repo directory containing sim/ and synth_out/.
module load synopsys/suite
cd "$(mktemp -d tests.XXXXXX)"
library="$HOME/segway/SAED32_lib_RVT"
if [[ ! -d "$library" ]]; then
    library=~jhsiao5/ece551/public/SAED32_lib_RVT
fi
cp -R -- "$library/." SAED32_lib_RVT

# Run the ModelSim commands in its GUI transcript.
exec mentor-run vsim -gui -do '
    onerror {abort}
    vlib work
    vlog -work work ../synth_out/Segway.vg
    vlog -sv -work work ../sim/Segway_gate_tb.sv
    vsim -t 1ns -voptargs=+acc -L SAED32_lib_RVT +notimingchecks -onfinish stop work.Segway_gate_tb
    run -all
'
