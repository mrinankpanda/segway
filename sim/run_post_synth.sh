#!/usr/bin/env bash
# pipeline failures carried through tee
set -euo pipefail

# repo paths resolved from the script location
sim_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
root="$(cd -- "$sim_dir/.." && pwd -P)"
out="$root/synth_out"

if (( $# == 0 )); then
    echo "Usage: bash sim/run_post_synth.sh <standard-cell-model.v> [additional-model.v ...]" >&2
    exit 2
fi

# Questa tools required before opening a run directory
for tool in vlib vlog vsim; do
    if ! command -v "$tool" >/dev/null; then
        echo "$tool is unavailable. Run from a Questa shell (mentor-run on CAE)." >&2
        exit 2
    fi
done

models=()
for model in "$@"; do
    if [[ ! -r "$model" || ! -f "$model" ]]; then
        echo "Cannot read standard-cell model: $model" >&2
        exit 2
    fi
    # absolute model paths for the run directory
    models+=("$(cd -- "$(dirname -- "$model")" && pwd -P)/$(basename -- "$model")")
done

# synthesized netlist required for both simulation modes
if [[ ! -s "$out/Segway.vg" ]]; then
    echo "Missing $out/Segway.vg. Run dc_shell -f synth/synth_segway.tcl first." >&2
    exit 2
fi

# specify timing disabled for functional runs
sim_options=(+nospecify)
if [[ "${SEGWAY_TIMING:-0}" == 1 ]]; then
    if [[ ! -s "$out/Segway.sdf" ]]; then
        echo "Missing $out/Segway.sdf for the timing run." >&2
        exit 2
    fi
    # maximum SDF delays on the synthesized DUT instance
    sim_options=(-sdfmax "/Segway_gate_tb/iDUT=$out/Segway.sdf")
fi

# separate Questa library and logs per run
run_dir="$(mktemp -d "$out/gate_run.XXXXXX")"
echo "Gate simulation logs: $run_dir"
cd "$run_dir"

vlib work
# Verilog cell models and netlist compiled before the SV testbench
vlog -work work "${models[@]}" "$out/Segway.vg" 2>&1 | tee compile.log
vlog -sv -work work "$sim_dir/Segway_gate_tb.sv" 2>&1 | tee -a compile.log

# 1 ps simulation precision for SDF delay annotation
vsim -c -t 1ps -onfinish stop "${sim_options[@]}" work.Segway_gate_tb \
    -do 'onerror {quit -code 1}; run -all; quit -code 0' 2>&1 | tee sim.log

# timing violations possible with zero exit status
if ! grep -Eq '^([#][[:space:]]*)?SEGWAY GATE TEST PASSED[[:space:]]*$' sim.log \
    || grep -Eiq '\*\* (error|fatal)|timing violation' sim.log; then
    echo "Gate simulation failed or did not reach the pass marker. See $run_dir/sim.log." >&2
    exit 1
fi
echo "Gate simulation passed."
