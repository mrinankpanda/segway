proc synthesize_segway {} {
    global env
    # repo and output paths from the script location
    set root [file dirname [file dirname [file normalize [info script]]]]
    set rtl_dir [file join $root rtl]
    set out [file join $root synth_out]
    file mkdir $out

    # explicit course library required for this script
    if {![info exists env(SEGWAY_TARGET_DB)] || $env(SEGWAY_TARGET_DB) eq ""} {
        error "Set SEGWAY_TARGET_DB to the course standard-cell .db before running dc_shell."
    }
    set db $env(SEGWAY_TARGET_DB)
    # absolute library path for a supplied local database
    if {[file isfile $db]} {
        set db [file normalize $db]
    }
    # target cells for mapping and loaded designs for linking
    set_app_var target_library [list $db]
    set_app_var link_library [list * $db]

    # per-process WORK library for independent analysis runs
    set work_path [file join $out dc_work_[pid]]
    file mkdir $work_path
    define_design_lib WORK -path $work_path

    # RTL-only source list without any simulation models
    set rtl_names {
        Segway.sv rst_synch.sv Auth_blk.sv UART_rx.sv
        inert_intf.sv SPI_main.sv inertial_integrator.sv
        balance_cntrl.sv PID.sv SegwayMath.sv steer_en.sv
        A2D_intf.sv mtr_drv.sv PWM11.sv piezo_drv.sv
    }
    set rtl_files [list]
    foreach name $rtl_names {
        set path [file join $rtl_dir $name]
        if {![file isfile $path]} {
            error "Missing RTL source: $path"
        }
        lappend rtl_files $path
    }
    # SystemVerilog analysis before elaborating the hardware top
    if {![analyze -format sverilog -library WORK $rtl_files]} {
        error "RTL analysis failed."
    }
    # hardware timing from Segway's default fast_sim=0
    if {![elaborate Segway -library WORK]} {
        error "Segway elaboration failed."
    }
    current_design Segway
    # reference resolution before the timing constraints
    if {![link]} {
        error "Segway linking failed."
    }

    # unique NAND2X2 for the input drive model
    set drivers [get_lib_cells -quiet */NAND2X2]
    if {[sizeof_collection $drivers] != 1} {
        error "Expected exactly one NAND2X2 in the loaded course technology library."
    }
    set library_name [lindex [split [get_object_name $drivers] /] 0]
    # library unit checks before applying numeric constraints
    redirect -variable lib_report {report_lib $library_name}
    if {![regexp -nocase {Time Unit[ 	]*:[ 	]*1(\.0+)?[ 	]*ns} $lib_report]} {
        error "Expected 1 ns timing units. Inspect report_lib $library_name."
    }
    if {![regexp -nocase {Capacitive Load Unit[ \t]*:[ \t]*([0-9.]+)[ \t]*(ff|pf)} \
            $lib_report match cap_value cap_unit]} {
        error "Could not determine capacitance units. Inspect report_lib $library_name."
    }
    set cap_ff_per_unit $cap_value
    # picofarads converted to femtofarads per library unit
    if {[string equal -nocase $cap_unit pf]} {
        set cap_ff_per_unit [expr {$cap_value * 1000.0}]
    }
    if {$cap_ff_per_unit <= 0} {
        error "Invalid capacitance units in $library_name."
    }
    # 50 fF converted to library capacitance units
    set load [expr {50.0 / $cap_ff_per_unit}]

    set clock_port [get_ports clk]
    # data arrival and drive assumptions off the clock port
    set data_inputs [remove_from_collection [all_inputs] $clock_port]
    # 3 ns clock target with input and output timing margins
    create_clock -name clk -period 3.0 $clock_port
    set_clock_uncertainty 0.15 [get_clocks clk]
    set_input_delay 0.25 -clock clk $data_inputs
    set_driving_cell -lib_cell NAND2X2 -library $library_name $data_inputs
    set_output_delay 0.35 -clock clk [all_outputs]
    set_load $load [all_outputs]
    # estimated top-level wire load and 100 ps transition limit
    set_wire_load_model -name 16000 -library $library_name [current_design]
    set_wire_load_mode top
    set_max_transition 0.10 [current_design]
    # area minimization under the timing constraints
    set_max_area 0

    check_design
    uniquify
    # single high-effort mapping pass with flattening
    if {![compile -ungroup_all -map_effort high]} {
        error "Segway compile failed."
    }
    # flat hierarchy check before netlist export
    if {[sizeof_collection [get_cells -hierarchical -quiet -filter {is_hierarchical == true}]]} {
        error "Expected a flat netlist after compile -ungroup_all."
    }
    # legal names shared by SDF and netlist
    change_names -rules verilog -hierarchy

    # constraint violations and worst setup/hold paths for review
    redirect -file [file join $out constraints.rpt] {report_constraint -all_violators}
    redirect -file [file join $out area.rpt] {report_area}
    redirect -file [file join $out setup.rpt] {report_timing -delay_type max -max_paths 10}
    redirect -file [file join $out hold.rpt] {report_timing -delay_type min -max_paths 10}
    set sdf_path [file join $out Segway.sdf]
    set netlist_path [file join $out Segway.vg]
    # SDF delays paired with the exported Verilog netlist
    if {![write_sdf $sdf_path]} {
        error "Failed to write Segway.sdf."
    }
    if {![write -format verilog -hierarchy -output $netlist_path]} {
        error "Failed to write Segway.vg."
    }
    puts "Wrote $netlist_path and $sdf_path."
}

# nonzero exit on a synthesis error for batch jobs
set_app_var sh_continue_on_error false
if {[catch {synthesize_segway} message]} {
    puts stderr "Synthesis failed: $message"
    exit 1
}
exit 0
