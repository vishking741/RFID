`ifndef RFID_BUILD_CONFIG_VH
`define RFID_BUILD_CONFIG_VH

// Need to run these on TCL console in vivado for updating (Target should be selected)
//set_property verilog_define {RFID_FPGA} [get_filesets sources_1]
//set_property verilog_define {RFID_FPGA} [get_filesets sim_1]

`ifdef RFID_FPGA
    `ifdef RFID_ASIC
        // compile error, Both targets are defined.
        `ERROR_BOTH_RFID_FPGA_AND_RFID_ASIC_DEFINED
    `endif
     `include "config_fpga.vh"
`elsif RFID_ASIC
     `include "config_asic.vh"
`else
        `ERROR_NEITHER_RFID_FPGA_NOR_RFID_ASIC_IS_DEFINED
`endif

`endif