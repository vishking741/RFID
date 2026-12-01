// ASIC pramaters.
`ifndef RFID_CONFIG_ASIC_VH
`define RFID_CONFIG_ASIC_VH

// picorv32 options ( Need to change them for ASIC )
`define RFID_MEM_WORDS            4096
`define RFID_PROGADDR_RESET       32'h0028_0000
`define RFID_PROGADDR_IRQ         32'h0028_0010

`define RFID_BARREL_SHIFTER       1
`define RFID_ENABLE_MUL           1
`define RFID_ENABLE_DIV           1
`define RFID_ENABLE_FAST_MUL      0
`define RFID_ENABLE_COMPRESSED    1
`define RFID_ENABLE_COUNTERS      1
`define RFID_ENABLE_IRQ_QREGS     0

`endif