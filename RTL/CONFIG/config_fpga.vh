// FPGA-only parameters
`ifndef RFID_CONFIG_FPGA_VH
`define RFID_CONFIG_FPGA_VH

// picorv32 options
`define RFID_MEM_WORDS            4096          // On-chip RAM words (16 KB)
`define RFID_PROGADDR_RESET       32'h0028_0000 // Reset vector, 2.5 MB into flash
`define RFID_PROGADDR_IRQ         32'h0028_0010 // IRQ vector, 16 bytes after reset

`define RFID_BARREL_SHIFTER       1
`define RFID_ENABLE_MUL           1
`define RFID_ENABLE_DIV           1
`define RFID_ENABLE_FAST_MUL      0
`define RFID_ENABLE_COMPRESSED    1
`define RFID_ENABLE_COUNTERS      1
`define RFID_ENABLE_IRQ_QREGS     0

`endif 