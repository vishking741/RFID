# Connections on Physical HW:

Basys3	DLP-7970ABP

JA1 → 9

JA2 → 15

JA3 → 14

JA4 → 7

JA7 → 10

JA8 → 8

# For compiling the program 

Can use either cross compiler if already present / simple xpack risc gcc compiler (simple usage)

For downloading and setting up things for compiler , read compiler_install.txt (step by step explanation)

# Generate memory config file in Vivado (for fw_offset.bin) and this will be programmed into FPGA QSPI Flash

In vivado (Top bar) -> Tools -> Generate memory configuation file (and refer to pdf)

Make sure for the the start address to be (Program reset address) 

# For UART (we need Putty)

download Putty from -> https://www.chiark.greenend.org.uk/~sgtatham/putty/latest.html

And refer to Putty configuration.pdf for detailed steps

# RTL configuration (ASIC/FPGA)

for Vivado (In TCL console)

set_property verilog_define {RFID_FPGA} [get_filesets sources_1]

set_property verilog_define {RFID_FPGA} [get_filesets sim_1]

for ASIC runs 

we will use +define+RFID_FPGA / +define+RFID_ASIC while compiling 

config_build -> validator for the selection (either FPGA / ASIC must or This will flag build error)

config_fpga -> has the parameters for FPGA workflow 

config_asic -> has the parameters for ASIC wrokflow 