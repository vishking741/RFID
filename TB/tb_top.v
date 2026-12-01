//`timescale 1ns / 1ps

//module tb_top;

//    // --- System Signals ---
//    reg clk;
//    reg ext_resetn;

//    // --- SoC Wires ---
//    wire ser_tx;
    
//    // --- Testbench UART Injection Wires ---
//    reg ser_rx_reg = 1'b1; 
//    wire ser_rx = ser_rx_reg;

//    wire flash_csb;
//    wire flash_clk;
//    wire flash_mosi;
//    wire flash_miso;

//    wire afe_spi_clk;
//    wire afe_spi_mosi;
    
//    // --- The 'tri1' Magic for Vivado ---
//    // tri1 automatically acts as a pull-up resistor in simulation. 
//    // If a slave releases the MISO line (1'bz), it safely snaps to 1'b1.
//    tri1 afe_spi_miso; 
//    tri1 flash_io0, flash_io1, flash_io2, flash_io3;

//    wire [1:0] afe_spi_ss;

//    reg  [7:0] gpio_in = 8'hAA; 
//    wire [7:0] gpio_out;

//    // --- Bridge SoC to SPI Flash ---
//    assign flash_io0  = flash_mosi;  // SoC drives MOSI into Flash io0
//    assign flash_miso = flash_io1;   // SoC reads MISO from Flash io1

//    // --- Clock Generation (100 MHz) ---
//    initial begin
//        clk = 0;
//        forever #5 clk = ~clk; 
//    end

//    // --- 1. SoC Instantiation ---
//    rfid_soc_top dut (
//        .clk          (clk),
//        .ext_resetn   (ext_resetn),
//        .ser_tx       (ser_tx),
//        .ser_rx       (ser_rx),
//        .flash_csb    (flash_csb),
//        .flash_clk    (flash_clk),
//        .flash_mosi   (flash_mosi),
//        .flash_miso   (flash_miso),
//        .afe_spi_clk  (afe_spi_clk),
//        .afe_spi_mosi (afe_spi_mosi),
//        .afe_spi_miso (afe_spi_miso),
//        .afe_spi_ss   (afe_spi_ss),
//        .gpio_in      (gpio_in),
//        .gpio_out     (gpio_out)
//    );

//    // --- 2. SPI Flash ROM Instantiation ---
//    spiflash u_flash (
//        .csb  (flash_csb),
//        .clk  (flash_clk),
//        .io0  (flash_io0),
//        .io1  (flash_io1),
//        .io2  (flash_io2),
//        .io3  (flash_io3)
//    );

//    // --- 3. SPI Slave (TRF7964A Dummy) Instantiation ---
//    rfid_tag u_dummy_smartcard (
//        .clk      (clk),      
//        .reset_n  (ext_resetn),
//        .spi_clk  (afe_spi_clk),
//        .spi_mosi (afe_spi_mosi),
//        .spi_ss   (afe_spi_ss[0]), 
//        .spi_miso (afe_spi_miso) 
//    );

//    // --- 4. UART Console Catcher & Injector ---
//    // CRITICAL: 104 cycles (reg_uart_clkdiv) * 10ns = 1040ns per bit
//    localparam BAUD_PERIOD = 1040;
    
//    reg [7:0] uart_char;
//    integer i;
    
//    // UART Catcher (Prints to Console)
//    initial begin
//        forever begin
//            @(negedge ser_tx);        
//            #(BAUD_PERIOD / 2);       
//            if (ser_tx == 1'b0) begin 
//                #(BAUD_PERIOD);       
//                for (i = 0; i < 8; i = i + 1) begin
//                    uart_char[i] = ser_tx;
//                    #(BAUD_PERIOD);
//                end
//                $write("%c", uart_char);
//            end
//        end
//    end

//    // UART Auto-Typer Task (Simulates Keyboard Input)
//    task send_uart_char;
//        input [7:0] char_data;
//        integer b;
//        begin
//            ser_rx_reg = 1'b0; // Start bit
//            #(BAUD_PERIOD);
//            for (b = 0; b < 8; b = b + 1) begin
//                ser_rx_reg = char_data[b];
//                #(BAUD_PERIOD);
//            end
//            ser_rx_reg = 1'b1; // Stop bit
//            #(BAUD_PERIOD);
//        end
//    endtask

//  // --- 5. Smart UART Injection Task ---
//    task wait_and_send_cmd;
//        input [7:0] cmd_char;
//        input [80*8:1] cmd_name; // String description for the console
//        begin
//            // 1. Wait until the CPU enters getchar() and turns on all LEDs
//            wait (gpio_out === 8'hFF);
            
//            // 2. Wait just 1 millisecond for the "Command> " text to finish printing over UART
//            #1000000; 
            
//            // 3. Announce and send the keystroke
//            $display("\n---------------------------------------------------------");
//            $display("[TESTBENCH] System Ready. Injecting '%c' (%0s)", cmd_char, cmd_name);
//            $display("---------------------------------------------------------");
//            send_uart_char(cmd_char);
            
//            // 4. Wait until the CPU accepts the key and turns the LEDs off
//            wait (gpio_out === 8'h00);
//        end
//    endtask

//    // --- 6. Main Simulation Sequence ---
//    initial begin
//        $display("========================================");
//        $display("   STARTING SoC FIRMWARE SIMULATION     ");
//        $display("========================================");

//        // Power-On Reset Sequence (Active Low)
//        ext_resetn = 0;
//        #100;
//        ext_resetn = 1;
        
//        // --- THE AUTOMATED TEST SUITE ---
//        // The testbench will now dynamically pause and wait for the CPU 
//        // to finish processing before sending the next command!

//        // Test 1: Read the SPI Flash ID
//        wait_and_send_cmd(8'h31, "Read SPI Flash ID");
        
//        // Test 2: Read SPI Config Registers
//        wait_and_send_cmd(8'h32, "Read SPI Config Regs");
        
//        // Test 3: Print SPI State
//        wait_and_send_cmd(8'h53, "Print SPI State");

//        // Test 4: Run the CPU Memory Test (Will take a moment!)
//        wait_and_send_cmd(8'h4D, "Run Memtest");
        
//        // Test 5: The Grand Finale (ISO14443-A Mutual Auth)
//        wait_and_send_cmd(8'h41, "Mutual Authentication & Door Unlock");
        
//        // Wait for the CPU to finish Auth and return to the main menu
//        wait (gpio_out === 8'hFF);
//        #1000000; // Let the final menu print out
        
//        $display("\n========================================");
//        $display("   ALL TESTS PASSED / SIMULATION END    ");
//        $display("========================================");
//        $finish;
//    end

//    // --- 7. Vivado Silent Death Debugger ---
//    // (Keep your existing hardware probe here just in case!)
//    initial begin
//        #10;
//        if (u_flash.memory[32'h100000] === 8'hxx) begin
//            $display("\n[FATAL ERROR] Vivado cannot find firmware.hex!");
//            $finish;
//        end
//    end
    
//endmodule

// this tb is for the verification of previous aes_cbc wrapper with all the tests , 


// this new one is with unfied aes wrapper and with rfid_tag (new model for tag with aes)

`timescale 1ns / 1ps

module tb_top;

    // --- System Signals ---
    reg clk;
    reg ext_resetn;

    // --- SoC Wires ---
    wire ser_tx;
    
    // --- Testbench UART Injection Wires ---
    reg ser_rx_reg = 1'b1; 
    wire ser_rx = ser_rx_reg;

    wire flash_csb;
    wire flash_clk;
    wire flash_mosi;
    wire flash_miso;

    wire afe_spi_clk;
    wire afe_spi_mosi;
    
    // --- The 'tri1' Magic for Vivado ---
    // tri1 automatically acts as a pull-up resistor in simulation. 
    // If a slave releases the MISO line (1'bz), it safely snaps to 1'b1.
    tri1 afe_spi_miso; 
    tri1 flash_io0, flash_io1, flash_io2, flash_io3;

    wire [1:0] afe_spi_ss;

    reg  [7:0] gpio_in = 8'hAA; 
    wire [7:0] gpio_out;

    // --- Bridge SoC to SPI Flash ---
    assign flash_io0  = flash_mosi;  // SoC drives MOSI into Flash io0
    assign flash_miso = flash_io1;   // SoC reads MISO from Flash io1

    // --- Clock Generation (100 MHz) ---
    initial begin
        clk = 0;
        forever #5 clk = ~clk; 
    end

    // --- 1. SoC Instantiation ---
    rfid_soc_top dut (
        .clk          (clk),
        .ext_resetn   (ext_resetn),
        .ser_tx       (ser_tx),
        .ser_rx       (ser_rx),
        .flash_csb    (flash_csb),
        .flash_clk    (flash_clk),
        .flash_mosi   (flash_mosi),
        .flash_miso   (flash_miso),
        .afe_spi_clk  (afe_spi_clk),
        .afe_spi_mosi (afe_spi_mosi),
        .afe_spi_miso (afe_spi_miso),
        .afe_spi_ss   (afe_spi_ss),
        .gpio_in      (gpio_in),
        .gpio_out     (gpio_out)
    );

    // --- 2. SPI Flash ROM Instantiation ---
    spiflash u_flash (
        .csb  (flash_csb),
        .clk  (flash_clk),
        .io0  (flash_io0),
        .io1  (flash_io1),
        .io2  (flash_io2),
        .io3  (flash_io3)
    );

    // --- 3. SPI Slave (Smartcard Emulator) Instantiation ---
    rfid_tag u_dummy_smartcard (
        .clk      (clk),      
        .reset_n  (ext_resetn),
        .spi_clk  (afe_spi_clk),
        .spi_mosi (afe_spi_mosi),
        .spi_ss   (afe_spi_ss[0]), 
        .spi_miso (afe_spi_miso) 
    );

    // --- 4. UART Console Catcher & Injector ---
    // CRITICAL: 104 cycles (reg_uart_clkdiv) * 10ns = 1040ns per bit
    localparam BAUD_PERIOD = 1040;
    
    reg [7:0] uart_char;
    integer i;
    
    // UART Catcher (Prints to Console)
    initial begin
        forever begin
            @(negedge ser_tx);        
            #(BAUD_PERIOD / 2);       
            if (ser_tx == 1'b0) begin 
                #(BAUD_PERIOD);       
                for (i = 0; i < 8; i = i + 1) begin
                    uart_char[i] = ser_tx;
                    #(BAUD_PERIOD);
                end
                $write("%c", uart_char);
            end
        end
    end

    // UART Auto-Typer Task (Simulates Keyboard Input)
    task send_uart_char;
        input [7:0] char_data;
        integer b;
        begin
            ser_rx_reg = 1'b0; // Start bit
            #(BAUD_PERIOD);
            for (b = 0; b < 8; b = b + 1) begin
                ser_rx_reg = char_data[b];
                #(BAUD_PERIOD);
            end
            ser_rx_reg = 1'b1; // Stop bit
            #(BAUD_PERIOD);
        end
    endtask

  // --- 5. Smart UART Injection Task ---
    task wait_and_send_cmd;
        input [7:0] cmd_char;
        input [80*8:1] cmd_name; 
        begin
            wait (gpio_out === 8'hFF);
            #1000000; 
            
            $display("\n---------------------------------------------------------");
            $display("[TESTBENCH] System Ready. Injecting '%c' (%0s)", cmd_char, cmd_name);
            $display("---------------------------------------------------------");
            send_uart_char(cmd_char);
            
            wait (gpio_out === 8'h00);
        end
    endtask

    // --- 6. Main Simulation Sequence ---
    initial begin
        $display("========================================");
        $display("   STARTING SoC FIRMWARE SIMULATION     ");
        $display("========================================");

        // Power-On Reset Sequence
        ext_resetn = 0;
        #100;
        ext_resetn = 1;
        
        // --- THE AUTOMATED TEST SUITE ---
        
        // Directly execute the ISO14443-A Mutual Auth & Payload Verification
        wait_and_send_cmd(8'h41, "Mutual Authentication & Door Unlock");
        
        // Wait for the CPU to finish Auth and return to the main menu
        wait (gpio_out === 8'hFF);
        #1000000; 
        
        $display("\n========================================");
        $display("   ISO/IEC 14443-A AUTH COMPLETE        ");
        $display("========================================");
        $finish;
    end

    // --- 7. Vivado Silent Death Debugger ---
    initial begin
        #10;
        if (u_flash.memory[32'h100000] === 8'hxx) begin
            $display("\n[FATAL ERROR] Vivado cannot find firmware.hex!");
            $finish;
        end
    end
    
endmodule