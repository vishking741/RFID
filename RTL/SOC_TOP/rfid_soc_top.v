`timescale 1ns / 1ps

`include "config_build.vh"

module rfid_soc_top (
    `ifdef RFID_FPGA
    input  wire        board_clk, // Raw external clock (100 Mhz)
    `elsif RFID_ASIC
    input wire         asic_clk,
    `endif
    
    input  wire        ext_reset, // Raw external reset (acitve High)

    // --- Standard PicoSoC IO ---
    output wire        ser_tx,
    input  wire        ser_rx,
    
    // --- FPGA-Safe Standard SPI Flash ---
    output wire        flash_csb,
    inout  wire [ 3:0] flash_io, // 4-bit Bidirectional QSPI bus

    // --- Custom RFID IO ---
    output wire        afe_spi_clk,
    output wire        afe_spi_mosi,
    input  wire        afe_spi_miso,
    output wire [ 1:0] afe_spi_ss,
    input  wire [ 7:0] gpio_in,
    output wire [ 7:0] gpio_out
);
    // =========================================================================
    // COMMON SIGNALS 
    // =========================================================================
    wire clk;            // Internal system clock
    wire flash_clk;      // Flash SCK from PicoSoC
    wire wdt_reset_out;
    wire safe_mode;
    wire ext_resetn   = ~ext_reset;
    wire async_resetn;   // Driven in the target-specific block

    // =========================================================================
    // 0. TARGET-SPECIFIC: CLOCK, FLASH CLOCK PRIMITIVE, RESET CONDITION
    // =========================================================================
    `ifdef RFID_FPGA
        wire clk_locked;
        
        clk_wiz_0 u_clock_divider (
            .clk_in1 (board_clk),
            .clk_out1(clk),
            .reset   (1'b0),
            .locked  (clk_locked)
        );

        STARTUPE2 #(
            .PROG_USR("FALSE"),
            .SIM_CCLK_FREQ(10.0)
        ) STARTUPE2_inst (
            .CFGCLK(), .CFGMCLK(), .EOS(), .PREQ(),
            .CLK(1'b0),
            .GSR(1'b0),
            .GTS(1'b0),
            .KEYCLEARB(1'b1),
            .PACK(1'b0),
            .USRCCLKO(flash_clk),
            .USRCCLKTS(1'b0),
            .USRDONEO(1'b1),
            .USRDONETS(1'b1)
        );

        assign async_resetn = ext_resetn && clk_locked && !wdt_reset_out;

    `elsif RFID_ASIC
     // ASIC: intentionally empty for now.
    `endif
    
    // =========================================================================
    // 1. RESET SYNCHRONIZER 
    // -------------------------------------------------------------------------
    (* ASYNC_REG = "TRUE" *) reg reset_sync_1;
    (* ASYNC_REG = "TRUE" *) reg reset_sync_2;

    always @(posedge clk or negedge async_resetn) begin
       if (!async_resetn) begin
          reset_sync_1 <= 1'b0;
          reset_sync_2 <= 1'b0;
       end else begin
          reset_sync_1 <= 1'b1;
          reset_sync_2 <= reset_sync_1;
       end
    end

    wire sys_resetn = reset_sync_2;
    
    // =========================================================================
    // 2. QSPI FLASH TRI-STATE ROUTING
    // =========================================================================
    wire flash_io0_oe, flash_io0_do, flash_io0_di;
    wire flash_io1_oe, flash_io1_do, flash_io1_di;
    wire flash_io2_oe, flash_io2_do, flash_io2_di;
    wire flash_io3_oe, flash_io3_do, flash_io3_di;

    // Drive the physical pin if Output Enable (oe) is high, otherwise high-impedance (Z)
    assign flash_io[0] = flash_io0_oe ? flash_io0_do : 1'bz;
    assign flash_io[1] = flash_io1_oe ? flash_io1_do : 1'bz;
    assign flash_io[2] = flash_io2_oe ? flash_io2_do : 1'bz;
    assign flash_io[3] = flash_io3_oe ? flash_io3_do : 1'bz;

    // Always route the physical pin state back to the Data In (di) lines
    assign flash_io0_di = flash_io[0];
    assign flash_io1_di = flash_io[1];
    assign flash_io2_di = flash_io[2];
    assign flash_io3_di = flash_io[3];

    // =========================================================================
    // 3. PICOSOC CORE INSTANTIATION
    // =========================================================================
    wire        iomem_valid, iomem_instr, iomem_ready;
    wire [ 3:0] iomem_wstrb;
    wire [31:0] iomem_addr, iomem_wdata, iomem_rdata;
    
    // IRQ Routing mapped to the explicit ports of picosoc.v
    wire spi_irq;    // Routed to irq_5
    wire timer_irq;  // Routed to irq_6

    picosoc u_picosoc (
        .clk          (clk),
        .resetn       (sys_resetn),
        .ser_tx       (ser_tx),
        .ser_rx       (ser_rx),
        .flash_csb    (flash_csb),
        .flash_clk    (flash_clk),
        
        // Internal Tri-State signals routed to the 1-bit SPI logic above
        .flash_io0_oe (flash_io0_oe), .flash_io0_do (flash_io0_do), .flash_io0_di (flash_io0_di),
        .flash_io1_oe (flash_io1_oe), .flash_io1_do (flash_io1_do), .flash_io1_di (flash_io1_di),
        .flash_io2_oe (flash_io2_oe), .flash_io2_do (flash_io2_do), .flash_io2_di (flash_io2_di),
        .flash_io3_oe (flash_io3_oe), .flash_io3_do (flash_io3_do), .flash_io3_di (flash_io3_di),

        // Explicit IRQ ports
        .irq_5        (spi_irq),
        .irq_6        (timer_irq),
        .irq_7        (1'b0), // Unused

        .iomem_valid  (iomem_valid),
        .iomem_instr  (iomem_instr),
        .iomem_ready  (iomem_ready),
        .iomem_wstrb  (iomem_wstrb),
        .iomem_addr   (iomem_addr),
        .iomem_wdata  (iomem_wdata),
        .iomem_rdata  (iomem_rdata)
    );
    
    // =========================================================================
    // 4. ADDRESS DECODER (Mux & Firewall)
    // =========================================================================
    wire aes_valid, spi_valid, tmr_valid, rng_valid, gpio_valid, wdt_valid;
    wire aes_ready, spi_ready, tmr_ready, rng_ready, gpio_ready, wdt_ready;
    wire [31:0] aes_rdata, spi_rdata, tmr_rdata, rng_rdata, gpio_rdata, wdt_rdata;

    iomem_address_decoder u_decoder (
        .clk         (clk),
        .resetn      (sys_resetn),
        .iomem_valid (iomem_valid),
        .iomem_instr (iomem_instr),
        .iomem_addr  (iomem_addr),
        .iomem_wdata (iomem_wdata),
        .iomem_wstrb (iomem_wstrb),
        .iomem_ready (iomem_ready),
        .iomem_rdata (iomem_rdata),

        .aes_valid (aes_valid),  .aes_ready (aes_ready),  .aes_rdata (aes_rdata),
        .spi_valid (spi_valid),  .spi_ready (spi_ready),  .spi_rdata (spi_rdata),
        .tmr_valid (tmr_valid),  .tmr_ready (tmr_ready),  .tmr_rdata (tmr_rdata),
        .rng_valid (rng_valid),  .rng_ready (rng_ready),  .rng_rdata (rng_rdata),
        .gpio_valid(gpio_valid), .gpio_ready(gpio_ready), .gpio_rdata(gpio_rdata),
        .wdt_valid (wdt_valid),  .wdt_ready (wdt_ready),  .wdt_rdata (wdt_rdata)
    );

    // =========================================================================
    // 5. SECURE PERIPHERALS
    // =========================================================================
    
    aes_unified_picosoc_top u_aes (
        .clk(clk), .reset_n(sys_resetn), 
        .aes_valid(aes_valid), .aes_addr(iomem_addr), .aes_wdata(iomem_wdata), 
        .aes_wstrb(iomem_wstrb), .aes_ready(aes_ready), .aes_rdata(aes_rdata)
    );

    afe_spi_master u_spi (
        .clk(clk), .resetn(sys_resetn),
        .spi_valid(spi_valid), .spi_addr(iomem_addr), .spi_wdata(iomem_wdata), 
        .spi_wstrb(iomem_wstrb), .spi_ready(spi_ready), .spi_rdata(spi_rdata),
        .irq_out(spi_irq),
        .spi_clk(afe_spi_clk), .spi_mosi(afe_spi_mosi), .spi_miso(afe_spi_miso), .spi_ss(afe_spi_ss)
    );

    iomem_timer u_timer (
        .clk         (clk),
        .sys_resetn  (sys_resetn), 
        .timer_valid (tmr_valid),
        .timer_addr  (iomem_addr), .timer_wdata(iomem_wdata), .timer_wstrb(iomem_wstrb),
        .timer_ready (tmr_ready),  .timer_rdata(tmr_rdata),
        .irq_out     (timer_irq)
    );

    iomem_wdt #(
        // Overrides can go here if you don't want the defaults
        // .RST_PULSE_W(16), .DEFAULT_LIMIT(32'h0098_9680), etc.
    ) u_wdt (
        .clk              (clk),
        .ext_resetn       (ext_resetn), 
        .sys_resetn       (sys_resetn), 
        .wdt_valid        (wdt_valid),
        .wdt_addr         (iomem_addr), .wdt_wdata(iomem_wdata), .wdt_wstrb(iomem_wstrb),
        .wdt_ready        (wdt_ready),  .wdt_rdata(wdt_rdata),
        .wdt_reset_out    (wdt_reset_out),
        .safe_mode        (safe_mode)
    );

    iomem_rng u_rng (
        .clk(clk), .resetn(sys_resetn),
        .rng_valid(rng_valid), .rng_addr(iomem_addr), .rng_wdata(iomem_wdata), 
        .rng_wstrb(iomem_wstrb), .rng_ready(rng_ready), .rng_rdata(rng_rdata)
    );

    iomem_gpio u_gpio (
        .clk(clk), .resetn(sys_resetn),
        .gpio_valid(gpio_valid), .gpio_addr(iomem_addr), .gpio_wdata(iomem_wdata), 
        .gpio_wstrb(iomem_wstrb), .gpio_ready(gpio_ready), .gpio_rdata(gpio_rdata),
        .gpio_in(gpio_in), .gpio_out(gpio_out)
    );

endmodule