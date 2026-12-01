`timescale 1ns / 1ps
/*
 * PicoSoC AFE SPI Master Controller (TRF7970A Optimized)
 *
 * PURPOSE:
 *   Physical SPI transport layer for the TI TRF7970A AFE.
 *
 * IMPORTANT:
 *   This module does not implement the TRF7970A register/FIFO protocol.
 *   Firmware is responsible for generating TRF7970A commands, handling the
 *   AFE IRQ, and interpreting protocol-specific RX data.
 *
 * SPI INTERFACE:
 *   - CPOL = 0
 *   - CPHA = 1
 *   - MSB first
 *   - MOSI changes on SCLK rising edge
 *   - MISO sampled on SCLK falling edge
 *
 * CLOCK:
 *   - System clock = 50 MHz
 *   - f_spi = f_clk / [2 * (ctrl_clkdiv + 1)]
 *   - Default ctrl_clkdiv = 11
 *   - Default SPI frequency ≈ 2.083 MHz
 *   - ctrl_clkdiv is hardware-clamped to a minimum of 9,
 *     guaranteeing >= 200 ns SS setup/hold time per TRF7970A spec.
 *
 * CHIP SELECT:
 *   - SS is software-controlled through ctrl_ss.
 *   - SS remains asserted across continuous FIFO burst transfers.
 *   - Disabling ctrl_en aborts the active transfer and deasserts SS.
 *   - Firmware must respect the TRF7970A minimum SS inactive interval
 *     between separate transactions.
 *
 * FIFOs:
 *   - TX FIFO = 64 bytes
 *   - RX FIFO = 64 bytes
 *   - Supports simultaneous push/pop on full/empty boundaries
 *   - Burst continuation stops before RX overflow
 *   - RX burst continuation requires rx_count < 63 so that the pending
 *     RX push can be committed safely without overflow.
 *
 * REGISTER MAP:
 *   0x00  CTRL       [0]=en, [2:1]=ss, [8]=irq_en, [23:16]=clkdiv
 *   0x04  STATUS     [6:0]=rx_count, [14:8]=tx_count, [3:0]=flags
 *   0x08  TX_DATA    [7:0]=write-only, push byte to TX FIFO
 *   0x0C  RX_DATA    [7:0]=read-only,  pop byte from RX FIFO
 *   0x10  WATERMARK  [6:0]=rx_watermark threshold
 *   0x14  EVENTS     [3:0]=event_stat  (write 1 to clear)
 *
 * EVENTS:
 *   [0] TX_EMPTY
 *       TX FIFO became empty (last byte popped by FSM).
 *   [1] RX_WATERMARK
 *       RX FIFO depth reached or exceeded rx_watermark threshold.
 *   [2] BURST_DONE
 *       TX FIFO was empty at the moment the last RX byte was committed.
 *       Indicates the burst transfer has completed.
 *   [3] RX_OVERFLOW
 *       FSM attempted to push an RX byte while RX FIFO was full
 *       and no simultaneous CPU pop was in progress. Byte is dropped.
 *
 * RX READ SEMANTICS:
 *   This module is full-duplex. During TRF7970A register reads, the RX byte
 *   captured during the command/address phase is don't-care; firmware must
 *   discard it and consume only the subsequent data byte(s).
 *
 * MISO:
 *   External MISO is synchronized through a 2-stage ASYNC_REG pipeline
 *   before being sampled by the FSM shift register.
 */

// RX_OVERFLOW is reserved; current FSM stalls before RX FIFO overflow.

module afe_spi_master (
    // --- Native PicoSoC Bus Interface ---
    input  wire        clk,
    input  wire        resetn,
    
    input  wire        spi_valid,
    input  wire [31:0] spi_addr,
    input  wire [31:0] spi_wdata,
    input  wire [ 3:0] spi_wstrb,
    
    output wire        spi_ready,
    output reg  [31:0] spi_rdata,
    
    // --- Hardware Interrupt (To irq_5 on PicoSoC) ---
    output wire        irq_out,

    // --- SPI Physical Interface ---
    output reg         spi_clk,
    output reg         spi_mosi,
    input  wire        spi_miso,
    output wire [ 1:0] spi_ss     
);

    // --- Native Bus Protocol Translation ---
    wire is_write = (|spi_wstrb);
    wire is_read  = !is_write;

    wire [7:0] reg_addr = {spi_addr[7:2], 2'b00};

    // 1-Cycle Handshake Generator
    reg ready_reg;
    always @(posedge clk or negedge resetn) begin
        if (!resetn) ready_reg <= 1'b0;
        else ready_reg <= spi_valid && !ready_reg;
    end
    assign spi_ready = ready_reg;
    
    wire trans_req = spi_valid && !ready_reg; 

    // --- Hardware Registers ---
    reg        ctrl_en;
    reg [ 1:0] ctrl_ss;
    reg        ctrl_irq_en;
    reg [ 7:0] ctrl_clkdiv;
    
    reg [ 6:0] rx_watermark; 
    reg [ 3:0] event_stat;   // [3]: RX_OVF, [2]: DONE, [1]: RX_WM, [0]: TX_EMPTY
    
    reg        busy;

    // --- 64-Byte Hardware FIFOs ---
    reg [7:0] tx_mem [0:63];
    reg [7:0] rx_mem [0:63];
    
    reg [6:0] tx_count;
    reg [6:0] rx_count;
    reg [5:0] tx_head, tx_tail;
    reg [5:0] rx_head, rx_tail;
    
    wire tx_full  = (tx_count == 7'd64);
    wire tx_empty = (tx_count == 7'd0);
    wire rx_full  = (rx_count == 7'd64);
    wire rx_empty = (rx_count == 7'd0);

    reg fsm_rx_push; // Delayed commit for RX pipeline

    // --- FSM State & Internal Shift Registers ---
    reg [ 1:0] spi_state;
    reg [ 7:0] clk_cnt;
    reg [ 2:0] bit_cnt; 
    reg [ 7:0] tx_shift, rx_shift;

    localparam S_IDLE  = 2'b00;
    localparam S_START = 2'b01;
    localparam S_SHIFT = 2'b10;
    localparam S_DONE  = 2'b11;

    // --- Hardware Security & Boundary Logic ---
    wire ctrl_write   = trans_req && is_write && (reg_addr == 8'h00) && spi_wstrb[0];
    wire slave_active = ctrl_en && ((ctrl_ss == 2'b01) || (ctrl_ss == 2'b10));

    // Combinational evaluation of FSM popping intent to authorize simultaneous TX push/pop
    wire fsm_start_idle = (spi_state == S_IDLE) && !ctrl_write && !tx_empty && slave_active && !rx_full && !fsm_rx_push;
    wire fsm_start_done = (spi_state == S_DONE) && (clk_cnt == ctrl_clkdiv) && !tx_empty && (rx_count < 7'd63) && !rx_full;
    wire tx_pop_now     = fsm_start_idle || fsm_start_done;

    // TX full + simultaneous hardware pop is explicitly allowed based on combinational pop intent
    wire safe_tx_push = trans_req && is_write && (reg_addr == 8'h08) && (!tx_full || tx_pop_now) && spi_wstrb[0];
    wire safe_rx_pop  = trans_req && is_read  && (reg_addr == 8'h0C) && !rx_empty;
    
    // RX push is allowed if there is room OR if room is being made this cycle
    wire rx_can_push  = !rx_full || safe_rx_pop;

    wire [6:0] next_rx = (fsm_rx_push && !safe_rx_pop) ? rx_count + 1 :
                         (!fsm_rx_push && safe_rx_pop) ? rx_count - 1 : rx_count;

    // --- Native Write & Event Logic ---
    wire event_0_set = (tx_count == 7'd1 && tx_pop_now && !safe_tx_push);
    wire event_1_set = (fsm_rx_push && (next_rx >= rx_watermark) && (rx_watermark > 0));
    wire event_2_set = (tx_empty && fsm_rx_push);
    
    // RX Overflow Event Detection (Only trigger if we attempt to push while full and not popping)
    wire rx_push_attempt = (spi_state == S_DONE) && (clk_cnt == ctrl_clkdiv);
    wire event_3_set     = rx_push_attempt && rx_full && !safe_rx_pop;

    assign irq_out = ctrl_irq_en && (|event_stat);

    wire sw_clr_e0 = (trans_req && is_write && reg_addr == 8'h14 && spi_wdata[0] && spi_wstrb[0]);
    wire sw_clr_e1 = (trans_req && is_write && reg_addr == 8'h14 && spi_wdata[1] && spi_wstrb[0]);
    wire sw_clr_e2 = (trans_req && is_write && reg_addr == 8'h14 && spi_wdata[2] && spi_wstrb[0]);
    wire sw_clr_e3 = (trans_req && is_write && reg_addr == 8'h14 && spi_wdata[3] && spi_wstrb[0]);

    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            ctrl_en      <= 1'b0;
            ctrl_ss      <= 2'b00;
            ctrl_irq_en  <= 1'b0;
            ctrl_clkdiv  <= 8'd11; // Defaults to ~2.08 MHz safe operation (at 50 MHz clk)
            rx_watermark <= 7'd0;
            event_stat   <= 4'b0000;
        end else begin
            
            event_stat[0] <= (event_stat[0] & ~sw_clr_e0) | event_0_set;
            event_stat[1] <= (event_stat[1] & ~sw_clr_e1) | event_1_set;
            event_stat[2] <= (event_stat[2] & ~sw_clr_e2) | event_2_set;
            event_stat[3] <= (event_stat[3] & ~sw_clr_e3) | event_3_set;

            if (trans_req && is_write) begin
                case (reg_addr)
                    8'h00: begin
                        if (spi_wstrb[0]) begin
                            ctrl_en <= spi_wdata[0];
                            if (spi_state == S_IDLE && !busy) ctrl_ss <= spi_wdata[2:1]; 
                        end
                        if (spi_wstrb[1]) ctrl_irq_en <= spi_wdata[8];
                        if (spi_wstrb[2] && !busy) begin
                            // Clamp to 9 guarantees (9+1)*20ns = 200ns minimum SS setup/hold time
                            ctrl_clkdiv <= (spi_wdata[23:16] < 8'd9) ? 8'd9 : spi_wdata[23:16];
                        end
                    end
                    8'h10: begin
                        if (spi_wstrb[0]) rx_watermark <= spi_wdata[6:0];
                    end
                    default: ;
                endcase
            end
        end
    end

    // --- FIFO Pointer Management ---
    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            tx_head <= 0; tx_tail <= 0; tx_count <= 0;
            rx_head <= 0; rx_tail <= 0; rx_count <= 0;
        end else if (!ctrl_en) begin
            tx_head <= 0; tx_tail <= 0; tx_count <= 0;
            rx_head <= 0; rx_tail <= 0; rx_count <= 0;
        end else begin
            if (safe_tx_push) tx_mem[tx_head] <= spi_wdata[7:0];
            
            // Uses current-cycle pop intent to execute pointer operations simultaneously
            if (safe_tx_push && !tx_pop_now) begin tx_head <= tx_head + 1; tx_count <= tx_count + 1; end 
            else if (!safe_tx_push && tx_pop_now) begin tx_tail <= tx_tail + 1; tx_count <= tx_count - 1; end 
            else if (safe_tx_push && tx_pop_now) begin tx_head <= tx_head + 1; tx_tail <= tx_tail + 1; end
            
            if (fsm_rx_push) rx_mem[rx_head] <= rx_shift;
            
            if (fsm_rx_push && !safe_rx_pop) begin rx_head <= rx_head + 1; rx_count <= rx_count + 1; end 
            else if (!fsm_rx_push && safe_rx_pop) begin rx_tail <= rx_tail + 1; rx_count <= rx_count - 1; end 
            else if (fsm_rx_push && safe_rx_pop) begin rx_head <= rx_head + 1; rx_tail <= rx_tail + 1; end
        end
    end

    // --- Native Read Multiplexer (Registered Output) ---
    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            spi_rdata <= 32'h0000_0000;
        end else begin
            if (!spi_valid) begin
                spi_rdata <= 32'h0000_0000;
            end else if (trans_req && is_read) begin
                case (reg_addr)
                    8'h00: spi_rdata <= {8'b0, ctrl_clkdiv, 7'b0, ctrl_irq_en, 5'b0, ctrl_ss, ctrl_en};
                    8'h04: spi_rdata <= {8'b0, 1'b0, rx_count, 1'b0, tx_count, 4'b0, rx_full, rx_empty, tx_full, tx_empty};
                    8'h0C: spi_rdata <= safe_rx_pop ? {24'b0, rx_mem[rx_tail]} : 32'h0000_0000;
                    8'h10: spi_rdata <= {25'b0, rx_watermark};
                    8'h14: spi_rdata <= {28'b0, event_stat};
                    default: spi_rdata <= 32'h0000_0000;
                endcase
            end
        end
    end

    // --- SPI Physical Pins ---
    assign spi_ss[0] = ~(ctrl_en && ctrl_ss == 2'b01); 
    assign spi_ss[1] = ~(ctrl_en && ctrl_ss == 2'b10); 

    // Two-stage synchronizer for asynchronous MISO input.
    // ASYNC_REG helps FPGA implementation tools preserve the synchronizer chain.
    (* ASYNC_REG = "TRUE" *) reg miso_sync_1;
    (* ASYNC_REG = "TRUE" *) reg miso_sync_2;
    
    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin miso_sync_1 <= 1'b0; miso_sync_2 <= 1'b0; end 
        else begin miso_sync_1 <= (!slave_active) ? 1'b0 : spi_miso; miso_sync_2 <= miso_sync_1; end
    end

    // --- SPI Continuous Burst FSM ---
    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            spi_state <= S_IDLE; clk_cnt <= 8'h0; bit_cnt <= 3'h0;
            spi_clk <= 1'b0; spi_mosi <= 1'b0; busy <= 1'b0;
            tx_shift <= 8'h0; rx_shift <= 8'h0;
            fsm_rx_push <= 1'b0;
        end else if (!ctrl_en) begin
            spi_state <= S_IDLE; clk_cnt <= 8'h0; bit_cnt <= 3'h0;
            spi_clk <= 1'b0; spi_mosi <= 1'b0; busy <= 1'b0;
            tx_shift <= 8'h0; rx_shift <= 8'h0;
            fsm_rx_push <= 1'b0;
        end else begin
            fsm_rx_push <= 1'b0;

            case (spi_state)
                S_IDLE: begin
                    spi_clk <= 1'b0;
                    if (fsm_start_idle) begin
                        tx_shift   <= tx_mem[tx_tail]; // Load byte without shifting it out prematurely
                        busy       <= 1'b1;
                        clk_cnt    <= 8'h0;
                        spi_state  <= S_START;
                    end
                end

                S_START: begin
                    if (clk_cnt == ctrl_clkdiv) begin
                        clk_cnt   <= 8'h0;
                        bit_cnt   <= 3'd7; 
                        spi_state <= S_SHIFT;
                    end else begin
                        clk_cnt <= clk_cnt + 1'b1;
                    end
                end

                S_SHIFT: begin
                    if (clk_cnt == ctrl_clkdiv) begin
                        clk_cnt <= 8'h0;
                        if (spi_clk == 1'b0) begin
                            // Rising Edge: Shift MOSI (SPI Mode 1 / TRF7970A Compliant)
                            spi_clk  <= 1'b1;
                            spi_mosi <= tx_shift[7];
                            tx_shift <= {tx_shift[6:0], 1'b0};
                        end else begin
                            // Falling Edge: Sample MISO (SPI Mode 1 / TRF7970A Compliant)
                            spi_clk <= 1'b0;
                            rx_shift <= {rx_shift[6:0], miso_sync_2};
                            
                            if (bit_cnt > 0) begin 
                                bit_cnt  <= bit_cnt - 1'b1;
                            end else begin
                                spi_state <= S_DONE;
                            end
                        end
                    end else begin
                        clk_cnt <= clk_cnt + 1'b1;
                    end
                end

                S_DONE: begin
                    if (clk_cnt == ctrl_clkdiv) begin
                        clk_cnt     <= 8'h0;
                        fsm_rx_push <= rx_can_push; 
                        
                        if (fsm_start_done) begin
                            tx_shift   <= tx_mem[tx_tail]; // Load next byte
                            spi_state  <= S_START; 
                        end else begin
                            busy       <= 1'b0;
                            spi_state  <= S_IDLE;
                        end
                    end else begin
                        clk_cnt <= clk_cnt + 1'b1;
                    end
                end
                
                default: spi_state <= S_IDLE;
            endcase
        end
    end
endmodule