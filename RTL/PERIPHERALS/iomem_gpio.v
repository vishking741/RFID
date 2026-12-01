`timescale 1ns / 1ps

/*
 * PicoSoC 8-Bit GPIO Controller
 *
 * PURPOSE:
 * Provides an 8-bit memory-mapped general-purpose input/output interface
 * for a PicoSoC native memory bus.
 *
 * DESIGN STRUCTURE & FEATURES:
 * - Memory Map:
 *     0x00 : GPIO_OUT (Read/Write)
 *     0x04 : GPIO_IN  (Read-Only)
 *
 * - Input Synchronization:
 *   Uses a standard 2-stage flip-flop synchronizer for asynchronous GPIO
 *   inputs. The ASYNC_REG attribute may be used by FPGA implementation
 *   tools to preserve and optimize the synchronizer chain.
 *
 * - Access Protection:
 *   Unmapped addresses and illegal access types (for example, writes to the
 *   read-only GPIO_IN register) are ignored while still being acknowledged,
 *   preventing the CPU bus transaction from hanging. Read data is cleared
 *   when no valid read transaction is active.
 *
 * - Bus Interface:
 *   Writes are acknowledged in the request cycle. Reads are acknowledged
 *   one clock after the request is observed.
 */

module iomem_gpio (
    // --- Native PicoSoC Bus Interface ---
    input  wire        clk,
    input  wire        resetn,
    
    input  wire        gpio_valid,
    input  wire [31:0] gpio_addr,
    input  wire [31:0] gpio_wdata,
    input  wire [ 3:0] gpio_wstrb,
    
    output wire        gpio_ready,
    output reg  [31:0] gpio_rdata,

    // --- Physical GPIO Pins ---
    output reg  [7:0]  gpio_out, // Mapped to 0x00 (R/W)
    input  wire [7:0]  gpio_in   // Mapped to 0x04 (Read-Only)
);

    // --- Native Bus Protocol Translation ---
    wire is_write = (|gpio_wstrb);
    wire is_read  = !is_write;

    // Word-aligned address decoding
    wire [7:0] reg_addr = {gpio_addr[7:2], 2'b00};

    wire is_out_addr = (reg_addr == 8'h00);
    wire is_in_addr  = (reg_addr == 8'h04);

    // --- Hardware Security Policies (Silent Drop) ---
    wire safe_write = gpio_valid && is_write && is_out_addr;
    wire safe_read  = gpio_valid && is_read  && (is_out_addr || is_in_addr);

    // --- 1-Cycle / 2-Cycle Handshake Generator ---
    reg read_ack;
    reg read_served; // Sticky lock prevents oscillation if valid is held
    
    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            read_ack    <= 1'b0;
            read_served <= 1'b0;
        end else begin
            if (!gpio_valid) begin
                read_ack    <= 1'b0;
                read_served <= 1'b0; // Arm for next transaction
            end else if (is_read && !read_served) begin
                read_ack    <= 1'b1; // Fire acknowledge exactly once
                read_served <= 1'b1; // Lock out re-firing until valid drops
            end else begin
                read_ack    <= 1'b0; // De-assert after 1 cycle
            end
        end
    end
    
    // Writes complete instantly. Reads wait 1 cycle for the pipeline register.
    assign gpio_ready = (gpio_valid && is_write) ? 1'b1 : read_ack;

    // --- Input Synchronization (Metastability Protection) ---
    // ASYNC_REG prevents LUT shifting and forces adjacent placement on FPGAs
    (* ASYNC_REG = "TRUE" *) reg [7:0] sync_in_1;
    (* ASYNC_REG = "TRUE" *) reg [7:0] sync_in_2;

    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            sync_in_1 <= 8'h00;
            sync_in_2 <= 8'h00;
        end else begin
            sync_in_1 <= gpio_in;
            sync_in_2 <= sync_in_1;
        end
    end

    // --- Write Logic (Output Register) ---
    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            gpio_out <= 8'h00; // Safe default state (Disables AFE RF field natively)
        end else begin
            // Proceed only on valid mapped addresses. Illegal writes (to 0x04) are ignored.
            if (safe_write) begin
                // Honor byte strobes for the lowest byte mapping
                if (gpio_wstrb[0]) begin
                    gpio_out <= gpio_wdata[7:0];
                end
            end
        end
    end

    // --- Read Logic (Pipelined Data Capture) ---
    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            gpio_rdata <= 32'h0000_0000;
        end else begin
            if (!gpio_valid) begin
                // Flush bus data immediately when transaction closes
                gpio_rdata <= 32'h0000_0000;
            end else if (safe_read && !read_served) begin
                // Capture data cleanly on the exact cycle read_ack is scheduled
                if (is_out_addr) begin
                    gpio_rdata <= {24'h0, gpio_out};
                end else if (is_in_addr) begin
                    gpio_rdata <= {24'h0, sync_in_2};
                end
            end else if (gpio_valid && is_read && !safe_read) begin
                // Maintain security: Unmapped addresses return solid zero
                gpio_rdata <= 32'h0000_0000;
            end
        end
    end

endmodule