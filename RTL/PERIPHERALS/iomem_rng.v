`timescale 1ns / 1ps

/*
 * 32-bit maximal-length LFSR pseudo-random number generator.
 *
 * NOTE:
 *   This is deterministic and is NOT a cryptographically secure random
 *   number generator. It must not be used as the sole entropy source for
 *   cryptographic keys, nonces, or authentication challenges.
 */

module iomem_rng (
    // --- Native PicoSoC Bus Interface ---
    input  wire        clk,
    input  wire        resetn,
    
    input  wire        rng_valid,
    input  wire [31:0] rng_addr,
    input  wire [31:0] rng_wdata,
    input  wire [ 3:0] rng_wstrb,
    
    output wire        rng_ready,
    output wire [31:0] rng_rdata
);

    // --- Native Bus Protocol Translation ---
    wire is_write = (|rng_wstrb);
    wire is_read  = !is_write;

    // Word-aligned address decoding
    wire [7:0] reg_addr = {rng_addr[7:2], 2'b00};

    wire is_seed_addr = (reg_addr == 8'h00);
    wire is_data_addr = (reg_addr == 8'h04);

    // --- Hardware Security Policies (Silent Drop) ---
    // Illegal accesses are ignored but cleanly acknowledged by the bus
    wire safe_write = rng_valid && is_write && is_seed_addr;
    wire safe_read  = rng_valid && is_read  && is_data_addr;

    // --- 1-Cycle / 2-Cycle Handshake Generator ---
    reg read_ack;
    reg read_served; // CRITICAL FIX: Sticky lock prevents oscillation if valid is held
    
    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            read_ack    <= 1'b0;
            read_served <= 1'b0;
        end else begin
            if (!rng_valid) begin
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
    
    // Writes are acknowledged combinationally.
    // Reads are acknowledged one clock after the request is observed.
    assign rng_ready = (rng_valid && is_write) ? 1'b1 : read_ack;

    // --- LFSR Core & Snapshot State ---
    reg [31:0] lfsr_reg;
    reg [31:0] snapshot_reg;
    
    // Continuous Hardware Zero-Recovery
    // Protects against BOTH software zero-writes and physical SEU bit-flips.
    wire lfsr_is_zero = (lfsr_reg == 32'h0000_0000);
    
    // Standard 32-bit maximal length taps (Indices: 31, 21, 1, 0)
    // If state hits 0, lfsr_is_zero=1 naturally recovers it by shifting in a 1.
    wire feedback = lfsr_reg[31] ^ lfsr_reg[21] ^ lfsr_reg[1] ^ lfsr_reg[0] ^ lfsr_is_zero;

    // Combinational mask logic for partial CPU SEED writes
    reg [31:0] next_seed;
    always @(*) begin
        next_seed = lfsr_reg;
        if (rng_wstrb[0]) next_seed[ 7: 0] = rng_wdata[ 7: 0];
        if (rng_wstrb[1]) next_seed[15: 8] = rng_wdata[15: 8];
        if (rng_wstrb[2]) next_seed[23:16] = rng_wdata[23:16];
        if (rng_wstrb[3]) next_seed[31:24] = rng_wdata[31:24];
    end

    // --- Main Synchronous Engine ---
    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            lfsr_reg     <= 32'hACE1_0253; // Default non-zero seed
            snapshot_reg <= 32'h0000_0000;
        end else begin
            
            // 1. Snapshot Capture (Read Pipeline)
            // Latch the fast-moving LFSR state the exact cycle a NEW safe read is detected.
            // Using !read_served ensures it stays frozen even if the CPU holds the bus open.
            if (safe_read && !read_served) begin
                snapshot_reg <= lfsr_reg;
            end
            
            // 2. LFSR Data Path (Write & Shift)
            if (safe_write) begin
                // Directly load the seed. If the CPU writes all zeroes, the 'lfsr_is_zero' 
                // feedback net will automatically heal it on the very next clock cycle.
                lfsr_reg <= next_seed;
            end else begin
                // Free-run shift operations on every other clock cycle
                lfsr_reg <= {lfsr_reg[30:0], feedback};
            end
        end
    end

    // --- Native Read Output Multiplexer ---
    // Default zeroes prevent data leaks (like raw SEED states) on invalid read addresses
    assign rng_rdata = (read_ack && is_data_addr) ? snapshot_reg : 32'h0000_0000;

endmodule