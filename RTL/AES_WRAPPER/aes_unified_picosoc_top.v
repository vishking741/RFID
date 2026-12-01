`timescale 1ns / 1ps
`default_nettype none

/*
 * Unified AES-128 CBC / CMAC subsystem using one Secworks aes_core.
 * STRICT 128-BIT KEY VERSION.
 *
 * Register map (Word-indexed, natively mapped to PicoSoC byte addresses):
 *   Byte Addr | Word Addr | Name       | Function
 *   -----------------------------------------------------------------------------
 *   0x20      | 0x08      | CTRL       | Write: bit0=INIT bit1=NEXT bit2=FINAL(CMAC only)
 *   0x24      | 0x09      | STATUS     | Read: bit0=READY bit1=VALID bit2=ERROR
 *   0x28      | 0x0A      | CONFIG     | bit0=(0=DEC,1=ENC) bit1=RSVD(0) bit2=MODE(0=CBC,1=CMAC)
 *   0x2C      | 0x0B      | FINAL_SIZE | CMAC final block length in bits, 0..128
 *   0x40-0x4C | 0x10-0x13 | KEY0..KEY3 | 128-bit Key material
 *   0x80-0x8C | 0x20-0x23 | BLOCK0..3  | 128-bit Input block
 *   0xC0-0xCC | 0x30-0x33 | RESULT0..3 | 128-bit Output result / Tag
 *   0x100-0x10C|0x40-0x43 | IV0..IV3   | 128-bit Initialization Vector (Chained automatically in CBC)
 *
 * Design Features:
 * - 128-bit Only: 256-bit keys are physically removed. CONFIG bit 1 must be 0.
 * - True byte-enables (wstrb) for all Key/IV/Block registers (memcpy safe).
 * - Strict Context Validation: Rejected commands instantly assert ERROR.
 * - Non-blocking STATUS reads: Polling does not stall the PicoSoC CPU.
 * - Hardware Subkeys: CMAC derives L, K1, and K2 automatically upon INIT.
 */

 // also has key reading from also apart from write the Key have to change 

module aes_unified_picosoc_top (
    input  wire        clk,
    input  wire        reset_n,
    input  wire        aes_valid,
    input  wire [31:0] aes_addr,
    input  wire [31:0] aes_wdata,
    input  wire [ 3:0] aes_wstrb,
    output wire        aes_ready,
    output wire [31:0] aes_rdata
);

    // ---- Internal word-address decoding ----
    localparam [7:0] WORD_ADDR_CTRL       = 8'h08;
    localparam [7:0] WORD_ADDR_STATUS     = 8'h09;
    localparam [7:0] WORD_ADDR_CONFIG     = 8'h0A;
    localparam [7:0] WORD_ADDR_FINAL_SIZE = 8'h0B;
    localparam [7:0] WORD_ADDR_KEY0       = 8'h10;
    localparam [7:0] WORD_ADDR_BLOCK0     = 8'h20;
    localparam [7:0] WORD_ADDR_RESULT0    = 8'h30;
    localparam [7:0] WORD_ADDR_IV0        = 8'h40;

    localparam MODE_CBC  = 1'b0;
    localparam MODE_CMAC = 1'b1;

    localparam [3:0] ST_IDLE           = 4'd0;
    localparam [3:0] ST_CBC_INIT_BUSY  = 4'd1;
    localparam [3:0] ST_CBC_INIT_DONE  = 4'd2;
    localparam [3:0] ST_CBC_NEXT_BUSY  = 4'd3;
    localparam [3:0] ST_CBC_NEXT_DONE  = 4'd4;
    localparam [3:0] ST_CMAC_INIT_BUSY = 4'd5;
    localparam [3:0] ST_CMAC_INIT_DONE = 4'd6;
    localparam [3:0] ST_CMAC_K_BUSY    = 4'd7;
    localparam [3:0] ST_CMAC_K_DONE    = 4'd8;
    localparam [3:0] ST_CMAC_NEXT_BUSY = 4'd9;
    localparam [3:0] ST_CMAC_NEXT_DONE = 4'd10;
    localparam [3:0] ST_CMAC_FIN_BUSY  = 4'd11;
    localparam [3:0] ST_CMAC_FIN_DONE  = 4'd12;

    localparam [127:0] CMAC_RB = 128'h00000000000000000000000000000087;

    // ---- Core Registers ----
    reg [3:0]  state;
    reg [15:0] watchdog_cnt;

    // Strict 128-bit storage
    reg [31:0] key_reg   [0:3];
    reg [31:0] block_reg [0:3];
    reg [31:0] iv_reg    [0:3];

    reg        config_encdec, config_mode;
    reg [7:0]  final_size_reg;

    reg [127:0] result_reg, k1_reg, k2_reg;
    reg         cmac_initialized, cbc_initialized;
    reg         status_ready_reg, status_valid_reg, error_reg;
    reg         read_pending;
    reg [7:0]   read_addr;

    // ---- Bus Decode & Signals ----
    wire wrapper_busy = (state != ST_IDLE);
    wire [7:0] word_address = aes_addr[9:2];
    wire is_write = |aes_wstrb;
    wire is_read  = !is_write;
    
    wire         core_ready, core_valid;
    wire [127:0] core_result;

    // Writes are blocked while busy.
    wire write_xfer = aes_valid && is_write && !wrapper_busy;

    // Control validations
    wire low_byte_write = (aes_wstrb == 4'b0001) || (aes_wstrb == 4'b1111);
    
    // Block FSM command decoding if reserved upper bits are dirty during a full-word write
    wire ctrl_reserved_clean = !(aes_wstrb == 4'b1111) || (aes_wdata[31:3] == 29'h0);
    wire ctrl_access = write_xfer && (word_address == WORD_ADDR_CTRL) && low_byte_write && ctrl_reserved_clean;
    
    wire cmd_init    = ctrl_access && (aes_wdata[2:0] == 3'b001);
    wire cmd_next    = ctrl_access && (aes_wdata[2:0] == 3'b010);
    wire cmd_final   = ctrl_access && (aes_wdata[2:0] == 3'b100);
    
    wire ctrl_cmd_valid = cmd_init || cmd_next || cmd_final;
    wire final_size_valid = (final_size_reg <= 8'd128);

    wire [127:0] flat_block = {block_reg[0], block_reg[1], block_reg[2], block_reg[3]};
    wire [127:0] flat_iv    = {iv_reg[0], iv_reg[1], iv_reg[2], iv_reg[3]};
    wire [127:0] flat_key   = {key_reg[0], key_reg[1], key_reg[2], key_reg[3]};

    // ---------------- CMAC Subkeys & Padding Datapath ----------------
    reg [127:0] k1_new, k2_new, cmac_mask, cmac_padded, cmac_tweaked, cmac_block;

    always @* begin
        // K1 = dbl(L), K2 = dbl(K1) over GF(2^128)
        k1_new = {core_result[126:0], 1'b0};
        if (core_result[127]) k1_new = k1_new ^ CMAC_RB;

        k2_new = {k1_new[126:0], 1'b0};
        if (k1_new[127]) k2_new = k2_new ^ CMAC_RB;

        // NIST SP 800-38B bit-padding logic
        if (final_size_reg == 8'd0)          cmac_mask = 128'h0;
        else if (final_size_reg == 8'd128)   cmac_mask = {128{1'b1}};
        else                                 cmac_mask = {128{1'b1}} << (8'd128 - final_size_reg);

        cmac_padded = flat_block & cmac_mask;
        if (final_size_reg < 8'd128) 
            cmac_padded[8'd127 - final_size_reg] = 1'b1; // The '1' bit pad

        cmac_tweaked = (final_size_reg == 8'd128) ? (k1_reg ^ flat_block) : (k2_reg ^ cmac_padded);

        case (state)
            ST_CMAC_INIT_DONE, ST_CMAC_K_BUSY, ST_CMAC_K_DONE: 
                cmac_block = 128'h0; // AES_K(0^128) for L
            ST_IDLE: begin
                if ((config_mode == MODE_CMAC) && cmd_final && cmac_initialized && final_size_valid)
                    cmac_block = result_reg ^ cmac_tweaked;
                else if ((config_mode == MODE_CMAC) && cmd_next && cmac_initialized)
                    cmac_block = result_reg ^ flat_block;
                else
                    cmac_block = 128'h0;
            end
            ST_CMAC_NEXT_BUSY, ST_CMAC_NEXT_DONE: 
                cmac_block = result_reg ^ flat_block;
            ST_CMAC_FIN_BUSY,  ST_CMAC_FIN_DONE:  
                cmac_block = result_reg ^ cmac_tweaked;
            default: 
                cmac_block = 128'h0;
        endcase
    end

    // ---------------- CBC Datapath ----------------
    wire [127:0] cbc_core_block = config_encdec ? (flat_block ^ flat_iv) : flat_block;
    wire [127:0] cbc_result     = config_encdec ? core_result : (core_result ^ flat_iv);
    wire [127:0] cbc_feedback   = config_encdec ? core_result : flat_block;

    // ---------------- Shared Secworks AES Core ----------------

    wire core_encdec = (config_mode == MODE_CMAC) ? 1'b1 : config_encdec; 
    wire core_init   = (state == ST_IDLE) && cmd_init;
    wire core_next   = 
        ((state == ST_IDLE) &&
         ((cmd_next &&
           (((config_mode == MODE_CBC) && cbc_initialized) ||
            ((config_mode == MODE_CMAC) && cmac_initialized))) ||
          (cmd_final &&
           (config_mode == MODE_CMAC) &&
           cmac_initialized &&
           final_size_valid))) ||
        ((state == ST_CMAC_INIT_DONE) &&
         (config_mode == MODE_CMAC) &&
         core_ready);

    aes_core u_shared_aes_math (
        .clk(clk), .reset_n(reset_n),
        .encdec(core_encdec), .init(core_init), .next(core_next), .ready(core_ready),
        .key({flat_key, 128'h0}), .keylen(1'b0), // Secworks key is MSB-aligned for AES-128
        .block((config_mode == MODE_CMAC) ? cmac_block : cbc_core_block),
        .result(core_result), .result_valid(core_valid)
    );

    // ---------------- PicoSoC Bus Reads ----------------
    // CRITICAL: reads are non-blocking so the CPU can poll STATUS without freezing.
    assign aes_ready = (!wrapper_busy && aes_valid && is_write) || (read_pending && aes_valid && is_read);

    always @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            read_pending <= 1'b0;
            read_addr    <= 8'h00;
        end else begin
            if (read_pending) begin
                read_pending <= 1'b0;
            end else if (aes_valid && is_read) begin 
                read_pending <= 1'b1;
                read_addr    <= word_address;
            end
        end
    end

    reg [31:0] read_data_mux;
    always @* begin
        read_data_mux = 32'h0000_0000;
        case (read_addr)
            WORD_ADDR_STATUS:     read_data_mux = {29'h0, error_reg, status_valid_reg, status_ready_reg};
            WORD_ADDR_CONFIG:     read_data_mux = {29'h0, config_mode, 1'b0, config_encdec}; // Bit 1 always 0
            WORD_ADDR_FINAL_SIZE: read_data_mux = {24'h0, final_size_reg};
            WORD_ADDR_RESULT0:    read_data_mux = result_reg[127:96];
            WORD_ADDR_RESULT0+1:  read_data_mux = result_reg[95:64];
            WORD_ADDR_RESULT0+2:  read_data_mux = result_reg[63:32];
            WORD_ADDR_RESULT0+3:  read_data_mux = result_reg[31:0];
            WORD_ADDR_IV0:        read_data_mux = iv_reg[0];
            WORD_ADDR_IV0+1:      read_data_mux = iv_reg[1];
            WORD_ADDR_IV0+2:      read_data_mux = iv_reg[2];
            WORD_ADDR_IV0+3:      read_data_mux = iv_reg[3];
            WORD_ADDR_KEY0:       read_data_mux = key_reg[0];
            WORD_ADDR_KEY0+1:     read_data_mux = key_reg[1];
            WORD_ADDR_KEY0+2:     read_data_mux = key_reg[2];
            WORD_ADDR_KEY0+3:     read_data_mux = key_reg[3];
            default:              read_data_mux = 32'h0000_0000;
        endcase
    end

    assign aes_rdata = (read_pending && aes_valid && is_read) ? read_data_mux : 32'h0000_0000;

    // ---------------- Register File and Execution FSM ----------------
    integer i;
    always @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            for (i = 0; i < 4; i = i + 1) begin
                key_reg[i]   <= 32'h0000_0000;
                block_reg[i] <= 32'h0000_0000;
                iv_reg[i]    <= 32'h0000_0000;
            end
            config_encdec    <= 1'b0;
            config_mode      <= MODE_CBC;
            final_size_reg   <= 8'd0;
            result_reg       <= 128'h0;
            k1_reg           <= 128'h0;
            k2_reg           <= 128'h0;
            cbc_initialized  <= 1'b0;
            cmac_initialized <= 1'b0;
            status_ready_reg <= 1'b1;
            status_valid_reg <= 1'b0;
            error_reg        <= 1'b0;
            state            <= ST_IDLE;
            watchdog_cnt     <= 16'h0000;
        end else begin

            // ---- Validated Register Writes ----
            if (write_xfer) begin
                case (word_address)
                    WORD_ADDR_CTRL: begin
                        if (!low_byte_write || 
                            ((aes_wstrb == 4'b1111) && (aes_wdata[31:3] != 29'h0)) || 
                            !ctrl_cmd_valid) begin
                            
                            status_valid_reg <= 1'b0;
                            error_reg        <= 1'b1;
                        end
                    end
                    
                    WORD_ADDR_CONFIG: begin
                        if (!low_byte_write || 
                            ((aes_wstrb == 4'b1111) && (aes_wdata[31:3] != 29'h0)) || 
                            (aes_wdata[1] == 1'b1)) begin // Strict AES-128: Bit 1 must be 0
                            
                            status_valid_reg <= 1'b0;
                            error_reg        <= 1'b1;
                            cmac_initialized <= 1'b0;
                            cbc_initialized  <= 1'b0;
                        end else begin
                            config_encdec    <= aes_wdata[0];
                            config_mode      <= aes_wdata[2];
                            status_valid_reg <= 1'b0;
                            error_reg        <= 1'b0;
                            cmac_initialized <= 1'b0;
                            cbc_initialized  <= 1'b0;
                        end
                    end
                    
                    WORD_ADDR_FINAL_SIZE: begin
                        if (!low_byte_write || 
                            ((aes_wstrb == 4'b1111) && (aes_wdata[31:8] != 24'h0)) || 
                            (aes_wdata[7:0] > 8'd128)) begin
                            
                            status_valid_reg <= 1'b0;
                            error_reg        <= 1'b1;
                        end else begin
                            final_size_reg   <= aes_wdata[7:0];
                            error_reg        <= 1'b0;
                        end
                    end
                    
                    // Only 4 words explicitly allowed. KEY4..7 hit default error handler.
                    WORD_ADDR_KEY0, WORD_ADDR_KEY0+1, WORD_ADDR_KEY0+2, WORD_ADDR_KEY0+3: begin
                        if (aes_wstrb[0]) key_reg[word_address[1:0]][7:0]   <= aes_wdata[7:0];
                        if (aes_wstrb[1]) key_reg[word_address[1:0]][15:8]  <= aes_wdata[15:8];
                        if (aes_wstrb[2]) key_reg[word_address[1:0]][23:16] <= aes_wdata[23:16];
                        if (aes_wstrb[3]) key_reg[word_address[1:0]][31:24] <= aes_wdata[31:24];
                        
                        cmac_initialized <= 1'b0;
                        cbc_initialized  <= 1'b0;
                        status_valid_reg <= 1'b0;
                    end
                    
                    WORD_ADDR_BLOCK0, WORD_ADDR_BLOCK0+1, WORD_ADDR_BLOCK0+2, WORD_ADDR_BLOCK0+3: begin
                        if (aes_wstrb[0]) block_reg[word_address[1:0]][7:0]   <= aes_wdata[7:0];
                        if (aes_wstrb[1]) block_reg[word_address[1:0]][15:8]  <= aes_wdata[15:8];
                        if (aes_wstrb[2]) block_reg[word_address[1:0]][23:16] <= aes_wdata[23:16];
                        if (aes_wstrb[3]) block_reg[word_address[1:0]][31:24] <= aes_wdata[31:24];
                    end
                    
                    WORD_ADDR_IV0, WORD_ADDR_IV0+1, WORD_ADDR_IV0+2, WORD_ADDR_IV0+3: begin
                        if (aes_wstrb[0]) iv_reg[word_address[1:0]][7:0]   <= aes_wdata[7:0];
                        if (aes_wstrb[1]) iv_reg[word_address[1:0]][15:8]  <= aes_wdata[15:8];
                        if (aes_wstrb[2]) iv_reg[word_address[1:0]][23:16] <= aes_wdata[23:16];
                        if (aes_wstrb[3]) iv_reg[word_address[1:0]][31:24] <= aes_wdata[31:24];
                    end
                    
                    WORD_ADDR_STATUS, WORD_ADDR_RESULT0, WORD_ADDR_RESULT0+1, 
                    WORD_ADDR_RESULT0+2, WORD_ADDR_RESULT0+3: begin
                        // Read-only registers
                        status_valid_reg <= 1'b0;
                        error_reg        <= 1'b1;
                    end
                    
                    default: begin
                        // Rejects KEY4..7 and any undefined addresses
                        status_valid_reg <= 1'b0;
                        error_reg        <= 1'b1;
                    end
                endcase
            end

            // ---- Main Execution FSM ----
            case (state)
                ST_IDLE: begin
                    watchdog_cnt <= 16'h0000;
                    if (cmd_init) begin
                        status_ready_reg <= 1'b0;
                        status_valid_reg <= 1'b0;
                        error_reg        <= 1'b0;
                        cbc_initialized  <= 1'b0;
                        cmac_initialized <= 1'b0;
                        
                        if (config_mode == MODE_CMAC) begin
                            result_reg <= 128'h0; 
                            state      <= ST_CMAC_INIT_BUSY;
                        end else begin
                            state      <= ST_CBC_INIT_BUSY;
                        end
                        
                    end else if (cmd_next) begin
                        status_valid_reg <= 1'b0;
                        if (config_mode == MODE_CMAC) begin
                            if (cmac_initialized) begin 
                                status_ready_reg <= 1'b0;
                                error_reg        <= 1'b0;
                                state            <= ST_CMAC_NEXT_BUSY;
                            end else begin
                                error_reg <= 1'b1; 
                            end
                        end else begin
                            if (cbc_initialized) begin
                                status_ready_reg <= 1'b0;
                                error_reg        <= 1'b0;
                                state            <= ST_CBC_NEXT_BUSY;
                            end else begin
                                error_reg <= 1'b1; 
                            end
                        end
                        
                    end else if (cmd_final) begin
                        status_valid_reg <= 1'b0; 
                        if ((config_mode == MODE_CMAC) && cmac_initialized && final_size_valid) begin
                            status_ready_reg <= 1'b0;
                            error_reg        <= 1'b0;
                            state            <= ST_CMAC_FIN_BUSY;
                        end else begin
                            error_reg <= 1'b1; 
                        end
                    end
                end

                // ---- CBC Execution ----
                ST_CBC_INIT_BUSY: begin
                    if (!core_ready) begin
                        watchdog_cnt <= 16'h0000;
                        state <= ST_CBC_INIT_DONE;
                    end else if (watchdog_cnt == 16'hFFFF) begin
                        status_ready_reg <= 1'b1; status_valid_reg <= 1'b0; error_reg <= 1'b1; 
                        cbc_initialized  <= 1'b0; state <= ST_IDLE;
                    end else begin
                        watchdog_cnt <= watchdog_cnt + 16'd1;
                    end
                end

                ST_CBC_INIT_DONE: begin
                    if (core_ready) begin
                        status_ready_reg <= 1'b1; status_valid_reg <= 1'b0; cbc_initialized <= 1'b1;
                        state <= ST_IDLE;
                    end else if (watchdog_cnt == 16'hFFFF) begin
                        status_ready_reg <= 1'b1; status_valid_reg <= 1'b0; error_reg <= 1'b1; 
                        cbc_initialized  <= 1'b0; state <= ST_IDLE;
                    end else begin
                        watchdog_cnt <= watchdog_cnt + 16'd1;
                    end
                end

                ST_CBC_NEXT_BUSY: begin
                    if (!core_ready) begin
                        watchdog_cnt <= 16'h0000;
                        state <= ST_CBC_NEXT_DONE;
                    end else if (watchdog_cnt == 16'hFFFF) begin
                        status_ready_reg <= 1'b1; status_valid_reg <= 1'b0; error_reg <= 1'b1; 
                        cbc_initialized  <= 1'b0; state <= ST_IDLE;
                    end else begin
                        watchdog_cnt <= watchdog_cnt + 16'd1;
                    end
                end

                ST_CBC_NEXT_DONE: begin
                    if (core_ready && core_valid) begin
                        result_reg <= cbc_result; 
                        iv_reg[0] <= cbc_feedback[127:96]; 
                        iv_reg[1] <= cbc_feedback[95:64];
                        iv_reg[2] <= cbc_feedback[63:32];
                        iv_reg[3] <= cbc_feedback[31:0];
                        status_ready_reg <= 1'b1; status_valid_reg <= 1'b1; error_reg <= 1'b0;
                        state <= ST_IDLE;
                    end else if (watchdog_cnt == 16'hFFFF) begin
                        status_ready_reg <= 1'b1; status_valid_reg <= 1'b0; error_reg <= 1'b1; 
                        cbc_initialized  <= 1'b0; state <= ST_IDLE;
                    end else begin
                        watchdog_cnt <= watchdog_cnt + 16'd1;
                    end
                end

                // ---- CMAC Execution ----
                ST_CMAC_INIT_BUSY: begin
                    if (!core_ready) begin
                        watchdog_cnt <= 16'h0000;
                        state <= ST_CMAC_INIT_DONE;
                    end else if (watchdog_cnt == 16'hFFFF) begin
                        status_ready_reg <= 1'b1; status_valid_reg <= 1'b0; error_reg <= 1'b1; 
                        cmac_initialized <= 1'b0; state <= ST_IDLE;
                    end else begin
                        watchdog_cnt <= watchdog_cnt + 16'd1;
                    end
                end

                ST_CMAC_INIT_DONE: begin
                    if (core_ready) begin
                        watchdog_cnt <= 16'h0000;
                        state <= ST_CMAC_K_BUSY;
                    end else if (watchdog_cnt == 16'hFFFF) begin
                        status_ready_reg <= 1'b1; status_valid_reg <= 1'b0; error_reg <= 1'b1; 
                        cmac_initialized <= 1'b0; state <= ST_IDLE;
                    end else begin
                        watchdog_cnt <= watchdog_cnt + 16'd1;
                    end
                end

                ST_CMAC_K_BUSY: begin
                    if (!core_ready) begin
                        watchdog_cnt <= 16'h0000;
                        state <= ST_CMAC_K_DONE;
                    end else if (watchdog_cnt == 16'hFFFF) begin
                        status_ready_reg <= 1'b1; status_valid_reg <= 1'b0; error_reg <= 1'b1; 
                        cmac_initialized <= 1'b0; state <= ST_IDLE;
                    end else begin
                        watchdog_cnt <= watchdog_cnt + 16'd1;
                    end
                end

                ST_CMAC_K_DONE: begin
                    if (core_ready && core_valid) begin
                        k1_reg           <= k1_new;
                        k2_reg           <= k2_new;
                        result_reg       <= 128'h0;
                        cmac_initialized <= 1'b1;
                        status_ready_reg <= 1'b1; status_valid_reg <= 1'b0; error_reg <= 1'b0;
                        state <= ST_IDLE;
                    end else if (watchdog_cnt == 16'hFFFF) begin
                        status_ready_reg <= 1'b1; status_valid_reg <= 1'b0; error_reg <= 1'b1; 
                        cmac_initialized <= 1'b0; state <= ST_IDLE;
                    end else begin
                        watchdog_cnt <= watchdog_cnt + 16'd1;
                    end
                end

                ST_CMAC_NEXT_BUSY: begin
                    if (!core_ready) begin
                        watchdog_cnt <= 16'h0000;
                        state <= ST_CMAC_NEXT_DONE;
                    end else if (watchdog_cnt == 16'hFFFF) begin
                        status_ready_reg <= 1'b1; status_valid_reg <= 1'b0; error_reg <= 1'b1; 
                        cmac_initialized <= 1'b0; state <= ST_IDLE;
                    end else begin
                        watchdog_cnt <= watchdog_cnt + 16'd1;
                    end
                end

                ST_CMAC_NEXT_DONE: begin
                    if (core_ready && core_valid) begin
                        result_reg <= core_result; 
                        status_ready_reg <= 1'b1; status_valid_reg <= 1'b0; error_reg <= 1'b0;
                        state <= ST_IDLE;
                    end else if (watchdog_cnt == 16'hFFFF) begin
                        status_ready_reg <= 1'b1; status_valid_reg <= 1'b0; error_reg <= 1'b1; 
                        cmac_initialized <= 1'b0; state <= ST_IDLE;
                    end else begin
                        watchdog_cnt <= watchdog_cnt + 16'd1;
                    end
                end

                ST_CMAC_FIN_BUSY: begin
                    if (!core_ready) begin
                        watchdog_cnt <= 16'h0000;
                        state <= ST_CMAC_FIN_DONE;
                    end else if (watchdog_cnt == 16'hFFFF) begin
                        status_ready_reg <= 1'b1; status_valid_reg <= 1'b0; error_reg <= 1'b1; 
                        cmac_initialized <= 1'b0; state <= ST_IDLE;
                    end else begin
                        watchdog_cnt <= watchdog_cnt + 16'd1;
                    end
                end

                ST_CMAC_FIN_DONE: begin
                    if (core_ready && core_valid) begin
                        result_reg <= core_result; 
                        status_ready_reg <= 1'b1; status_valid_reg <= 1'b1; error_reg <= 1'b0;
                        cmac_initialized <= 1'b0; // End of chain context
                        state <= ST_IDLE;
                    end else if (watchdog_cnt == 16'hFFFF) begin
                        status_ready_reg <= 1'b1; status_valid_reg <= 1'b0; error_reg <= 1'b1; 
                        cmac_initialized <= 1'b0; state <= ST_IDLE;
                    end else begin
                        watchdog_cnt <= watchdog_cnt + 16'd1;
                    end
                end

                // ---- Illegal-state recovery ----
                default: begin
                    state            <= ST_IDLE;
                    status_ready_reg <= 1'b1; 
                    status_valid_reg <= 1'b0; 
                    error_reg        <= 1'b1;
                    cbc_initialized  <= 1'b0;
                    cmac_initialized <= 1'b0;
                    watchdog_cnt     <= 16'h0000;
                end
            endcase
        end
    end
endmodule

`default_nettype wire