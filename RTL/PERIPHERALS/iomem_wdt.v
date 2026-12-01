`timescale 1ns / 1ps
 
/*
 * PicoSoC Minimal Watchdog Timer (WDT)
 *
 * Detects firmware that stopped making progress and requests a system reset.
 * Intentionally minimal: no BOOT/RUN states, no feed sequences or windows,
 * no software reset, no clock monitoring.
 *
 * Flow:
 *   EXT RESET -> WDT disabled -> firmware sets LIMIT/THRESHOLD -> ENABLE=1 (locked) -> RUN
 *   RUN: valid PET reloads COUNT; timeout -> RESET_COUNT++
 *        below threshold: system reset pulse, CPU restarts (WDT stays enabled)
 *        at threshold:    SAFE_MODE (reset held until ext_resetn)
 *
 * Rules:
 *   1. Firmware-enabled: a hang before the ENABLE write is not supervised, so
 *      enable the WDT as early as practical after reset.
 *   2. ENABLE is one-way (0 -> 1). A later write of 0 is ignored; only ext_resetn clears it.
 *   3. LIMIT and THRESHOLD are writable only while disabled, then locked until ext_resetn.
 *      Zero writes are ignored and do not change the existing value.
 *   4. All persistent WDT state is in the ext_resetn domain, so a WDT-generated system
 *      reset does NOT clear ENABLE, LIMIT, THRESHOLD, RESET_COUNT or SAFE_MODE.
 *      sys_resetn is used by the MMIO handshake/read-data path and to suppress bus
 *      transactions while the system is in reset.
 *   5. RESET_COUNT = WDT recoveries since ext_resetn. A normal PET does NOT clear it.
 *      Example, THRESHOLD=3: failure #1 -> 1, reset; #2 -> 2, reset; #3 -> 3, SAFE_MODE.
 *   6. PET is accepted only when enabled, PET register addressed, full 32-bit write, and
 *      data == PET_MAGIC. A wrong or partial PET is ignored (not a fault).
 *      PET should come from the main firmware health path, not an interrupt handler
 *      that can continue running while the main application is hung.
 *   7. COUNT loads LIMIT and decrements once per clk. Timeout when COUNT == 1 with no
 *      valid PET that cycle, so LIMIT = N gives N clk cycles between reload and timeout.
 *      A valid PET on COUNT == 1 wins over the timeout.
 *   8. SAFE_MODE latches and holds the reset request continuously until ext_resetn.
 *   9. wdt_reset_out is a reset REQUEST. At top level combine it with other sources:
 *          sys_resetn_async = ext_resetn && clk_locked && !wdt_reset_out;
 *      Reset deassertion must be synchronized at system level (not done in this module).
 *  10. The WDT runs from clk; it cannot detect a complete stoppage of that clock.
 *
 * Register map (WDT_BASE = 0x08000000, low-byte offsets):
 *   0x00 CTRL         RW*  bit 0 ENABLE (0 -> 1 only; once enabled, writing 0 is ignored)
 *   0x04 LIMIT        RW*  timeout in clk cycles (writable only while disabled, zero ignored)
 *   0x08 COUNT        RO   current countdown
 *   0x0C PET          WO   write PET_MAGIC to reload COUNT
 *   0x10 RESET_COUNT  RO   WDT recoveries since ext_resetn (saturates at 0xFF)
 *   0x14 THRESHOLD    RW*  timeouts before SAFE_MODE (writable only while disabled, zero ignored)
 *   0x18 STATUS       RO   0 WDT_ENABLE, 1 SAFE_MODE, 2 RESET_ACTIVE, 3 WDT_RESET_SEEN
 *
 * Bus behavior:
 *   Any transaction selected by wdt_valid is acknowledged, so an unmapped offset cannot
 *   stall the PicoRV32 native bus.
 *   - Valid register reads return the register value; unmapped reads return zero.
 *   - Writes to read-only/unmapped offsets, and zero writes to LIMIT/THRESHOLD, are
 *     acknowledged but have no effect.
 *   - Configuration writes and PET require a full 32-bit write.
 *   - During sys_resetn assertion or SAFE_MODE the WDT does not acknowledge transactions;
 *     acceptable because the CPU/system is simultaneously held in reset.
 *   - The top-level decoder should still restrict wdt_valid to the WDT range
 *     (e.g. 0x08000010-0x0800001F).
 *
 * Firmware requirements:
 *   - Program LIMIT and THRESHOLD before writing ENABLE=1; they are locked afterwards.
 *   - PET periodically from the main firmware health/progress path.
 *   - The maximum legitimate interval between PETs (initialization, RFID processing,
 *     AES operations, any long-running operation) must be less than LIMIT.
 *
 * Defaults: DEFAULT_LIMIT = 10,000,000 cycles (200 ms @ 50 MHz),
 *           DEFAULT_THRESHOLD = 3, PET_MAGIC = 0x5A5A5A5A.
 *
 * Integration: system_reset_out is the watchdog's reset request, not the final SoC reset.
 * The top level must combine it with the external/clock-reset sources and provide
 * synchronized reset deassertion.
 */

module iomem_wdt #(
    parameter integer RST_PULSE_W      = 16,
    parameter [31:0]  DEFAULT_LIMIT    = 32'h0098_9680, // 10,000,000 = 200 ms @ 50 MHz
    parameter [7:0]   DEFAULT_THRESHOLD = 8'd3,
    parameter [31:0]  PET_MAGIC        = 32'h5A5A_5A5A
)(
    input  wire        clk,
    input  wire        ext_resetn,   // clears ALL persistent WDT state
    input  wire        sys_resetn,   // system reset from system_reset_out; MMIO read path only

    // Native PicoRV32 / PicoSoC memory-mapped interface
    input  wire        wdt_valid,
    input  wire [31:0] wdt_addr,
    input  wire [31:0] wdt_wdata,
    input  wire [ 3:0] wdt_wstrb,
    output wire        wdt_ready,
    output reg  [31:0] wdt_rdata,

    // Reset/status outputs
    output wire        wdt_reset_out,
    output wire        safe_mode
);

    // ------------------------------------------------------------
    // Constants
    // ------------------------------------------------------------
    localparam [7:0] ADDR_CTRL        = 8'h10,
                     ADDR_LIMIT       = 8'h14,
                     ADDR_COUNT       = 8'h18,
                     ADDR_PET         = 8'h1C,
                     ADDR_RESET_COUNT = 8'h20,
                     ADDR_THRESHOLD   = 8'h24,
                     ADDR_STATUS      = 8'h28;

    // RST_PULSE_W is forced to at least 1; the +1 lets the counter represent RST_PULSE_W
    localparam integer EFFECTIVE_RST_PULSE_W = (RST_PULSE_W < 1) ? 1 : RST_PULSE_W;

    localparam integer RST_BITS = (EFFECTIVE_RST_PULSE_W < 2) ? 1 : $clog2(EFFECTIVE_RST_PULSE_W + 1);

    localparam [RST_BITS-1:0] RST_LOAD = EFFECTIVE_RST_PULSE_W;

    // ------------------------------------------------------------
    // Persistent state (ext_resetn domain)
    // ------------------------------------------------------------
    reg        wdt_enable;
    reg [31:0] wdt_limit;
    reg [31:0] wdt_count;
    reg [7:0]  reset_count;
    reg [7:0]  threshold;
    reg        safe_mode_reg;
    reg        wdt_reset_seen;

    // The reset output uses the single-bit reset_active_reg, not a decode of the
    // multi-bit reset_stretch counter, to avoid decode transition hazards.
    reg [RST_BITS-1:0] reset_stretch;
    reg                reset_active_reg;

    // ------------------------------------------------------------
    // Bus decode
    // ------------------------------------------------------------
    wire       is_write  = |wdt_wstrb;
    wire       is_read   = !is_write;
    wire       full_word = (wdt_wstrb == 4'b1111);
    wire [7:0] reg_addr  = {wdt_addr[7:2], 2'b00};   // 0x05000010 -> 0x10

    wire addr_valid = (reg_addr == ADDR_CTRL)        ||
                      (reg_addr == ADDR_LIMIT)       ||
                      (reg_addr == ADDR_COUNT)       ||
                      (reg_addr == ADDR_PET)         ||
                      (reg_addr == ADDR_RESET_COUNT) ||
                      (reg_addr == ADDR_THRESHOLD)   ||
                      (reg_addr == ADDR_STATUS);

    // bus_sel controls HANDSHAKING (the transaction must always complete, otherwise
    // the CPU can wait forever for mem_ready); addr_valid controls register side
    // effects and read decode.
    wire bus_sel    = wdt_valid && sys_resetn && ext_resetn && !safe_mode_reg;
    wire bus_active = bus_sel && addr_valid;

    wire bus_write = bus_active && is_write;

    // Handshake for ANY selected transaction; invalid offsets are acknowledged but do nothing
    wire ack_write = bus_sel && is_write;
    wire ack_read  = bus_sel && is_read;

    // Config writes and PET are full-word only, so a partial write cannot act as service
    wire wr_ctrl      = bus_write && full_word && (reg_addr == ADDR_CTRL);
    wire wr_limit     = bus_write && full_word && (reg_addr == ADDR_LIMIT);
    wire wr_pet       = bus_write && full_word && (reg_addr == ADDR_PET);
    wire wr_threshold = bus_write && full_word && (reg_addr == ADDR_THRESHOLD);

    wire pet_valid      = wr_pet && wdt_enable && (wdt_wdata == PET_MAGIC);
    wire enable_request = wr_ctrl && wdt_wdata[0] && !wdt_enable;   // one-way enable

    // Writes are acknowledged immediately, reads one clock later (for any selected offset).
    // read_ack is reset by sys_resetn so an in-flight read cannot survive a system reset.
    reg read_ack;

    always @(posedge clk or negedge sys_resetn) begin
        if (!sys_resetn) read_ack <= 1'b0;
        else             read_ack <= ack_read && !read_ack;
    end

    assign wdt_ready = ack_write ? 1'b1 : read_ack;

    // ------------------------------------------------------------
    // Reset outputs: finite pulse (reset_active_reg) or continuous (safe_mode_reg)
    // ------------------------------------------------------------
    assign wdt_reset_out    = reset_active_reg || safe_mode_reg;
    assign safe_mode        = safe_mode_reg;

    // ------------------------------------------------------------
    // Main watchdog logic (ext_resetn domain)
    // Priority: ext reset > SAFE_MODE > reset pulse in progress >
    //           config/enable > PET > countdown/timeout
    // ------------------------------------------------------------
    always @(posedge clk or negedge ext_resetn) begin
        if (!ext_resetn) begin
            wdt_enable       <= 1'b0;
            wdt_limit        <= DEFAULT_LIMIT;
            wdt_count        <= DEFAULT_LIMIT;
            reset_count      <= 8'd0;
            threshold        <= DEFAULT_THRESHOLD;
            safe_mode_reg    <= 1'b0;
            wdt_reset_seen   <= 1'b0;
            reset_stretch    <= {RST_BITS{1'b0}};
            reset_active_reg <= 1'b0;

        end else if (safe_mode_reg) begin
            // Sticky until ext_resetn; reset request held continuously
            reset_active_reg <= 1'b0;
            reset_stretch    <= {RST_BITS{1'b0}};

        end else if (reset_active_reg) begin
            // COUNT stays frozen at the reloaded LIMIT, so the CPU gets a full new interval
            if (reset_stretch > 1) begin
                reset_stretch <= reset_stretch - 1'b1;
            end else begin
                reset_stretch    <= {RST_BITS{1'b0}};
                reset_active_reg <= 1'b0;
            end

        end else begin

            // Configuration only before ENABLE; zero values are ignored
            if (!wdt_enable) begin
                if (wr_limit && (wdt_wdata != 32'd0)) wdt_limit <= wdt_wdata;
                if (wr_threshold && (wdt_wdata[7:0] != 8'd0)) threshold <= wdt_wdata[7:0];
            end

            // One-way enable: no wdt_enable <= 0 path exists in normal operation.
            // LIMIT and ENABLE are expected in separate firmware stores, so the
            // programmed limit is already present here.
            if (enable_request) begin
                wdt_enable <= 1'b1;
                wdt_count  <= wdt_limit;
            end

            if (wdt_enable) begin
                if (pet_valid) begin
                    // Reload; RESET_COUNT is deliberately NOT cleared by PET
                    wdt_count <= wdt_limit;

                end else if (wdt_count > 32'd1) begin
                    wdt_count <= wdt_count - 1'b1;

                end else begin
                    // Timeout: reload so the CPU gets a full interval after reset
                    wdt_count      <= wdt_limit;
                    wdt_reset_seen <= 1'b1;

                    if (reset_count != 8'hFF)       // saturating
                        reset_count <= reset_count + 1'b1;

                    // reset_count holds the OLD value here (threshold=3, old=2 -> Nth
                    // failure -> SAFE_MODE). The <=1 case avoids underflow in (threshold-1).
                    if ((threshold <= 8'd1) ||
                        (reset_count >= (threshold - 8'd1))) begin
                        safe_mode_reg    <= 1'b1;
                        reset_active_reg <= 1'b0;
                        reset_stretch    <= {RST_BITS{1'b0}};
                    end else begin
                        reset_active_reg <= 1'b1;
                        reset_stretch    <= RST_LOAD;
                    end
                end
            end
        end
    end

    // ------------------------------------------------------------
    // Read data (sys_resetn domain; persistent state is only read here)
    // Captured for ANY selected read; the default returns zero for unmapped offsets.
    // ------------------------------------------------------------
    always @(posedge clk or negedge sys_resetn) begin
        if (!sys_resetn) begin
            wdt_rdata <= 32'h0000_0000;
        end else if (ack_read && !read_ack) begin
            case (reg_addr)
                ADDR_CTRL:        wdt_rdata <= {31'd0, wdt_enable};
                ADDR_LIMIT:       wdt_rdata <= wdt_limit;
                ADDR_COUNT:       wdt_rdata <= wdt_count;
                ADDR_RESET_COUNT: wdt_rdata <= {24'd0, reset_count};
                ADDR_THRESHOLD:   wdt_rdata <= {24'd0, threshold};
                ADDR_STATUS:      wdt_rdata <= {28'd0,
                                                wdt_reset_seen,   // 3
                                                reset_active_reg, // 2
                                                safe_mode_reg,    // 1
                                                wdt_enable};      // 0
                default:          wdt_rdata <= 32'h0000_0000;    // PET is write-only
            endcase
        end else if (!wdt_valid) begin
            wdt_rdata <= 32'h0000_0000;                          // clear stale read data
        end
    end

//`ifndef SYNTHESIS
//    // Parameter sanity checks (simulation only)
//    initial begin
//        if (DEFAULT_LIMIT == 32'd0)     $error("iomem_wdt: DEFAULT_LIMIT must be non-zero");
//        if (DEFAULT_THRESHOLD == 8'd0)  $error("iomem_wdt: DEFAULT_THRESHOLD must be non-zero");
//        if (RST_PULSE_W < 1)            $error("iomem_wdt: RST_PULSE_W must be >= 1");
//    end
//`endif

endmodule