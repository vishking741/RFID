`timescale 1ns / 1ps

/*
 * PicoSoC General Purpose Timer
 *
 * 32-bit programmable countdown timer for the PicoSoC native MMIO interface.
 * The watchdog is implemented separately in iomem_wdt.
 *
 * Reset: sys_resetn resets all timer state and the read handshake; firmware must
 * reconfigure the timer after a system reset.
 *
 * Register map (local offsets):
 *   0x00 T_CTRL     bit 0 ENABLE (0 stopped, 1 running)
 *                   bit 1 AUTO_RELOAD (0 one-shot, 1 auto reload)
 *                   bit 2 IRQ_ENABLE (1 = timeout asserts irq_out)
 *                   bits 31:3 reserved, read as zero
 *   0x04 T_RELOAD   32-bit reload value (byte-strobe writable); used by auto-reload
 *                   and start-from-zero
 *   0x08 T_CURRENT  32-bit current countdown (byte-strobe writable, readable any time)
 *   0x0C T_STATUS   bit 0 TIMEOUT (sticky, write 1 to clear); bits 31:1 reserved
 *
 * Operation:
 *   - Countdown N -> N-1 -> ... -> 2 -> 1 -> TIMEOUT. The timeout event occurs on the
 *     clock where the pre-clock T_CURRENT is 1, provided the timer is enabled and
 *     firmware is not writing T_CURRENT or disabling the timer on that cycle.
 *     A value of N therefore gives N clock cycles from load to timeout.
 *   - One-shot (AUTO=0): at timeout TIMEOUT is set, T_CURRENT becomes 0, ENABLE clears.
 *   - Auto-reload (AUTO=1): at timeout TIMEOUT is set, T_CURRENT loads T_RELOAD,
 *     ENABLE stays set.
 *   - ENABLE is not sticky. Enabling with T_CURRENT == 0 loads T_RELOAD (fresh interval).
 *     Disabling freezes T_CURRENT (not cleared or reloaded); re-enabling with a non-zero
 *     T_CURRENT resumes from it.
 *   - A disable write has priority over timeout: with T_CURRENT == 1 and ENABLE=0 written,
 *     no timeout is generated, the timer stops and T_CURRENT stays at 1.
 *   - A T_CURRENT write has priority over countdown (no decrement on that clock).
 *   - Writing T_RELOAD only changes the stored value; it does not load T_CURRENT or
 *     start the timer. To change the active interval, write T_CURRENT or
 *     disable/reconfigure/re-enable.
 *   - T_RELOAD = 0 is legal but not useful: auto-reload/start-from-zero loads zero and the
 *     timer never reaches a normal timeout. Firmware must program a non-zero value.
 *   - TIMEOUT: new_TIMEOUT = (old_TIMEOUT & !clear) | set (SET wins over a same-cycle
 *     clear, so a new timeout is never lost).
 *   - irq_out = TIMEOUT && IRQ_ENABLE (level-sensitive).
 *
 * Bus handshake:
 *   Writes are acknowledged immediately, reads one clock later. The acknowledge path
 *   uses timer_valid/sys_resetn, not addr_valid, so an unmapped access still completes
 *   instead of stalling the PicoRV32 forever. addr_valid gates only register side
 *   effects and read decode. Unmapped read: acknowledged, returns zero. Write to a
 *   read-only/unmapped offset: acknowledged, no side effect.
 *
 * Integration:
 *   - timer_valid must come from the top-level decoder and select only the timer's
 *     address range (e.g. timer_valid = data_req && TIMER_ADDRESS_RANGE). Do not use the
 *     whole 0x05xxxxxx region if the WDT also occupies it; timer and WDT need separate
 *     selects. This module decodes only the low 8 address bits.
 *   - irq_out must be connected to the PicoRV32 interrupt path at top level.
 *   - This module does not generate watchdog resets; reset deassertion synchronization
 *     belongs in the top-level reset logic.
 *   - An enabled timer with T_CURRENT == 1 at a CTRL write may reach the normal timeout
 *     path depending on prior state. Do not rely on a CTRL write as an exact-cycle
 *     timeout operation.
 *
 * Reset state: ENABLE = AUTO = IRQ_EN = TIMEOUT = 0, RELOAD = CURRENT = 0.
 */
 
//  *   - Defensive enabled-at-zero: if the timer is enabled and T_CURRENT == 0 (e.g. firmware
// *     writes T_CURRENT = 0 while running), T_CURRENT is reloaded from T_RELOAD on the next
// *     clock and counting continues. If T_RELOAD is also 0, T_CURRENT stays at 0.

module iomem_timer (
    input  wire        clk,
    input  wire        sys_resetn,

    // Native PicoSoC memory interface
    input  wire        timer_valid,
    input  wire [31:0] timer_addr,
    input  wire [31:0] timer_wdata,
    input  wire [ 3:0] timer_wstrb,
    output wire        timer_ready,
    output reg  [31:0] timer_rdata,

    // Timer interrupt
    output wire        irq_out
);

    localparam [7:0] ADDR_T_CTRL   = 8'h00,
                     ADDR_T_RELOAD = 8'h04,
                     ADDR_T_CURR   = 8'h08,
                     ADDR_T_STAT   = 8'h0C;

    // ------------------------------------------------------------
    // Bus decode
    // ------------------------------------------------------------
    wire       is_write = |timer_wstrb;
    wire       is_read  = !is_write;
    wire [7:0] reg_addr = {timer_addr[7:2], 2'b00};   // BASE + 0x04 -> 8'h04

    wire addr_valid = (reg_addr == ADDR_T_CTRL)   ||
                      (reg_addr == ADDR_T_RELOAD) ||
                      (reg_addr == ADDR_T_CURR)   ||
                      (reg_addr == ADDR_T_STAT);

    // bus_sel controls HANDSHAKING (independent of addr_valid);
    // bus_active controls register SIDE EFFECTS (selected + valid offset)
    wire bus_sel    = timer_valid && sys_resetn;
    wire bus_active = bus_sel && addr_valid;
    wire bus_write  = bus_active && is_write;

    wire ack_write = bus_sel && is_write;
    wire ack_read  = bus_sel && is_read;

    // CTRL bits live in byte lane 0
    wire ctrl_wr_b0  = bus_write && (reg_addr == ADDR_T_CTRL) && timer_wstrb[0];
    wire wr_t_reload = bus_write && (reg_addr == ADDR_T_RELOAD);
    wire wr_t_curr   = bus_write && (reg_addr == ADDR_T_CURR);
    wire wr_t_stat   = bus_write && (reg_addr == ADDR_T_STAT);

    // Reads complete one clock after presentation (any selected offset)
    reg read_ack;

    always @(posedge clk or negedge sys_resetn) begin
        if (!sys_resetn) read_ack <= 1'b0;
        else             read_ack <= ack_read && !read_ack;
    end

    assign timer_ready = ack_write ? 1'b1 : read_ack;

    // ------------------------------------------------------------
    // Timer state and events
    // ------------------------------------------------------------
    reg        t_en, t_auto, t_irq_en, t_timeout;
    reg [31:0] t_reload, t_current;

    // Disable has priority over timeout on the final count
    wire t_disable_cmd = ctrl_wr_b0 && !timer_wdata[0];

    // t_current is the PRE-CLOCK value, so == 1 means this clock is the timeout clock.
    // A direct T_CURRENT write or a simultaneous disable suppresses the expiry.
    wire t_timeout_set = t_en && (t_current == 32'd1) &&
                         !wr_t_curr && !t_disable_cmd;

    // Write-1-to-clear for T_STATUS bit 0
    wire t_timeout_clr = wr_t_stat && timer_wstrb[0] && timer_wdata[0];

    assign irq_out = t_timeout && t_irq_en;

    // ------------------------------------------------------------
    // Main timer state logic
    // ------------------------------------------------------------
    always @(posedge clk or negedge sys_resetn) begin
        if (!sys_resetn) begin
            t_en      <= 1'b0;
            t_auto    <= 1'b0;
            t_irq_en  <= 1'b0;
            t_timeout <= 1'b0;
            t_reload  <= 32'h0000_0000;
            t_current <= 32'h0000_0000;
        end else begin

            // Sticky TIMEOUT; SET wins over a same-cycle clear
            t_timeout <= (t_timeout & ~t_timeout_clr) | t_timeout_set;

            // T_CTRL
            if (ctrl_wr_b0) begin
                t_en     <= timer_wdata[0];
                t_auto   <= timer_wdata[1];
                t_irq_en <= timer_wdata[2];
            end else if (t_timeout_set && !t_auto) begin
                t_en <= 1'b0;                       // one-shot auto-disables
            end

            // T_RELOAD: stored value only, does not change T_CURRENT
            if (wr_t_reload) begin
                if (timer_wstrb[0]) t_reload[ 7: 0] <= timer_wdata[ 7: 0];
                if (timer_wstrb[1]) t_reload[15: 8] <= timer_wdata[15: 8];
                if (timer_wstrb[2]) t_reload[23:16] <= timer_wdata[23:16];
                if (timer_wstrb[3]) t_reload[31:24] <= timer_wdata[31:24];
            end

            // T_CURRENT / countdown
            if (wr_t_curr) begin
                // Direct software write has priority over counting
                if (timer_wstrb[0]) t_current[ 7: 0] <= timer_wdata[ 7: 0];
                if (timer_wstrb[1]) t_current[15: 8] <= timer_wdata[15: 8];
                if (timer_wstrb[2]) t_current[23:16] <= timer_wdata[23:16];
                if (timer_wstrb[3]) t_current[31:24] <= timer_wdata[31:24];

            end else if (t_disable_cmd) begin
                // Disable = freeze: T_CURRENT keeps its value

            end else if (ctrl_wr_b0 && timer_wdata[0] && (t_current == 32'd0)) begin
                t_current <= t_reload;              // enable from zero: fresh interval

            end else if (t_en) begin
                if (t_current > 32'd1)
                    t_current <= t_current - 1'b1;
                else if (t_current == 32'd1)
                    t_current <= t_auto ? t_reload : 32'd0;   // auto: reload, one-shot: zero
                else
                    t_current <= t_reload;          // defensive: enabled at zero reloads
            end
        end
    end

    // ------------------------------------------------------------
    // Read data: captured for ANY selected read; unmapped offsets return zero
    // ------------------------------------------------------------
    always @(posedge clk or negedge sys_resetn) begin
        if (!sys_resetn) begin
            timer_rdata <= 32'h0000_0000;
        end else if (ack_read && !read_ack) begin
            case (reg_addr)
                ADDR_T_CTRL:   timer_rdata <= {29'h0, t_irq_en, t_auto, t_en};
                ADDR_T_RELOAD: timer_rdata <= t_reload;
                ADDR_T_CURR:   timer_rdata <= t_current;
                ADDR_T_STAT:   timer_rdata <= {31'h0, t_timeout};
                default:       timer_rdata <= 32'h0000_0000;
            endcase
        end else if (!timer_valid) begin
            timer_rdata <= 32'h0000_0000;           // clear stale read data
        end
    end

endmodule