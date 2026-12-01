#include <stdint.h>
#include "rfid_firmware.h"

/* 50 MHz system clock. */
#define POLL_INTERVAL_CYCLES 25000000UL  /* 500 ms */
#define WDT_LIMIT_CYCLES     50000000UL  /* 1 s */
#define WDT_THRESHOLD        3U

typedef enum {
    P4_INIT = 0,
    P4_WAKE_AFE,
    P4_SCAN,
    P4_SELECTED_ACTIVE,
    P4_AFE_OFF,
    P4_ARM_TIMER,
    P4_SLEEP
} p4_state_t;

typedef enum {
    SCAN_NO_CARD = 0,
    SCAN_SINGLE_CARD,
    SCAN_MULTIPLE_CARD
} scan_result_t;

typedef enum {
    EVENT_NONE = 0,
    EVENT_NO_CARD,
    EVENT_SINGLE_CARD,
    EVENT_MULTIPLE_CARD,
    EVENT_SCAN_ERROR
} event_state_t;

static void console_putc(char c)
{
    REG_UART_DATA = (uint32_t)(uint8_t)c;
}

static void console_print(const char *s)
{
    while (*s != '\0')
        console_putc(*s++);
}

static void console_hex8(uint8_t v)
{
    static const char hex[] = "0123456789ABCDEF";
    console_putc(hex[(v >> 4) & 0x0FU]);
    console_putc(hex[v & 0x0FU]);
}

static void console_hex32(uint32_t v)
{
    static const char hex[] = "0123456789ABCDEF";
    int i;

    for (i = 7; i >= 0; --i)
        console_putc(hex[(v >> (i * 4)) & 0x0FU]);
}

static void console_dec32(uint32_t v)
{
    static const uint32_t p10[] = {
        1000000000UL, 100000000UL, 10000000UL, 1000000UL,
        100000UL, 10000UL, 1000UL, 100UL, 10UL, 1UL
    };
    uint32_t i;
    uint8_t started = 0U;

    for (i = 0U; i < 10U; ++i) {
        uint8_t digit = 0U;

        while (v >= p10[i]) {
            v -= p10[i];
            ++digit;
        }

        if (digit != 0U || started || i == 9U) {
            console_putc((char)('0' + digit));
            started = 1U;
        }
    }
}

/* RISC-V cycle CSR; valid for the PicoSoC configuration with counters enabled. */
static uint32_t cycle_now(void)
{
#if defined(__riscv)
    uint32_t value;
    __asm__ volatile ("rdcycle %0" : "=r"(value));
    return value;
#else
    return 0U;
#endif
}

static void timer_stop(void)
{
    TIMER->CTRL = 0U;
}

static void timer_start_poll_interval(void)
{
    TIMER->CTRL = 0U;
    TIMER->STATUS = TIMER_STATUS_TIMEOUT;
    TIMER->RELOAD = POLL_INTERVAL_CYCLES;
    TIMER->CURRENT = POLL_INTERVAL_CYCLES;

    /* One-shot timer; Phase-4 polls STATUS rather than using the unverified IRQ path. */
    TIMER->CTRL = TIMER_CTRL_ENABLE;
}

static int timer_expired(void)
{
    return (TIMER->STATUS & TIMER_STATUS_TIMEOUT) != 0U;
}

static void timer_clear_timeout(void)
{
    TIMER->STATUS = TIMER_STATUS_TIMEOUT;
}

static void afe_power_down(void)
{
    /* Stop RF activity before removing AFE enable. */
    (void)trf7970a_field(0);
    trf7970a_enable(0);
}

static int afe_wake(void)
{
    int rc;

    /* The tested Phase-3 driver owns AFE startup/oscillator timing. */
    rc = trf7970a_init();
    if (rc != TRF_OK)
        return rc;

    rc = trf7970a_14443a_setup();
    if (rc != TRF_OK) {
        (void)trf7970a_field(0);
        trf7970a_enable(0);
        return rc;
    }

    return TRF_OK;
}

static void clear_card_record(trf14443a_card_t *card)
{
    card->atqa[0] = 0U;
    card->atqa[1] = 0U;

    card->uid[0] = 0U;
    card->uid[1] = 0U;
    card->uid[2] = 0U;
    card->uid[3] = 0U;
    card->uid[4] = 0U;
    card->uid[5] = 0U;
    card->uid[6] = 0U;

    card->uid_len = 0U;
    card->sak = 0U;
    card->cascade_levels = 0U;
    card->collision_count = 0U;
}

/*
 * Enumerate distinct ISO14443-A UIDs using a depth-first anti-collision tree.
 * The driver follows one branch while pushing each unchosen collision branch
 * onto a stack. After a UID is selected and HALTed, the next saved branch is
 * resolved at its original cascade level. Supports 4-byte and 7-byte UIDs.
 */
static int scan_all(trf14443a_card_t cards[TRF14443A_MAX_CARDS],
                    uint8_t *card_count,
                    scan_result_t *result)
{
    uint8_t atqa[2] = {0U, 0U};
    uint8_t atqa_valid = 0U;
    trf14443a_branch_t branches[TRF14443A_MAX_BRANCHES];
    uint8_t branch_count = 0U;
    uint8_t first_path = 1U;
    int rc;
    uint8_t i;

    if (cards == NULL || card_count == NULL || result == NULL)
        return TRF_ERR_ARG;

    *card_count = 0U;
    *result = SCAN_NO_CARD;
    for (i = 0U; i < TRF14443A_MAX_CARDS; ++i)
       clear_card_record(&cards[i]);
 
    /* REQA collision can itself mean multiple ATQAs were superposed. */
    rc = trf7970a_14443a_reqa(atqa);
    if (rc == TRF_OK) { atqa_valid = 1U; } 
    else if (rc == TRF_ERR_COLLISION) { atqa_valid = 0U; }
    if (rc == TRF_ERR_NO_TAG || rc == TRF_ERR_TIMEOUT)
        return TRF_OK;
    if (rc != TRF_OK && rc != TRF_ERR_COLLISION) {
        console_print("[STAGE] REQA failed\r\n");
        return rc;
    }

    while (first_path != 0U || branch_count != 0U) {
        uint8_t sel;
        uint8_t prefix[4] = {0U, 0U, 0U, 0U};
        uint8_t prefix_bits = 0U;
        uint8_t level_data[4] = {0U, 0U, 0U, 0U};
        uint8_t level_bcc = 0U;
        uint8_t level_collisions = 0U;
        uint8_t cl1_data[4] = {0U, 0U, 0U, 0U};
        uint8_t cl1_collisions = 0U;
        uint8_t cl1_sak = 0U;
        uint8_t cl2_data[4] = {0U, 0U, 0U, 0U};
        uint8_t cl2_bcc = 0U;
        uint8_t cl2_collisions = 0U;
        uint8_t cl2_sak = 0U;
        uint8_t uid_tmp[7] = {0U, 0U, 0U, 0U, 0U, 0U, 0U};
        uint8_t uid_len;
        uint8_t cascade_levels;
        uint8_t final_sak;
        uint8_t this_collision_count;
        uint8_t is_first = first_path;
        uint8_t parent_uid_prefix[3] = {0U, 0U, 0U};
        uint8_t parent_uid_prefix_len = 0U;
        uint8_t parent_collision_count = 0U;

        if (first_path != 0U) {
            first_path = 0U;
            sel = TRF_A_SEL_CL1;
        } else {
            trf14443a_branch_t branch = branches[--branch_count];
            sel = branch.sel;
            prefix_bits = branch.prefix_bits;
            for (i = 0U; i < 4U; ++i)
                prefix[i] = branch.prefix[i];
            parent_uid_prefix_len = branch.uid_prefix_len;
            parent_collision_count = branch.parent_collision_count;
            for (i = 0U; i < 3U; ++i)
                parent_uid_prefix[i] = branch.uid_prefix[i];

            /*
             * Before returning to CL1, re-run REQA. A preceding CL2 exchange
             * can leave other PICCs in IDLE/READY1. REQA wakes IDLE PICCs but
             * does not wake already-HALTed PICCs, preventing duplicates.
             * CL2 branches are deliberately processed first, without REQA.
             */
            if (sel == TRF_A_SEL_CL1) {
                uint8_t refresh_atqa[2] = {0U, 0U};
                int poll_rc = trf7970a_14443a_reqa(refresh_atqa);
                if (poll_rc != TRF_OK &&
                    poll_rc != TRF_ERR_COLLISION &&
                    poll_rc != TRF_ERR_NO_TAG &&
                    poll_rc != TRF_ERR_TIMEOUT) {
                    console_print("[STAGE] REQA before CL1 branch failed\r\n");
                    return poll_rc;
                }
            }
        }

        {
            uint8_t branch_base = branch_count;
            uint8_t b;
            rc = trf7970a_14443a_anticollision_level_ex(
                sel, prefix, prefix_bits, level_data, &level_bcc,
                &level_collisions, branches, &branch_count,
                TRF14443A_MAX_BRANCHES);
            if (rc == TRF_OK && sel == TRF_A_SEL_CL2) {
                for (b = branch_base; b < branch_count; ++b) {
                    branches[b].uid_prefix[0] = parent_uid_prefix[0];
                    branches[b].uid_prefix[1] = parent_uid_prefix[1];
                    branches[b].uid_prefix[2] = parent_uid_prefix[2];
                    branches[b].uid_prefix_len = parent_uid_prefix_len;
                    branches[b].parent_collision_count = parent_collision_count;
                }
            }
        }
        if (rc != TRF_OK) {
            if (is_first != 0U &&
                (rc == TRF_ERR_NO_TAG || rc == TRF_ERR_TIMEOUT))
                return TRF_OK;
            console_print(sel == TRF_A_SEL_CL1
                          ? "[STAGE] CL1 ANTICOLLISION failed\r\n"
                          : "[STAGE] CL2 ANTICOLLISION failed\r\n");
            return rc;
        }

        rc = trf7970a_14443a_select_level(sel, level_data,
                                           level_bcc,
                                           (sel == TRF_A_SEL_CL1)
                                               ? &cl1_sak : &cl2_sak);
        if (rc != TRF_OK) {
            console_print(sel == TRF_A_SEL_CL1
                          ? "[STAGE] CL1 SELECT failed\r\n"
                          : "[STAGE] CL2 SELECT failed\r\n");
            return rc;
        }

        if (sel == TRF_A_SEL_CL1) {
            uint8_t has_ct = (uint8_t)(level_data[0] == TRF_A_CASCADE_TAG);
            uint8_t sak_cascade = (uint8_t)((cl1_sak & TRF_SAK_CASCADE) != 0U);

            for (i = 0U; i < 4U; ++i)
                cl1_data[i] = level_data[i];
            cl1_collisions = level_collisions;

            if (has_ct != sak_cascade) {
                console_print("[STAGE] CL1 cascade-tag/SAK mismatch\r\n");
                return TRF_ERR_CASCADE;
            }

            if (sak_cascade == 0U) {
                for (i = 0U; i < 4U; ++i)
                    uid_tmp[i] = cl1_data[i];
                uid_len = 4U;
                cascade_levels = 1U;
                final_sak = cl1_sak;
                this_collision_count = cl1_collisions;
            } else {
                /* CL1 is CT + UID[0..2]; proceed with this selected PICC at CL2. */
                uid_tmp[0] = cl1_data[1];
                uid_tmp[1] = cl1_data[2];
                uid_tmp[2] = cl1_data[3];

                {
                    uint8_t branch_base = branch_count;
                    uint8_t b;
                    rc = trf7970a_14443a_anticollision_level_ex(
                        TRF_A_SEL_CL2, NULL, 0U, cl2_data, &cl2_bcc,
                        &cl2_collisions, branches, &branch_count,
                        TRF14443A_MAX_BRANCHES);
                    if (rc == TRF_OK) {
                        for (b = branch_base; b < branch_count; ++b) {
                            branches[b].uid_prefix[0] = uid_tmp[0];
                            branches[b].uid_prefix[1] = uid_tmp[1];
                            branches[b].uid_prefix[2] = uid_tmp[2];
                            branches[b].uid_prefix_len = 3U;
                            branches[b].parent_collision_count = cl1_collisions;
                        }
                    }
                }
                if (rc != TRF_OK) {
                    console_print("[STAGE] CL2 ANTICOLLISION failed\r\n");
                    return rc;
                }

                rc = trf7970a_14443a_select_level(
                    TRF_A_SEL_CL2, cl2_data, cl2_bcc, &cl2_sak);
                if (rc != TRF_OK) {
                    console_print("[STAGE] CL2 SELECT failed\r\n");
                    return rc;
                }

                if (cl2_data[0] == TRF_A_CASCADE_TAG ||
                    (cl2_sak & TRF_SAK_CASCADE) != 0U) {
                    console_print("[STAGE] CL2 requests unsupported CL3\r\n");
                    return TRF_ERR_CASCADE;
                }

                for (i = 0U; i < 4U; ++i)
                    uid_tmp[3U + i] = cl2_data[i];
                uid_len = 7U;
                cascade_levels = 2U;
                final_sak = cl2_sak;
                this_collision_count = (uint8_t)(cl1_collisions + cl2_collisions);
            }
        } else {
            /* A saved CL2 branch carries the first three UID bytes from CL1. */
            if (parent_uid_prefix_len != 3U) {
                console_print("[STAGE] CL2 branch missing CL1 UID prefix\r\n");
                return TRF_ERR_CASCADE;
            }
            if (level_data[0] == TRF_A_CASCADE_TAG ||
                (cl2_sak & TRF_SAK_CASCADE) != 0U) {
                console_print("[STAGE] CL2 requests unsupported CL3\r\n");
                return TRF_ERR_CASCADE;
            }
            uid_tmp[0] = parent_uid_prefix[0];
            uid_tmp[1] = parent_uid_prefix[1];
            uid_tmp[2] = parent_uid_prefix[2];
            for (i = 0U; i < 4U; ++i)
                uid_tmp[3U + i] = level_data[i];
            uid_len = 7U;
            cascade_levels = 2U;
            final_sak = cl2_sak;
            this_collision_count = (uint8_t)(parent_collision_count + level_collisions);
        }

        rc = trf7970a_14443a_halt_selected();
        if (rc != TRF_OK) {
            console_print("[STAGE] HALT failed\r\n");
            return rc;
        }

        if (*card_count >= TRF14443A_MAX_CARDS)
            return TRF_ERR_INVENTORY_FULL;

        if (atqa_valid != 0U) {
            cards[*card_count].atqa[0] = atqa[0];
            cards[*card_count].atqa[1] = atqa[1];
        }
        for (i = 0U; i < uid_len; ++i)
            cards[*card_count].uid[i] = uid_tmp[i];
        cards[*card_count].uid_len = uid_len;
        cards[*card_count].sak = final_sak;
        cards[*card_count].cascade_levels = cascade_levels;
        cards[*card_count].collision_count = this_collision_count;
        ++(*card_count);
    }

    if (*card_count == 1U)
        *result = SCAN_SINGLE_CARD;
    else if (*card_count > 1U)
        *result = SCAN_MULTIPLE_CARD;
    else
        *result = SCAN_NO_CARD;

    return TRF_OK;
}


static uint8_t cascade_bcc(const uint8_t block[4])
{
    return (uint8_t)(block[0] ^ block[1] ^ block[2] ^ block[3]);
}

static int select_inventory_card(const trf14443a_card_t *target,
                                 uint8_t *selected_sak)

{
    uint8_t atqa[2] = {0U, 0U};
    uint8_t cl1_block[4];
    uint8_t cl2_block[4];
    uint8_t cl1_sak = 0U;
    uint8_t final_sak = 0U;
    int rc;
    uint8_t i;

    if (target == NULL || selected_sak == NULL ||
        (target->uid_len != 4U && target->uid_len != 7U))
        return TRF_ERR_ARG;

    /* REQA returns collision when multiple cards reply; that is acceptable. */
    rc = trf7970a_14443a_reqa(atqa);

    if (rc != TRF_OK && rc != TRF_ERR_COLLISION)
        return rc;

    if (target->uid_len == 4U) {
        for (i = 0U; i < 4U; ++i)
            cl1_block[i] = target->uid[i];

    } else {
        cl1_block[0] = TRF_A_CASCADE_TAG;
        cl1_block[1] = target->uid[0];
        cl1_block[2] = target->uid[1];
        cl1_block[3] = target->uid[2];
    }
    rc = trf7970a_14443a_select_level(
        TRF_A_SEL_CL1, cl1_block, cascade_bcc(cl1_block), &cl1_sak);

    if (rc != TRF_OK)
        return rc;

    if (target->uid_len == 4U) {
        if ((cl1_sak & TRF_SAK_CASCADE) != 0U)
            return TRF_ERR_CASCADE;

        final_sak = cl1_sak;
    } else {
        if ((cl1_sak & TRF_SAK_CASCADE) == 0U)
            return TRF_ERR_CASCADE;

        for (i = 0U; i < 4U; ++i)
            cl2_block[i] = target->uid[3U + i];

        rc = trf7970a_14443a_select_level(
            TRF_A_SEL_CL2, cl2_block, cascade_bcc(cl2_block), &final_sak);

        if (rc != TRF_OK)
            return rc;

        if ((final_sak & TRF_SAK_CASCADE) != 0U)
            return TRF_ERR_CASCADE;
    }
    /* Ensure the selected UID resolved to the same final SAK seen in inventory. */
    if (final_sak != target->sak)
        return TRF_ERR_CASCADE;

    *selected_sak = final_sak;
    return TRF_OK;
}

static void wdt_configure_or_resume(void)
{
    uint32_t status = WDT->STATUS;

    /* Current WDT is firmware-enabled and locks LIMIT/THRESHOLD after enable. */
    if ((status & WDT_STATUS_ENABLE) == 0U) {
        WDT->LIMIT = WDT_LIMIT_CYCLES;
        WDT->THRESHOLD = WDT_THRESHOLD;
        WDT->CTRL = WDT_CTRL_ENABLE;
    }

    /* Initial health checkpoint after the WDT is active. */
    wdt_feed();
}

static void report_previous_wdt_recovery(void)
{
    uint32_t count = WDT->RESET_COUNT;

    if (count != 0U) {
        console_print("[WDT] recoveries since external reset=");
        console_dec32(count);
        console_print("\r\n");
    }
}

static void report_card(uint32_t cycle,
                        const trf14443a_card_t *card,
                        uint8_t index,
                        uint8_t total)
{
    uint8_t i;

    console_print("[CARD] cycle=");
    console_dec32(cycle);
    console_print(" index=");
    console_dec32((uint32_t)index + 1U);
    console_putc('/');
    console_dec32(total);
    console_print(" UID=");

    for (i = 0U; i < card->uid_len; ++i) {
        if (i != 0U)
            console_putc(':');
        console_hex8(card->uid[i]);
    }

    console_print(" UID_LEN=");
    console_dec32(card->uid_len);
    console_print(" CL=");
    console_dec32(card->cascade_levels);
    console_print(" SAK=0x");
    console_hex8(card->sak);
    console_print(" ATQA=");
    if ((card->atqa[0] | card->atqa[1]) != 0U) {
      console_print("0x");
      console_hex8(card->atqa[0]);
      console_hex8(card->atqa[1]);
    } else {
      console_print("COLLIDE");
    }
    console_print(" COLL=");
    console_dec32(card->collision_count);
    console_print("\r\n");
}

static void report_selected_card(const trf14443a_card_t *card, uint8_t sak)
{
    uint8_t i;
    console_print("[SELECTED] UID=");

    for (i = 0U; i < card->uid_len; ++i) {
        if (i != 0U)
            console_putc(':');
        console_hex8(card->uid[i]);
    }

    console_print(" LEN=");
    console_dec32(card->uid_len);
    console_print(" CL=");
    console_dec32(card->cascade_levels);
    console_print(" SAK=0x");
    console_hex8(sak);
    console_print("\r\n");
}

static void report_multiple(uint32_t cycle)
{
    console_print("[ERROR] cycle=");
    console_dec32(cycle);
    console_print(" MULTIPLE CARDS\r\n");
}

static void report_scan_error(uint32_t cycle, int rc)
{
    console_print("[ERROR] cycle=");
    console_dec32(cycle);

    console_print(" SCAN rc=-");
    console_hex32((uint32_t)(-rc));

    console_print(" IRQ=0x");
    console_hex8(trf7970a_last_irq_status());

    console_print(" FIFO=0x");
    console_hex8(trf7970a_last_fifo_status());

    console_print(" COLL=0x");
    console_hex8(trf7970a_last_collision_position());

    console_print("\r\n");
}

/* ---------- helpers ---------- */
static event_state_t last_event = EVENT_NONE;

static p4_state_t next_after_feed(p4_state_t next)
{
    wdt_feed();
    return next;
}

/* Report an error once per run of consecutive errors. */
static void note_error(int rc)
{
    if (last_event != EVENT_SCAN_ERROR)
        report_scan_error(cycle_now(), rc);
    last_event = EVENT_SCAN_ERROR;
}

static void report_inventory(const trf14443a_card_t *cards, uint8_t count)
{
    uint8_t i;
    uint32_t cycle = cycle_now();

    if (count > 1U)
        report_multiple(cycle);
    for (i = 0U; i < count; ++i)
        report_card(cycle, &cards[i], i, count);
}

/* Power-cycle the field, re-wake, and SELECT the chosen card without HALT. */
static int reselect_card(const trf14443a_card_t *card, uint8_t *sak)
{
    int rc;

    afe_power_down();
    rc = afe_wake();
    if (rc != TRF_OK)
        return rc;
    return select_inventory_card(card, sak);
}

/* ---------- state handlers ---------- */
static p4_state_t state_wake_afe(void)
{
    int rc = afe_wake();
    if (rc == TRF_OK)
        return next_after_feed(P4_SCAN);

    note_error(rc);
    afe_power_down();
    return next_after_feed(P4_ARM_TIMER);
}

static p4_state_t state_scan(void)
{
    trf14443a_card_t cards[TRF14443A_MAX_CARDS];
    uint8_t card_count = 0U;
    uint8_t sak = 0U;
    scan_result_t result;
    int rc;

    rc = scan_all(cards, &card_count, &result);
    if (rc != TRF_OK) {
        note_error(rc);
        return next_after_feed(P4_AFE_OFF);
    }

    if (card_count == 0U || result == SCAN_NO_CARD) {
        last_event = EVENT_NO_CARD;
        return next_after_feed(P4_AFE_OFF);
    }

    report_inventory(cards, card_count);

    /* Policy: pick cards[0]; scan_all() HALTed every card, so reselect it. */
    rc = reselect_card(&cards[0], &sak);
    if (rc == TRF_OK) {
        report_selected_card(&cards[0], sak);
        last_event = EVENT_SINGLE_CARD;
        timer_start_poll_interval(); 
        return next_after_feed(P4_SELECTED_ACTIVE);
    }

    note_error(rc);
    afe_power_down();
    return next_after_feed(P4_ARM_TIMER);
}

static p4_state_t state_selected_active(void)
{
    /* Placeholder for RATS / DESFire traffic. Feed the WDT only after
     * successful exchanges once real traffic is added here. */
    if (timer_expired()) {
        timer_clear_timeout();
        return P4_AFE_OFF;      /* power down, arm timer, sleep, rescan */
    }
    return next_after_feed(P4_SELECTED_ACTIVE);
}

static p4_state_t state_afe_off(void)
{
    afe_power_down();
    return P4_ARM_TIMER;
}

static p4_state_t state_arm_timer(void)
{
    timer_start_poll_interval();
    return next_after_feed(P4_SLEEP);   /* application cycle complete */
}

static p4_state_t state_sleep(void)
{
    /* WDT deliberately not fed while waiting. */
    if (!timer_expired())
        return P4_SLEEP;
    timer_clear_timeout();
    return P4_WAKE_AFE;
}

static p4_state_t state_recover(void)
{
    /* Impossible state: do not feed the WDT. */
    timer_stop();
    afe_power_down();
    timer_start_poll_interval();
    return P4_SLEEP;
}

int main(void)
{
    p4_state_t state = P4_INIT;
    REG_UART_CLKDIV = 432U;

    wdt_configure_or_resume();

    console_print("\r\n===============================================\r\n");
    console_print("RFID PHASE-4 INVENTORY + SINGLE-CARD SELECT\r\n");
    console_print("ISO/IEC 14443-A / CL1 + CL2\r\n");
    console_print("poll=500ms wdt=1000ms threshold=3\r\n");
    report_previous_wdt_recovery();

    timer_stop();
    timer_clear_timeout();
    trf7970a_enable(0);

    for (;;) {
        switch (state) {
        case P4_INIT:            state = P4_WAKE_AFE;             break;
        case P4_WAKE_AFE:        state = state_wake_afe();        break;
        case P4_SCAN:            state = state_scan();            break;
        case P4_SELECTED_ACTIVE: state = state_selected_active(); break;
        case P4_AFE_OFF:         state = state_afe_off();         break;
        case P4_ARM_TIMER:       state = state_arm_timer();       break;
        case P4_SLEEP:           state = state_sleep();           break;
        default:                 state = state_recover();         break;
        }
    }
}
