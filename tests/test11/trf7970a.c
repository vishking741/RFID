#include "rfid_firmware.h"

#define TRF_WAIT_IRQ_TIMEOUT_US   5000U
#define TRF_RX_POLL_US            10U
#define TRF_RF_STARTUP_DELAY_US   5000U
#define TRF_MAX_UID_BITS          32U
#define TRF_MAX_UID_BYTES         5U      /* 4 UID bytes + BCC */
#define TRF_MAX_COLLISIONS        32U

static uint32_t gpio_shadow = 0U;
static uint8_t trf_last_irq_status = 0U;
static uint8_t trf_last_fifo_status = 0U;
static uint8_t trf_last_collision_position = 0U;

static void delay_us(uint32_t us)
{
#if defined(__riscv)
    uint32_t start, now;
    uint32_t cycles = (SYS_CLK_HZ / 1000000UL) * us;

    __asm__ volatile ("rdcycle %0" : "=r"(start));
    do {
        __asm__ volatile ("rdcycle %0" : "=r"(now));
        wdt_feed();
    } while ((now - start) < cycles);
#else
    volatile uint32_t loops = us * 100U;
    while (loops-- != 0U)
        wdt_feed();
#endif
}

static int trf_irq_pin_high(void)
{
    return (REG_GPIO_IN & TRF_IRQ_GPIO_MASK) != 0U;
}

static int wait_for_rx_complete(uint8_t *last_irq)
{
    uint32_t elapsed = 0U;
    uint8_t irq = 0U;

    if (last_irq == NULL)
        return TRF_ERR_ARG;

    while (elapsed < TRF_WAIT_IRQ_TIMEOUT_US) {
        if (trf_irq_pin_high()) {
            int rc = trf7970a_read_irq_status(&irq);
            if (rc != TRF_OK)
                return rc;

            *last_irq = irq;
            trf_last_irq_status = irq;

            if (irq & TRF_IRQ_COLLISION)
                return TRF_ERR_COLLISION;

            if (irq & (TRF_IRQ_FRAME_ERROR | TRF_IRQ_PARITY_ERROR | TRF_IRQ_CRC_ERROR))
                return TRF_ERR_IRQ;

            if (irq & TRF_IRQ_RX)
                return TRF_OK;
        }

        delay_us(TRF_RX_POLL_US);
        elapsed += TRF_RX_POLL_US;
    }

    *last_irq = irq;
    trf_last_irq_status = irq;
    return TRF_ERR_TIMEOUT;
}

static int wait_for_tx_complete(uint8_t *last_irq)
{
    uint32_t elapsed = 0U;
    uint8_t irq = 0U;

    if (last_irq == NULL)
        return TRF_ERR_ARG;

    while (elapsed < TRF_WAIT_IRQ_TIMEOUT_US) {
        if (trf_irq_pin_high()) {
            int rc = trf7970a_read_irq_status(&irq);
            if (rc != TRF_OK)
                return rc;

            *last_irq = irq;
            trf_last_irq_status = irq;

            if (irq & (TRF_IRQ_FRAME_ERROR | TRF_IRQ_PARITY_ERROR | TRF_IRQ_CRC_ERROR))
                return TRF_ERR_IRQ;

            if (irq & TRF_IRQ_TX)
                return TRF_OK;
        }

        delay_us(TRF_RX_POLL_US);
        elapsed += TRF_RX_POLL_US;
    }

    *last_irq = irq;
    trf_last_irq_status = irq;
    return TRF_ERR_TIMEOUT;
}

/*
 * Build the TRF7970A TX length value for an ISO14443A SDD command.
 *
 * The TRF7970A TX-length hardware counts complete bytes separately from a
 * final broken byte. The packet consists of SEL + NVB + known UID bits.
 */
static void make_sdd_tx_length(uint8_t nvb, uint8_t *tx_len1, uint8_t *tx_len2)
{
    uint8_t uid_bits = (uint8_t)(nvb & 0x0FU);
    uint8_t complete_uid_bytes = (uint8_t)((nvb >> 4) - 2U);
    uint8_t complete_bytes = (uint8_t)(2U + complete_uid_bytes);

    *tx_len1 = 0U; /* CL1 fits entirely below 16 complete bytes. */
    *tx_len2 = (uint8_t)((complete_bytes & 0x0FU) << 4);

    if (uid_bits != 0U)
        *tx_len2 |= (uint8_t)((uid_bits << 1) | 0x01U);
}

/*
 * Send one ISO14443A anti-collision request.
 *
 * known_bits is the number of UID bits present in the search criterion.
 * Those bits are packed LSB-first in criterion[].
 */
static int send_sdd(uint8_t sel,
                    uint8_t nvb,
                    const uint8_t criterion[TRF_MAX_UID_BYTES],
                    uint8_t known_bits)
{
    uint8_t tx[20];
    uint8_t tx_len1;
    uint8_t tx_len2;
    uint8_t criterion_bytes;
    size_t total;
    size_t i;

    if (criterion == NULL || known_bits > TRF_MAX_UID_BITS)
        return TRF_ERR_ARG;

    make_sdd_tx_length(nvb, &tx_len1, &tx_len2);
    criterion_bytes = (uint8_t)((known_bits + 7U) / 8U);

    tx[0] = TRF_SPI_CMD(TRF_CMD_RESET_FIFO);
    tx[1] = TRF_SPI_CMD(TRF_CMD_TX_NO_CRC);
    tx[2] = TRF_SPI_CONT_WRITE(TRF_REG_TX_LENGTH_1);
    tx[3] = tx_len1;
    tx[4] = tx_len2;
    tx[5] = sel;
    tx[6] = nvb;

    for (i = 0U; i < criterion_bytes; ++i)
        tx[7U + i] = criterion[i];

    total = 7U + criterion_bytes;
    return trf7970a_spi_transaction(tx, NULL, total);
}

/*
 * Convert the TRF7970A collision-position encoding used by its ISO14443A
 * anti-collision support into the number of UID bits that were valid before
 * the collision.
 *
 * TI's reference implementation treats the high nibble as the byte position
 * including SEL/NVB. Therefore UID-valid-byte count = high_nibble - 2 and
 * the low nibble is the bit count within that byte.
 */
static int collision_position_to_uid_bits(uint8_t collision_position,
                                          uint8_t *valid_uid_bits)
{
    uint8_t byte_position = (uint8_t)(collision_position >> 4);
    uint8_t bit_position = (uint8_t)(collision_position & 0x0FU);
    uint16_t bits;

    if (valid_uid_bits == NULL)
        return TRF_ERR_ARG;

    if (byte_position < 2U || bit_position > 7U)
        return TRF_ERR_UNEXPECTED_LEN;

    bits = (uint16_t)(byte_position - 2U) * 8U + bit_position;
    if (bits >= TRF_MAX_UID_BITS)
        return TRF_ERR_UNEXPECTED_LEN;

    *valid_uid_bits = (uint8_t)bits;
    return TRF_OK;
}

static void bit_clear(uint8_t *buf, size_t bytes)
{
    size_t i;
    for (i = 0U; i < bytes; ++i)
        buf[i] = 0U;
}

static uint8_t bit_get(const uint8_t *buf, uint8_t bit_index)
{
    return (uint8_t)((buf[bit_index / 8U] >> (bit_index & 7U)) & 0x01U);
}

static void bit_set(uint8_t *buf, uint8_t bit_index, uint8_t value)
{
    uint8_t mask = (uint8_t)(1U << (bit_index & 7U));

    if (value)
        buf[bit_index / 8U] |= mask;
    else
        buf[bit_index / 8U] &= (uint8_t)~mask;
}

static void copy_bits_lsb(uint8_t *dst,
                          uint8_t dst_bit,
                          const uint8_t *src,
                          uint8_t bit_count)
{
    uint8_t i;

    for (i = 0U; i < bit_count; ++i)
        bit_set(dst, (uint8_t)(dst_bit + i), bit_get(src, i));
}

static void append_bits_lsb(uint8_t *dst,
                            uint8_t dst_bit,
                            const uint8_t *src,
                            uint8_t bit_count)
{
    copy_bits_lsb(dst, dst_bit, src, bit_count);
}

uint8_t trf7970a_last_irq_status(void)
{
    return trf_last_irq_status;
}

uint8_t trf7970a_last_fifo_status(void)
{
    return trf_last_fifo_status;
}

uint8_t trf7970a_last_collision_position(void)
{
    return trf_last_collision_position;
}

int trf7970a_read_collision_position(uint8_t *collision_position)
{
    if (collision_position == NULL)
        return TRF_ERR_ARG;

    return trf7970a_read_reg(TRF_REG_COLLISION_POSITION, collision_position);
}

void trf7970a_enable(int enable)
{
    if (enable)
        gpio_shadow |= TRF_EN_GPIO_MASK;
    else
        gpio_shadow &= ~TRF_EN_GPIO_MASK;

    REG_GPIO_OUT = gpio_shadow;
}

int trf7970a_wait_osc_ok(uint32_t timeout_us)
{
    uint8_t status = 0U;
    uint32_t elapsed = 0U;

    while (elapsed < timeout_us) {
        int rc = trf7970a_read_reg(TRF_REG_RSSI_OSC_STATUS, &status);
        if (rc != TRF_OK)
            return rc;

        if (status & 0x40U)
            return TRF_OK;

        delay_us(50U);
        elapsed += 50U;
    }

    return TRF_ERR_TIMEOUT;
}

int trf7970a_init(void)
{
    int rc;

    rc = trf7970a_spi_init();
    if (rc != TRF_OK)
        return rc;

    trf7970a_enable(0);
    delay_us(100U);

    trf7970a_enable(1);
    delay_us(5000U);

    rc = trf7970a_command(TRF_CMD_SOFT_INIT);
    if (rc != TRF_OK)
        return rc;

    rc = trf7970a_command(TRF_CMD_IDLE);
    if (rc != TRF_OK)
        return rc;

    delay_us(1000U);

    rc = trf7970a_command(TRF_CMD_RESET_FIFO);
    if (rc != TRF_OK)
        return rc;

    return trf7970a_wait_osc_ok(2000U);
}

int trf7970a_field(int enable)
{
    return trf7970a_write_reg(TRF_REG_CHIP_STATUS, enable ? 0x20U : 0x00U);
}

int trf7970a_14443a_setup(void)
{
    static const uint8_t setup_00_to_0B[] = {
        0x20U,  /* 0x00: RF on, 3-V full-power configuration */
        0x88U,  /* 0x01: Type-A 106 kbps, RX without CRC for anticollision */
        0x00U,  /* 0x02 */
        0x00U,  /* 0x03 */
        0xC1U,  /* 0x04 */
        0xBBU,  /* 0x05 */
        0x20U,  /* 0x06 */
        0x0EU,  /* 0x07: RX no-response wait */
        0x07U,  /* 0x08: RX wait time */
        0x21U,  /* 0x09 */
        0x20U,  /* 0x0A */
        0x87U   /* 0x0B */
    };
    int rc;

    rc = trf7970a_write_cont(TRF_REG_CHIP_STATUS,
                             setup_00_to_0B,
                             sizeof(setup_00_to_0B));
    if (rc != TRF_OK)
        return rc;

    rc = trf7970a_write_reg(TRF_REG_IRQ_MASK, 0x3EU);
    if (rc != TRF_OK)
        return rc;

    rc = trf7970a_write_reg(TRF_REG_SPECIAL_FUNCTION,
                            TRF_SPECIAL_ANTICOLL);
    if (rc != TRF_OK)
        return rc;

    /* TRF7970A silicon workaround: explicitly clear NFC target level. */
    rc = trf7970a_write_reg(TRF_REG_NFC_TARGET_LEVEL, 0x00U);
    if (rc != TRF_OK)
        return rc;

    delay_us(TRF_RF_STARTUP_DELAY_US);
    return TRF_OK;
}

int trf7970a_14443a_reqa(uint8_t atqa[2])
{
    uint8_t irq = 0U;
    uint8_t fifo_status = 0U;
    uint8_t rx[2];
    int rc;

    if (atqa == NULL)
        return TRF_ERR_ARG;

    rc = trf7970a_write_reg(TRF_REG_ISO_CONTROL, TRF_ISO_A_106_NO_CRC);
    if (rc != TRF_OK)
        return rc;

    rc = trf7970a_write_reg(TRF_REG_SPECIAL_FUNCTION,
                            TRF_SPECIAL_ANTICOLL);
    if (rc != TRF_OK)
        return rc;

    rc = trf7970a_read_irq_status(&irq);
    if (rc != TRF_OK)
        return rc;

    /* REQA is a 7-bit short frame, so build its TX sequence explicitly. */
    {
        uint8_t tx[6];
        tx[0] = TRF_SPI_CMD(TRF_CMD_RESET_FIFO);
        tx[1] = TRF_SPI_CMD(TRF_CMD_TX_NO_CRC);
        tx[2] = TRF_SPI_CONT_WRITE(TRF_REG_TX_LENGTH_1);
        tx[3] = TRF_A_REQA_TXLEN1;
        tx[4] = TRF_A_REQA_TXLEN2;
        tx[5] = TRF_A_REQA_BYTE;

        rc = trf7970a_spi_transaction(tx, NULL, sizeof(tx));
        if (rc != TRF_OK)
            return rc;
    }

    rc = wait_for_rx_complete(&irq);
    if (rc != TRF_OK)
        return (rc == TRF_ERR_TIMEOUT) ? TRF_ERR_NO_TAG : rc;

    rc = trf7970a_read_reg(TRF_REG_FIFO_STATUS, &fifo_status);
    if (rc != TRF_OK)
        return rc;
    trf_last_fifo_status = fifo_status;

    if (fifo_status & TRF_FIFO_OVERFLOW)
        return TRF_ERR_OVERFLOW;

    if ((fifo_status & TRF_FIFO_COUNT_MASK) != 2U)
        return TRF_ERR_UNEXPECTED_LEN;

    rc = trf7970a_read_fifo(rx, sizeof(rx));
    if (rc != TRF_OK)
        return rc;

    atqa[0] = rx[0];
    atqa[1] = rx[1];
    return TRF_OK;
}

static int anticollision_level_impl(uint8_t sel,
                                    const uint8_t prefix[4],
                                    uint8_t prefix_bits,
                                    uint8_t uid[4],
                                    uint8_t *bcc,
                                    uint8_t *collision_count,
                                    trf14443a_branch_t *branch_stack,
                                    uint8_t *branch_count,
                                    uint8_t branch_capacity)
{
    uint8_t criterion[TRF_MAX_UID_BYTES] = {0U, 0U, 0U, 0U, 0U};
    uint8_t rx_fifo[TRF_MAX_UID_BYTES] = {0U, 0U, 0U, 0U, 0U};
    uint8_t nvb = TRF_A_NVB_INIT;
    uint8_t known_bits = 0U;
    uint8_t collisions = 0U;
    uint8_t bit;
    int rc;

    if (uid == NULL || bcc == NULL || collision_count == NULL ||
        prefix_bits > TRF_MAX_UID_BITS ||
        (prefix_bits != 0U && prefix == NULL) ||
        ((branch_stack == NULL) != (branch_count == NULL)))
        return TRF_ERR_ARG;

    if (branch_stack != NULL && *branch_count > branch_capacity)
        return TRF_ERR_ARG;

    bit_clear(criterion, sizeof(criterion));
    bit_clear(rx_fifo, sizeof(rx_fifo));

    if (prefix_bits != 0U) {
        append_bits_lsb(criterion, 0U, prefix, prefix_bits);
        /* Ignore any caller-supplied bits beyond the declared prefix. */
        for (bit = prefix_bits; bit < TRF_MAX_UID_BITS; ++bit)
            bit_set(criterion, bit, 0U);
        known_bits = prefix_bits;
        nvb = (uint8_t)(((2U + (known_bits / 8U)) << 4) |
                        (known_bits & 0x07U));
    }

    rc = trf7970a_write_reg(TRF_REG_ISO_CONTROL, TRF_ISO_A_106_NO_CRC);
    if (rc != TRF_OK)
        return rc;

    rc = trf7970a_write_reg(TRF_REG_SPECIAL_FUNCTION,
                            TRF_SPECIAL_ANTICOLL);
    if (rc != TRF_OK)
        return rc;

    while (1) {
        uint8_t irq = 0U;
        uint8_t fifo_status = 0U;
        uint8_t fifo_count;
        uint8_t end_bits;
        uint8_t expected_count;
        uint8_t collision_position = 0U;
        uint8_t start_byte;
        uint8_t end_byte;
        uint8_t bit;
        size_t i;
        
        /* All 32 UID bits are known; BCC can be derived and SELECT can follow. */
        if (known_bits >= TRF_MAX_UID_BITS) {
            for (i = 0U; i < 4U; ++i)
                uid[i] = criterion[i];
           
            *bcc = (uint8_t)(uid[0] ^ uid[1] ^ uid[2] ^ uid[3]);
            *collision_count = collisions;
            return TRF_OK;
        }

        rc = trf7970a_read_irq_status(&irq);
        if (rc != TRF_OK)
            return rc;

        rc = send_sdd(sel, nvb, criterion, known_bits);
        if (rc != TRF_OK)
            return rc;

        rc = wait_for_rx_complete(&irq);
        if (rc == TRF_ERR_COLLISION) {
            uint8_t valid_uid_bits = 0U;
           
            if (++collisions > TRF_MAX_COLLISIONS)
                return TRF_ERR_MULTI_TAG;
            rc = trf7970a_read_collision_position(&collision_position);
            if (rc != TRF_OK)
                return rc;
            trf_last_collision_position = collision_position;
           
            rc = collision_position_to_uid_bits(collision_position,
                                                &valid_uid_bits);
            if (rc != TRF_OK)
                return rc;
           
            /* A valid collision must occur after all bits already selected. */
            if (valid_uid_bits < known_bits)
                return TRF_ERR_UNEXPECTED_LEN;
            rc = trf7970a_read_reg(TRF_REG_FIFO_STATUS, &fifo_status);
            if (rc != TRF_OK)
                return rc;
            trf_last_fifo_status = fifo_status;
            
            if (fifo_status & TRF_FIFO_OVERFLOW)
                return TRF_ERR_OVERFLOW;
            fifo_count = (uint8_t)(fifo_status & TRF_FIFO_COUNT_MASK);
            /*
             * The TRF7970A FIFO bytes remain aligned to their original UID
             * byte boundaries. For a partial NVB, the first FIFO byte holds
             * the remaining bits in their original bit positions; subsequent
             * FIFO bytes are the following UID bytes.
             *
             * Example:
             *   known_bits = 7
             *   UID0 bit7 is still pending
             *   FIFO[0] contains that bit at bit7, FIFO[1] is UID1, etc.
             */
            start_byte = (uint8_t)(known_bits / 8U);
            if (valid_uid_bits > known_bits) {
                end_byte = (uint8_t)((valid_uid_bits - 1U) / 8U);
                expected_count = (uint8_t)(end_byte - start_byte + 1U);
            } else {
                expected_count = 0U;
            }
           
            if (fifo_count < expected_count || fifo_count > TRF_MAX_UID_BYTES)
                return TRF_ERR_UNEXPECTED_LEN;
            
            bit_clear(rx_fifo, sizeof(rx_fifo));
            if (fifo_count != 0U) {
                rc = trf7970a_read_fifo(rx_fifo, fifo_count);
                if (rc != TRF_OK)
                    return rc;
            }
            
            /* Preserve the already-selected UID prefix and merge new valid bits. */
            for (bit = known_bits; bit < valid_uid_bits; ++bit) {
                uint8_t src_byte = (uint8_t)((bit / 8U) - start_byte);
                uint8_t value = bit_get(rx_fifo, (uint8_t)(src_byte * 8U + (bit & 0x07U)));
                bit_set(criterion, bit, value);
            }

            /* Save the other branch for later inventory traversal. */
            if (branch_stack != NULL) {
                trf14443a_branch_t alternate;
                if (*branch_count >= branch_capacity)
                    return TRF_ERR_BRANCH_OVERFLOW;
                alternate.sel = sel;
                for (i = 0U; i < 4U; ++i)
                    alternate.prefix[i] = criterion[i];
                bit_set(alternate.prefix, valid_uid_bits, 0U);
                alternate.prefix_bits = (uint8_t)(valid_uid_bits + 1U);
                alternate.uid_prefix[0] = 0U;
                alternate.uid_prefix[1] = 0U;
                alternate.uid_prefix[2] = 0U;
                alternate.uid_prefix_len = 0U;
                alternate.parent_collision_count = 0U;
                branch_stack[*branch_count] = alternate;
                ++(*branch_count);
            }
            
            /* The PCD chooses the value of the colliding bit. Choosing 1 is
             * deterministic and guaranteed to select one of the two branches
             * that caused the collision.
             * Follow bit 1 now; the bit-0 branch remains on the stack. */
            bit_set(criterion, valid_uid_bits, 1U);
            known_bits = (uint8_t)(valid_uid_bits + 1U);
            
            /* Encode exactly the number of UID bits now known. */
            nvb = (uint8_t)(((2U + (known_bits / 8U)) << 4) |
                            (known_bits & 0x07U));
            continue;
        }
        
        if (rc != TRF_OK)
            return rc;
        
        /* No collision: merge the remaining UID+BCC bits into their original positions. */
        end_bits = 40U;
        start_byte = (uint8_t)(known_bits / 8U);
        end_byte = (uint8_t)((end_bits - 1U) / 8U);
        expected_count = (uint8_t)(end_byte - start_byte + 1U);
        
        rc = trf7970a_read_reg(TRF_REG_FIFO_STATUS, &fifo_status);
        if (rc != TRF_OK)
            return rc;
        trf_last_fifo_status = fifo_status;
        
        if (fifo_status & TRF_FIFO_OVERFLOW)
            return TRF_ERR_OVERFLOW;
        fifo_count = (uint8_t)(fifo_status & TRF_FIFO_COUNT_MASK);
        if (fifo_count < expected_count || fifo_count > TRF_MAX_UID_BYTES)
            return TRF_ERR_UNEXPECTED_LEN;
        for (i = 0U; i < TRF_MAX_UID_BYTES; ++i){
            rx_fifo[i] = 0U;
        }
            rc = trf7970a_read_fifo(rx_fifo, fifo_count);
        if (rc != TRF_OK)
            return rc;
       
        for (bit = known_bits; bit < end_bits; ++bit) {
            uint8_t src_byte = (uint8_t)((bit / 8U) - start_byte);
            uint8_t value = bit_get(rx_fifo, (uint8_t)(src_byte * 8U + (bit & 0x07U)));
            bit_set(criterion, bit, value);
        }
        
        for (i = 0U; i < 4U; ++i)
            uid[i] = criterion[i];
        *bcc = criterion[4];
        *collision_count = collisions;
        
        if ((uint8_t)(uid[0] ^ uid[1] ^ uid[2] ^ uid[3]) != *bcc)
            return TRF_ERR_BCC;
        
        return TRF_OK;
    }
}

/*
 * Run anti-collision for one ISO14443-A cascade level.
 *
 * `sel` must be TRF_A_SEL_CL1 (0x93) or TRF_A_SEL_CL2 (0x95).
 * `uid_part[0..3]` is the four-byte cascade data block. At CL1 for a 7-byte
 * UID, uid_part[0] is the Cascade Tag (0x88), and only uid_part[1..3] are
 * actual UID bytes. At CL2 for a 7-byte UID, all four bytes are UID bytes.
 *
 * The existing collision-resolution algorithm is deliberately retained; only
 * the cascade selector has been parameterized.
 */
int trf7970a_14443a_anticollision_level_ex(
    uint8_t sel,
    const uint8_t prefix[4],
    uint8_t prefix_bits,
    uint8_t uid_part[4],
    uint8_t *bcc,
    uint8_t *collision_count,
    trf14443a_branch_t *branch_stack,
    uint8_t *branch_count,
    uint8_t branch_capacity)
{
    if (sel != TRF_A_SEL_CL1 && sel != TRF_A_SEL_CL2)
        return TRF_ERR_ARG;

    return anticollision_level_impl(sel, prefix, prefix_bits,
                                    uid_part, bcc, collision_count,
                                    branch_stack, branch_count,
                                    branch_capacity);
}

int trf7970a_14443a_anticollision_level(uint8_t sel,
                                        uint8_t uid_part[4],
                                        uint8_t *bcc,
                                        uint8_t *collision_count)
{
    if (sel != TRF_A_SEL_CL1 && sel != TRF_A_SEL_CL2)
        return TRF_ERR_ARG;

    return anticollision_level_impl(sel, NULL, 0U,
                                    uid_part, bcc, collision_count,
                                    NULL, NULL, 0U);
}

int trf7970a_14443a_anticollision_cl1_full(uint8_t uid[4],
                                            uint8_t *bcc,
                                            uint8_t *collision_count)
{
    return trf7970a_14443a_anticollision_level(TRF_A_SEL_CL1,
                                                uid,
                                                bcc,
                                                collision_count);
}

int trf7970a_14443a_anticollision_cl2_full(uint8_t uid_part[4],
                                            uint8_t *bcc,
                                            uint8_t *collision_count)
{
    return trf7970a_14443a_anticollision_level(TRF_A_SEL_CL2,
                                                uid_part,
                                                bcc,
                                                collision_count);
}

static int select_level_impl(uint8_t sel, const uint8_t uid[4], uint8_t bcc, uint8_t *sak)
{
    uint8_t frame[7];
    uint8_t tx[12];
    uint8_t rx[1];
    uint8_t irq = 0U;
    uint8_t fifo_status = 0U;
    int rc;
    size_t i;
    
    if (uid == NULL || sak == NULL)
        return TRF_ERR_ARG;
   
    frame[0] = sel;
    frame[1] = TRF_A_NVB_FULL;
    frame[2] = uid[0];
    frame[3] = uid[1];
    frame[4] = uid[2];
    frame[5] = uid[3];
    frame[6] = bcc;
    
    rc = trf7970a_write_reg(TRF_REG_ISO_CONTROL, TRF_ISO_A_106_CRC);
    if (rc != TRF_OK)
        return rc;
    
    rc = trf7970a_write_reg(TRF_REG_SPECIAL_FUNCTION,
                            TRF_SPECIAL_NORMAL);
    if (rc != TRF_OK)
        return rc;
    
    rc = trf7970a_read_irq_status(&irq);
    if (rc != TRF_OK)
        return rc;

    tx[0] = TRF_SPI_CMD(TRF_CMD_RESET_FIFO);
    tx[1] = TRF_SPI_CMD(TRF_CMD_TX_CRC);
    tx[2] = TRF_SPI_CONT_WRITE(TRF_REG_TX_LENGTH_1);
    tx[3] = 0x00U;
    tx[4] = 0x70U;
    for (i = 0U; i < sizeof(frame); ++i)
        tx[5U + i] = frame[i];
    rc = trf7970a_spi_transaction(tx, NULL, 12U);
    if (rc != TRF_OK)
        return rc;
    
    rc = wait_for_rx_complete(&irq);
    if (rc != TRF_OK)
        return rc;
    
    rc = trf7970a_read_reg(TRF_REG_FIFO_STATUS, &fifo_status);
    if (rc != TRF_OK)
        return rc;
    trf_last_fifo_status = fifo_status;
    
    if (fifo_status & TRF_FIFO_OVERFLOW)
        return TRF_ERR_OVERFLOW;
    
    if ((fifo_status & TRF_FIFO_COUNT_MASK) != 1U)
        return TRF_ERR_UNEXPECTED_LEN;
    
    rc = trf7970a_read_fifo(rx, sizeof(rx));
    if (rc != TRF_OK)
        return rc;
    
    *sak = rx[0];
    return TRF_OK;
}

/* SELECT one already-resolved cascade block (four data bytes plus BCC). */
int trf7970a_14443a_select_level(uint8_t sel,
                                 const uint8_t uid_part[4],
                                 uint8_t bcc,
                                 uint8_t *sak)
{
    if (sel != TRF_A_SEL_CL1 && sel != TRF_A_SEL_CL2)
        return TRF_ERR_ARG;

    return select_level_impl(sel, uid_part, bcc, sak);
}

int trf7970a_14443a_select_cl1(const uint8_t uid[4], uint8_t bcc, uint8_t *sak)
{
    return trf7970a_14443a_select_level(TRF_A_SEL_CL1, uid, bcc, sak);
}

int trf7970a_14443a_select_cl2(const uint8_t uid_part[4], uint8_t bcc, uint8_t *sak)
{
    return trf7970a_14443a_select_level(TRF_A_SEL_CL2, uid_part, bcc, sak);
}

/*
 * Complete Type-A inventory for 4-byte and 7-byte UIDs.
 * CL3 is intentionally not implemented. The caller receives the final SAK.
 */
int trf7970a_14443a_inventory(trf14443a_card_t *card)
{
    uint8_t cl1_data[4] = {0U, 0U, 0U, 0U};
    uint8_t cl2_data[4] = {0U, 0U, 0U, 0U};
    uint8_t cl1_bcc = 0U;
    uint8_t cl2_bcc = 0U;
    uint8_t cl1_collisions = 0U;
    uint8_t cl2_collisions = 0U;
    uint8_t cl1_sak = 0U;
    uint8_t cl2_sak = 0U;
    uint8_t has_cascade_tag;
    uint8_t sak_requests_cascade;
    size_t i;
    int rc;

    if (card == NULL)
        return TRF_ERR_ARG;

    for (i = 0U; i < sizeof(card->atqa); ++i)
        card->atqa[i] = 0U;
    for (i = 0U; i < sizeof(card->uid); ++i)
        card->uid[i] = 0U;
    card->uid_len = 0U;
    card->sak = 0U;
    card->cascade_levels = 0U;
    card->collision_count = 0U;

    rc = trf7970a_14443a_reqa(card->atqa);
    if (rc != TRF_OK)
        return rc;

    rc = trf7970a_14443a_anticollision_cl1_full(cl1_data,
                                                 &cl1_bcc,
                                                 &cl1_collisions);
    if (rc != TRF_OK)
        return rc;

    rc = trf7970a_14443a_select_cl1(cl1_data, cl1_bcc, &cl1_sak);
    if (rc != TRF_OK)
        return rc;

    card->cascade_levels = 1U;
    card->collision_count = cl1_collisions;

    has_cascade_tag = (uint8_t)(cl1_data[0] == TRF_A_CASCADE_TAG);
    sak_requests_cascade = (uint8_t)((cl1_sak & TRF_SAK_CASCADE) != 0U);

    /* A cascade SAK and the CL1 Cascade Tag must agree. */
    if (has_cascade_tag != sak_requests_cascade)
        return TRF_ERR_CASCADE;

    if (!sak_requests_cascade) {
        /* A four-byte UID: all four CL1 cascade data bytes are UID bytes. */
        for (i = 0U; i < 4U; ++i)
            card->uid[i] = cl1_data[i];
        card->uid_len = 4U;
        card->sak = cl1_sak;
        return TRF_OK;
    }

    /* Seven-byte UID: CL1 data = CT + first three UID bytes. */
    card->uid[0] = cl1_data[1];
    card->uid[1] = cl1_data[2];
    card->uid[2] = cl1_data[3];

    rc = trf7970a_14443a_anticollision_cl2_full(cl2_data,
                                                 &cl2_bcc,
                                                 &cl2_collisions);
    if (rc != TRF_OK)
        return rc;

    rc = trf7970a_14443a_select_cl2(cl2_data, cl2_bcc, &cl2_sak);
    if (rc != TRF_OK)
        return rc;

    card->cascade_levels = 2U;
    card->collision_count = (uint8_t)(cl1_collisions + cl2_collisions);

    /* A CT/cascade SAK at CL2 means a further cascade level is required. */
    has_cascade_tag = (uint8_t)(cl2_data[0] == TRF_A_CASCADE_TAG);
    sak_requests_cascade = (uint8_t)((cl2_sak & TRF_SAK_CASCADE) != 0U);
    if (has_cascade_tag || sak_requests_cascade)
        return TRF_ERR_CASCADE;

    for (i = 0U; i < 4U; ++i)
        card->uid[3U + i] = cl2_data[i];

    card->uid_len = 7U;
    card->sak = cl2_sak;
    return TRF_OK;
}

int trf7970a_14443a_halt_selected(void)
{
    static const uint8_t halt_frame[] = {
        TRF_A_HALT_0,
        TRF_A_HALT_1
    };
    uint8_t tx[7];
    uint8_t irq = 0U;
    int rc;
    size_t i;
    
    rc = trf7970a_write_reg(TRF_REG_ISO_CONTROL, TRF_ISO_A_106_CRC);
    if (rc != TRF_OK)
        return rc;
    
    rc = trf7970a_write_reg(TRF_REG_SPECIAL_FUNCTION,
                            TRF_SPECIAL_NORMAL);
    if (rc != TRF_OK)
        return rc;
    
    rc = trf7970a_read_irq_status(&irq);
    if (rc != TRF_OK)
        return rc;
    tx[0] = TRF_SPI_CMD(TRF_CMD_RESET_FIFO);
    tx[1] = TRF_SPI_CMD(TRF_CMD_TX_CRC);
    tx[2] = TRF_SPI_CONT_WRITE(TRF_REG_TX_LENGTH_1);
    tx[3] = 0x00U;
    tx[4] = 0x20U;
    for (i = 0U; i < sizeof(halt_frame); ++i)
        tx[5U + i] = halt_frame[i];
    
    rc = trf7970a_spi_transaction(tx, NULL, 7U);
    if (rc != TRF_OK)
        return rc;
    /* HALT has no response; only wait for the transmitter to finish. */
   
    rc = wait_for_tx_complete(&irq);
    if (rc != TRF_OK)
        return rc;
    
    /* Leave a small protocol guard time before the next REQA. */
    delay_us(1000U);
    return TRF_OK;
}