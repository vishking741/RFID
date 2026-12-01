#include "rfid_firmware.h"

#define TRF_SPI_TIMEOUT_LOOPS 2000000UL
#define TRF_SPI_MAX_TRANSACTION 63U
#define TRF_SPI_BUFFER_SIZE 64U

static uint32_t spi_ctrl_word(void)
{
    return SPI_CTRL_VALUE(1, SPI_SS0, SPI_CLKDIV_DEFAULT);
}

static void spi_inactive_delay_us(uint32_t us)
{
#if defined(__riscv)
    uint32_t start, now;
    uint32_t cycles = (SYS_CLK_HZ / 1000000UL) * us;

    __asm__ volatile("rdcycle %0" : "=r"(start));
    do
    {
        __asm__ volatile("rdcycle %0" : "=r"(now));
        wdt_feed();
    } while ((now - start) < cycles);
#else
    volatile uint32_t loops = us * 100U;
    while (loops-- != 0U)
        wdt_feed();
#endif
}

static int spi_wait_tx_space(void)
{
    uint32_t guard = 0U;

    while (SPI_STATUS_TX_COUNT(SPI->STATUS) >= 64U)
    {
        wdt_feed();
        if (++guard >= TRF_SPI_TIMEOUT_LOOPS)
            return TRF_ERR_TIMEOUT;
    }
    return TRF_OK;
}

static int spi_wait_rx_byte(void)
{
    uint32_t guard = 0U;

    while (SPI_STATUS_RX_COUNT(SPI->STATUS) == 0U)
    {
        wdt_feed();
        if (++guard >= TRF_SPI_TIMEOUT_LOOPS)
            return TRF_ERR_TIMEOUT;
    }
    return TRF_OK;
}

int trf7970a_spi_init(void)
{
    SPI->CTRL = 0U;
    SPI->EVENTS = SPI_EVENT_ALL;
    return TRF_OK;
}

int trf7970a_spi_transaction(const uint8_t *tx, uint8_t *rx, size_t len)
{
    size_t i;
    uint8_t value;
    uint32_t guard = 0U;

    if (tx == NULL || len == 0U || len > TRF_SPI_MAX_TRANSACTION)
        return TRF_ERR_ARG;

    SPI->CTRL = 0U;
    SPI->EVENTS = SPI_EVENT_ALL;
    SPI->CTRL = spi_ctrl_word();

    for (i = 0U; i < len; ++i)
    {
        if (spi_wait_tx_space() != TRF_OK)
        {
            SPI->CTRL = 0U;
            return TRF_ERR_TIMEOUT;
        }
        SPI->TX_DATA = tx[i];
    }

    while ((SPI->EVENTS & SPI_EVENT_BURST_DONE) == 0U)
    {
        wdt_feed();
        if (++guard >= TRF_SPI_TIMEOUT_LOOPS)
        {
            SPI->CTRL = 0U;
            return TRF_ERR_TIMEOUT;
        }
    }

    for (i = 0U; i < len; ++i)
    {
        if (spi_wait_rx_byte() != TRF_OK)
        {
            SPI->CTRL = 0U;
            return TRF_ERR_TIMEOUT;
        }

        value = (uint8_t)SPI->RX_DATA;
        if (rx != NULL)
            rx[i] = value;
    }

    /* Current FPGA SPI RTL deasserts SS and flushes the local FIFOs. */
    SPI->CTRL = 0U;
    spi_inactive_delay_us(5U);
    return TRF_OK;
}

int trf7970a_command(uint8_t cmd)
{
    uint8_t tx[1];
    tx[0] = TRF_SPI_CMD(cmd);
    return trf7970a_spi_transaction(tx, NULL, sizeof(tx));
}

int trf7970a_write_reg(uint8_t reg, uint8_t value)
{
    uint8_t tx[2];
    tx[0] = TRF_SPI_ADDR(reg);
    tx[1] = value;
    return trf7970a_spi_transaction(tx, NULL, sizeof(tx));
}

int trf7970a_read_reg(uint8_t reg, uint8_t *value)
{
    uint8_t tx[2];
    uint8_t rx[2];
    int rc;

    if (value == NULL)
        return TRF_ERR_ARG;

    tx[0] = TRF_SPI_READ(reg);
    tx[1] = 0x00U;

    rc = trf7970a_spi_transaction(tx, rx, sizeof(tx));
    if (rc != TRF_OK)
        return rc;

    *value = rx[1];
    return TRF_OK;
}

int trf7970a_write_cont(uint8_t start_reg, const uint8_t *data, size_t len)
{
    uint8_t tx[TRF_SPI_BUFFER_SIZE];
    size_t i;

    if (data == NULL || len == 0U)
        return TRF_ERR_ARG;
    if (len + 1U > sizeof(tx) || len + 1U > TRF_SPI_MAX_TRANSACTION)
        return TRF_ERR_ARG;

    tx[0] = TRF_SPI_CONT_WRITE(start_reg);
    for (i = 0U; i < len; ++i)
        tx[i + 1U] = data[i];

    return trf7970a_spi_transaction(tx, NULL, len + 1U);
}

int trf7970a_read_cont(uint8_t start_reg, uint8_t *data, size_t len)
{
    uint8_t tx[TRF_SPI_BUFFER_SIZE];
    uint8_t rx[TRF_SPI_BUFFER_SIZE];
    size_t i;
    int rc;

    if (data == NULL || len == 0U)
        return TRF_ERR_ARG;
    if (len + 1U > sizeof(tx) || len + 1U > TRF_SPI_MAX_TRANSACTION)
        return TRF_ERR_ARG;

    tx[0] = TRF_SPI_CONT_READ(start_reg);
    for (i = 0U; i < len; ++i)
        tx[i + 1U] = 0x00U;

    rc = trf7970a_spi_transaction(tx, rx, len + 1U);
    if (rc != TRF_OK)
        return rc;

    for (i = 0U; i < len; ++i)
        data[i] = rx[i + 1U];

    return TRF_OK;
}

int trf7970a_read_fifo(uint8_t *data, size_t len)
{
    size_t done = 0U;

    if (data == NULL || len == 0U)
        return TRF_ERR_ARG;

    /* A single local SPI burst can return at most 62 FIFO data bytes. */
    while (done < len)
    {
        size_t chunk = len - done;
        if (chunk > 62U)
            chunk = 62U;

        {
            int rc = trf7970a_read_cont(TRF_REG_FIFO_IO,
                                        &data[done],
                                        chunk);
            if (rc != TRF_OK)
                return rc;
        }

        done += chunk;
    }

    return TRF_OK;
}

int trf7970a_read_irq_status(uint8_t *irq_status)
{
    uint8_t rx[2] = {0U, 0U};
    int rc;

    if (irq_status == NULL)
        return TRF_ERR_ARG;

    /*
     * TRF7970A requires an additional SPI clock after IRQ status 0x0C.
     * The second byte is the following register (0x0D) and is discarded.
     */
    rc = trf7970a_read_cont(TRF_REG_IRQ_STATUS, rx, 2U);
    if (rc != TRF_OK)
        return rc;

    *irq_status = rx[0];
    return TRF_OK;
}
