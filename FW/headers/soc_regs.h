#ifndef SOC_REGS_H
#define SOC_REGS_H

#include <stdint.h>
#include <stddef.h>

#define SYS_CLK_HZ 50000000UL

/* Native PicoSoC UART */
#define REG_UART_CLKDIV (*(volatile uint32_t *)0x02000004UL)
#define REG_UART_DATA   (*(volatile uint32_t *)0x02000008UL)

/* Peripheral base addresses selected by the current top-level decoder. */
#define REG_SPI_BASE   0x04000000UL
#define REG_TIMER_BASE 0x05000000UL
#define REG_GPIO_BASE  0x07000000UL
#define REG_WDT_BASE   0x08000010UL

/* AFE SPI master */
typedef struct {
    volatile uint32_t CTRL;        /* 0x00 */
    volatile uint32_t STATUS;      /* 0x04 */
    volatile uint32_t TX_DATA;     /* 0x08 */
    volatile uint32_t RX_DATA;     /* 0x0C */
    volatile uint32_t WATERMARK;   /* 0x10 */
    volatile uint32_t EVENTS;      /* 0x14 */
} spi_regs_t;

#define SPI ((spi_regs_t *)REG_SPI_BASE)

#define SPI_CTRL_EN_BIT           0U
#define SPI_CTRL_SS_SHIFT         1U
#define SPI_CTRL_IRQ_EN_BIT       8U
#define SPI_CTRL_CLKDIV_SHIFT     16U

#define SPI_SS0                   0x1UL
#define SPI_SS1                   0x2UL
#define SPI_CLKDIV_DEFAULT        11U

#define SPI_CTRL_VALUE(en, ss, clkdiv) \
    (((en) ? (1UL << SPI_CTRL_EN_BIT) : 0UL) | \
     (((uint32_t)(ss) & 0x3UL) << SPI_CTRL_SS_SHIFT) | \
     (((uint32_t)(clkdiv) & 0xFFUL) << SPI_CTRL_CLKDIV_SHIFT))

#define SPI_STATUS_TX_EMPTY_BIT   0U
#define SPI_STATUS_TX_FULL_BIT    1U
#define SPI_STATUS_RX_EMPTY_BIT   2U
#define SPI_STATUS_RX_FULL_BIT    3U
#define SPI_STATUS_TX_COUNT_SHIFT 8U
#define SPI_STATUS_RX_COUNT_SHIFT 16U
#define SPI_STATUS_COUNT_MASK     0x7FUL

#define SPI_STATUS_TX_EMPTY       (1UL << SPI_STATUS_TX_EMPTY_BIT)
#define SPI_STATUS_TX_FULL        (1UL << SPI_STATUS_TX_FULL_BIT)
#define SPI_STATUS_RX_EMPTY       (1UL << SPI_STATUS_RX_EMPTY_BIT)
#define SPI_STATUS_RX_FULL        (1UL << SPI_STATUS_RX_FULL_BIT)

#define SPI_STATUS_TX_COUNT(v) \
    (((uint32_t)(v) >> SPI_STATUS_TX_COUNT_SHIFT) & SPI_STATUS_COUNT_MASK)
#define SPI_STATUS_RX_COUNT(v) \
    (((uint32_t)(v) >> SPI_STATUS_RX_COUNT_SHIFT) & SPI_STATUS_COUNT_MASK)

#define SPI_EVENT_TX_EMPTY        (1UL << 0)
#define SPI_EVENT_RX_WATERMARK    (1UL << 1)
#define SPI_EVENT_BURST_DONE      (1UL << 2)
#define SPI_EVENT_RX_OVERFLOW     (1UL << 3)
#define SPI_EVENT_ALL             0x0FUL

/* GPIO */
#define REG_GPIO_OUT (*(volatile uint32_t *)(REG_GPIO_BASE + 0x00UL))
#define REG_GPIO_IN  (*(volatile uint32_t *)(REG_GPIO_BASE + 0x04UL))

#define TRF_EN_GPIO_BIT  0U
#define TRF_EN_GPIO_MASK (1UL << TRF_EN_GPIO_BIT)
#define TRF_IRQ_GPIO_BIT 0U
#define TRF_IRQ_GPIO_MASK (1UL << TRF_IRQ_GPIO_BIT)

/* Normal timer: local base = 0x05000000 */
typedef struct {
    volatile uint32_t CTRL;        /* 0x00 */
    volatile uint32_t RELOAD;      /* 0x04 */
    volatile uint32_t CURRENT;     /* 0x08 */
    volatile uint32_t STATUS;      /* 0x0C */
} timer_regs_t;

#define TIMER ((timer_regs_t *)REG_TIMER_BASE)

#define TIMER_CTRL_ENABLE      (1UL << 0)
#define TIMER_CTRL_AUTO_RELOAD (1UL << 1)
#define TIMER_CTRL_IRQ_ENABLE  (1UL << 2)
#define TIMER_STATUS_TIMEOUT   (1UL << 0)

/* Current minimal WDT: local base = 0x08000010 */
typedef struct {
    volatile uint32_t CTRL;        /* 0x00 */
    volatile uint32_t LIMIT;       /* 0x04 */
    volatile uint32_t COUNT;       /* 0x08 */
    volatile uint32_t PET;         /* 0x0C */
    volatile uint32_t RESET_COUNT; /* 0x10 */
    volatile uint32_t THRESHOLD;   /* 0x14 */
    volatile uint32_t STATUS;      /* 0x18 */
} wdt_regs_t;

#define WDT ((wdt_regs_t *)REG_WDT_BASE)

#define WDT_CTRL_ENABLE      (1UL << 0)
#define WDT_STATUS_ENABLE    (1UL << 0)
#define WDT_STATUS_SAFE_MODE (1UL << 1)
#define WDT_STATUS_RESET_ACTIVE (1UL << 2)
#define WDT_STATUS_RESET_SEEN (1UL << 3)
#define WDT_PET_MAGIC        0x5A5A5A5AUL

static inline void wdt_feed(void)
{
    WDT->PET = WDT_PET_MAGIC;
}

#endif /* SOC_REGS_H */
