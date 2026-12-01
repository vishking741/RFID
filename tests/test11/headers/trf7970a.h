#ifndef TRF7970A_H
#define TRF7970A_H

#include <stdint.h>
#include <stddef.h>

/* ------------------------------------------------------------------------- */
/* TRF7970A registers used by the Phase-4 ISO/IEC 14443-A scanner.          */
/* ------------------------------------------------------------------------- */
#define TRF_REG_CHIP_STATUS          0x00U
#define TRF_REG_ISO_CONTROL          0x01U
#define TRF_REG_IRQ_STATUS           0x0CU
#define TRF_REG_IRQ_MASK             0x0DU
#define TRF_REG_COLLISION_POSITION   0x0EU
#define TRF_REG_RSSI_OSC_STATUS      0x0FU
#define TRF_REG_SPECIAL_FUNCTION     0x10U
#define TRF_REG_NFC_TARGET_LEVEL     0x18U
#define TRF_REG_FIFO_STATUS          0x1CU
#define TRF_REG_TX_LENGTH_1          0x1DU
#define TRF_REG_TX_LENGTH_2          0x1EU
#define TRF_REG_FIFO_IO              0x1FU

/* ------------------------------------------------------------------------- */
/* Direct commands.                                                         */
/* ------------------------------------------------------------------------- */
#define TRF_CMD_IDLE                 0x00U
#define TRF_CMD_SOFT_INIT            0x03U
#define TRF_CMD_RESET_FIFO           0x0FU
#define TRF_CMD_TX_NO_CRC            0x10U
#define TRF_CMD_TX_CRC               0x11U
#define TRF_CMD_BLOCK_RX             0x16U
#define TRF_CMD_ENABLE_RX            0x17U
#define TRF_CMD_TEST_INTERNAL_RF     0x18U
#define TRF_CMD_TEST_EXTERNAL_RF     0x19U

/* ------------------------------------------------------------------------- */
/* IRQ status bits.                                                         */
/* ------------------------------------------------------------------------- */
#define TRF_IRQ_TX                   0x80U
#define TRF_IRQ_RX                   0x40U
#define TRF_IRQ_FIFO                 0x20U
#define TRF_IRQ_CRC_ERROR            0x10U
#define TRF_IRQ_PARITY_ERROR         0x08U
#define TRF_IRQ_FRAME_ERROR          0x04U
#define TRF_IRQ_COLLISION            0x02U
#define TRF_IRQ_NO_RESPONSE          0x01U

/* ------------------------------------------------------------------------- */
/* FIFO status.                                                             */
/* ------------------------------------------------------------------------- */
#define TRF_FIFO_OVERFLOW            0x80U
#define TRF_FIFO_COUNT_MASK          0x7FU

/* ------------------------------------------------------------------------- */
/* ISO/IEC 14443-A / special-function configuration used by tested driver.  */
/* The 0x88 value is the tested 106-kbps RX-without-CRC configuration.       */
/* ------------------------------------------------------------------------- */
#define TRF_ISO_A_106_NO_CRC         0x88U
#define TRF_ISO_A_106_CRC            0x08U

/* 14443-A anticollision framing control used by the tested driver. */
#define TRF_SPECIAL_ANTICOLL         0x00U
#define TRF_SPECIAL_NORMAL           0x02U

/* ------------------------------------------------------------------------- */
/* ISO/IEC 14443-A cascade constants.                                      */
/* ------------------------------------------------------------------------- */
#define TRF_A_REQA_BYTE              0x26U
#define TRF_A_REQA_TXLEN1            0x00U
#define TRF_A_REQA_TXLEN2            0x0FU   /* 7-bit frame */
#define TRF_A_SEL_CL1                0x93U
#define TRF_A_SEL_CL2                0x95U
#define TRF_A_NVB_INIT               0x20U
#define TRF_A_NVB_FULL               0x70U
#define TRF_A_CASCADE_TAG            0x88U
#define TRF_A_HALT_0                 0x50U
#define TRF_A_HALT_1                 0x00U
#define TRF_SAK_CASCADE              0x04U

/* ------------------------------------------------------------------------- */
/* SPI command/address-byte encoding from the TRF7970A serial interface.    */
/* ------------------------------------------------------------------------- */
#define TRF_SPI_ADDR(reg)            ((uint8_t)((reg) & 0x1FU))
#define TRF_SPI_READ(reg)            ((uint8_t)(0x40U | ((reg) & 0x1FU)))
#define TRF_SPI_CONT_WRITE(reg)      ((uint8_t)(0x20U | ((reg) & 0x1FU)))
#define TRF_SPI_CONT_READ(reg)       ((uint8_t)(0x60U | ((reg) & 0x1FU)))
#define TRF_SPI_CMD(cmd)             ((uint8_t)(0x80U | ((cmd) & 0x1FU)))

/* ------------------------------------------------------------------------- */
/* Driver result codes.                                                     */
/* ------------------------------------------------------------------------- */
#define TRF_OK                       0
#define TRF_ERR_ARG                  (-1)
#define TRF_ERR_TIMEOUT              (-2)
#define TRF_ERR_NO_TAG               (-3)
#define TRF_ERR_COLLISION            (-4)
#define TRF_ERR_IRQ                  (-5)
#define TRF_ERR_OVERFLOW             (-6)
#define TRF_ERR_UNEXPECTED_LEN       (-7)
#define TRF_ERR_BCC                  (-8)
#define TRF_ERR_MULTI_TAG            (-9)
#define TRF_ERR_CASCADE              (-10)
#define TRF_ERR_BRANCH_OVERFLOW      (-11)
#define TRF_ERR_INVENTORY_FULL       (-12)

#define TRF14443A_MAX_BRANCHES       32U
#define TRF14443A_MAX_CARDS          16U

/* ------------------------------------------------------------------------- */
/* Low-level SPI transport.                                                 */
/* Implemented in trf7970a_spi.c.                                          */
/* ------------------------------------------------------------------------- */
int trf7970a_spi_init(void);
int trf7970a_spi_transaction(const uint8_t *tx, uint8_t *rx, size_t len);

int trf7970a_command(uint8_t cmd);
int trf7970a_write_reg(uint8_t reg, uint8_t value);
int trf7970a_read_reg(uint8_t reg, uint8_t *value);
int trf7970a_write_cont(uint8_t reg, const uint8_t *data, size_t len);
int trf7970a_read_fifo(uint8_t *data, size_t len);
int trf7970a_read_irq_status(uint8_t *irq_status);

/* ------------------------------------------------------------------------- */
/* AFE / protocol driver.                                                   */
/* ------------------------------------------------------------------------- */
void trf7970a_enable(int enable);
int trf7970a_wait_osc_ok(uint32_t timeout_us);
int trf7970a_init(void);
int trf7970a_field(int enable);

int trf7970a_14443a_setup(void);
int trf7970a_14443a_reqa(uint8_t atqa[2]);

/*
 * One deferred anti-collision branch. prefix_bits is the number of valid
 * UID/cascade-data bits in prefix[]; bits are packed LSB-first, matching the
 * existing driver implementation. sel is CL1 or CL2.
 */
typedef struct {
    uint8_t sel;
    uint8_t prefix[4];
    uint8_t prefix_bits;
    /* For a CL2 branch, retain the three UID bytes recovered at CL1. */
    uint8_t uid_prefix[3];
    uint8_t uid_prefix_len; /* 0 for CL1 branches; 3 for CL2 branches */
    uint8_t parent_collision_count; /* CL1 collisions that led to a CL2 branch */
} trf14443a_branch_t;

/*
 * Per-cascade-level anti-collision and SELECT APIs.
 *
 * The generic forms accept CL1 (0x93) or CL2 (0x95) and operate on ONE
 * 5-byte cascade block: four data bytes followed by BCC. At CL1 on a 7-byte
 * UID, data byte 0 is the Cascade Tag (0x88); at CL2 the four data bytes are
 * the remaining four UID bytes. These routines do not, by themselves,
 * assemble the complete seven-byte UID.
 */
int trf7970a_14443a_anticollision_level(uint8_t sel,
                                        uint8_t uid_part[4],
                                        uint8_t *bcc,
                                        uint8_t *collision_count);
/*
 * Extended resolver for multi-card inventory.
 * - prefix_bits=0 starts an unrestricted search for the given cascade level.
 * - Otherwise prefix[] constrains the next search to that UID-bit prefix.
 * - On every collision, the unchosen (bit-0) branch is appended to branch_stack.
 * - *branch_count is an in/out stack count; callers pop branches after SELECT
 *   and HALT of the currently selected card.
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
    uint8_t branch_capacity
);
int trf7970a_14443a_select_level(uint8_t sel,
                                 const uint8_t uid_part[4],
                                 uint8_t bcc,
                                 uint8_t *sak);

/* Existing CL1 APIs retained for backward compatibility. */
int trf7970a_14443a_anticollision_cl1_full(
    uint8_t uid[4],
    uint8_t *bcc,
    uint8_t *collision_count
);
int trf7970a_14443a_select_cl1(
    const uint8_t uid[4],
    uint8_t bcc,
    uint8_t *sak
);

/* New CL2 APIs: use directly for the second cascade level. */
int trf7970a_14443a_anticollision_cl2_full(
    uint8_t uid_part[4],
    uint8_t *bcc,
    uint8_t *collision_count
);
int trf7970a_14443a_select_cl2(
    const uint8_t uid_part[4],
    uint8_t bcc,
    uint8_t *sak
);

/* Single-card activation helper; this does not enumerate all PICCs. CL3 is not implemented. */
typedef struct {
    uint8_t atqa[2];
    uint8_t uid[7];
    uint8_t uid_len;          /* 4 or 7 on success */
    uint8_t sak;              /* SAK from the final SELECT */
    uint8_t cascade_levels;   /* 1 for 4-byte UID; 2 for 7-byte UID */
    uint8_t collision_count;  /* Total reported across CL1 and CL2 */
    uint8_t atqa_valid;       /* 1 = valid ATQA; 0 = unavailable/collision */
} trf14443a_card_t;

int trf7970a_14443a_inventory(trf14443a_card_t *card);
int trf7970a_14443a_halt_selected(void);

int trf7970a_read_collision_position(uint8_t *collision_position);
uint8_t trf7970a_last_irq_status(void);
uint8_t trf7970a_last_fifo_status(void);
uint8_t trf7970a_last_collision_position(void);

#endif /* TRF7970A_H */
