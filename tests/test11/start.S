/*
 * PicoSoC bare-metal startup for Phase 4.
 *
 * CPU reset address:
 *   0x0028_0000 -> start
 *
 * CPU IRQ address:
 *   0x0028_0010 -> irq_vector
 *
 * The reset and IRQ vectors are fixed by the PicoRV32 configuration and
 * therefore must remain exactly 16 bytes apart and 16 bytes in size.
 */

.section .text.start, "ax", @progbits
.globl start
.type start, @function

.option push
.option norvc
start:
    jal     zero, boot_start
    nop
    nop
    nop
.option pop
.size start, .-start


.section .text.irq, "ax", @progbits
.globl irq_vector
.type irq_vector, @function

.option push
.option norvc
irq_vector:
    jal     zero, irq_handler
    nop
    nop
    nop
.option pop
.size irq_vector, .-irq_vector


.section .text, "ax", @progbits
.globl boot_start
.type boot_start, @function

boot_start:
    /* 16 KiB SRAM: top of stack is 0x0000_4000. */
    la      sp, _stack_top

    /* Initialize GCC global pointer for small-data addressing. */
    .option push
    .option norelax
    la      gp, __global_pointer$
    .option pop

    /* Copy initialized data from its XIP load address into SRAM. */
    la      t0, _sidata
    la      t1, _sdata
    la      t2, _edata

.Lcopy_data:
    bgeu    t1, t2, .Lclear_bss
    lw      t3, 0(t0)
    sw      t3, 0(t1)
    addi    t0, t0, 4
    addi    t1, t1, 4
    j       .Lcopy_data

.Lclear_bss:
    /* Clear .bss. */
    la      t0, _sbss
    la      t1, _ebss

.Lzero_bss:
    bgeu    t0, t1, .Lcall_main
    sw      zero, 0(t0)
    addi    t0, t0, 4
    j       .Lzero_bss

.Lcall_main:
    call    main

.Lmain_return:
    /* main() should not return in this bare-metal image. */
    j       .Lmain_return

.size boot_start, .-boot_start


.section .text.irq_handler, "ax", @progbits
.globl irq_handler
.type irq_handler, @function

/*
 * Phase 4 does not use the PicoRV32 CPU IRQ path.
 * Timer and TRF IRQ signals are therefore deliberately not routed into a
 * software interrupt handler in this phase. An unexpected CPU IRQ is trapped.
 */
.option push
.option norvc
irq_handler:
    j       irq_handler
.option pop
.size irq_handler, .-irq_handler
