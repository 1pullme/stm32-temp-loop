/* Minimal startup file for STM32F103C8 (GCC / arm-none-eabi)
 * Vector table + reset handler. Peripheral IRQs are not used by this
 * project, so they all point at Default_Handler.
 */
    .syntax unified
    .cpu cortex-m3
    .thumb

    .section .isr_vector, "a", %progbits
    .type  g_pfnVectors, %object
    .size  g_pfnVectors, .-g_pfnVectors
g_pfnVectors:
    .word  _estack
    .word  Reset_Handler
    .word  Default_Handler        /* NMI        */
    .word  Default_Handler        /* HardFault  */
    .word  Default_Handler        /* MemManage  */
    .word  Default_Handler        /* BusFault   */
    .word  Default_Handler        /* UsageFault */
    .word  0
    .word  0
    .word  0
    .word  0
    .word  Default_Handler        /* SVCall     */
    .word  Default_Handler        /* DebugMon   */
    .word  0
    .word  Default_Handler        /* PendSV     */
    .word  SysTick_Handler        /* SysTick    */
    .rept  37
    .word  Default_Handler
    .endr
    .word  USART1_Handler         /* IRQ 37: USART1 */

    .text
    .thumb_func
    .global Reset_Handler
    .type   Reset_Handler, %function
Reset_Handler:
    /* copy .data from flash to RAM */
    ldr   r0, =_sidata
    ldr   r1, =_sdata
    ldr   r2, =_edata
1:  cmp   r1, r2
    beq   2f
    ldr   r3, [r0], #4
    str   r3, [r1], #4
    b     1b

    /* zero .bss */
2:  ldr   r1, =_sbss
    ldr   r2, =_ebss
    movs  r3, #0
3:  cmp   r1, r2
    beq   4f
    str   r3, [r1], #4
    b     3b

4:  bl    main
5:  b     5b

    .thumb_func
    .global Default_Handler
    .type   Default_Handler, %function
Default_Handler:
    b     .
