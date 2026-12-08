/* Linker script for STM32H723VGTx (matching MDK-ARM/MyLegwheel.sct layout)
 * - FLASH:   0x08000000 .. 0x080BFFFF (768 KiB firmware; 0x080C0000..0x080FFFFF reserved for Flash logs)
 * - DTCMRAM: 0x20000000 .. 0x2001FFFF (128 KiB fast data / heap / stack)
 * - AXISRAM: 0x24000000 .. 0x2404FFFF (320 KiB DMA buffers and LQR record buffer)
 */

ENTRY(Reset_Handler)

_estack = ORIGIN(DTCMRAM) + LENGTH(DTCMRAM);
_Min_Heap_Size  = 0x0400;
_Min_Stack_Size = 0x1000;

MEMORY
{
  FLASH   (rx)  : ORIGIN = 0x08000000, LENGTH = 768K
  DTCMRAM (xrw) : ORIGIN = 0x20000000, LENGTH = 128K
  LED_DMA (rw)  : ORIGIN = 0x24000000, LENGTH = 1K
  SBUS_DMA(rw)  : ORIGIN = 0x24000400, LENGTH = 1K
  LQR_REC (rw)  : ORIGIN = 0x24001000, LENGTH = 256K
  PARK_REC (rw) : ORIGIN = 0x24041000, LENGTH = 60K
}

SECTIONS
{
  .isr_vector :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector))
    . = ALIGN(4);
  } >FLASH

  .text :
  {
    . = ALIGN(4);
    *(.text)
    *(.text*)
    *(.glue_7)
    *(.glue_7t)
    *(.eh_frame)
    KEEP(*(.init))
    KEEP(*(.fini))
    . = ALIGN(4);
    _etext = .;
  } >FLASH

  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)
    *(.rodata*)
    . = ALIGN(4);
  } >FLASH

  .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } >FLASH
  .ARM : {
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
  } >FLASH

  .preinit_array :
  {
    PROVIDE_HIDDEN(__preinit_array_start = .);
    KEEP(*(.preinit_array*))
    PROVIDE_HIDDEN(__preinit_array_end = .);
  } >FLASH

  .init_array :
  {
    PROVIDE_HIDDEN(__init_array_start = .);
    KEEP(*(SORT(.init_array.*)))
    KEEP(*(.init_array*))
    PROVIDE_HIDDEN(__init_array_end = .);
  } >FLASH

  .fini_array :
  {
    PROVIDE_HIDDEN(__fini_array_start = .);
    KEEP(*(SORT(.fini_array.*)))
    KEEP(*(.fini_array*))
    PROVIDE_HIDDEN(__fini_array_end = .);
  } >FLASH

  _sidata = LOADADDR(.data);

  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    *(.data)
    *(.data*)
    . = ALIGN(4);
    _edata = .;
  } >DTCMRAM AT> FLASH

  .led_dma (NOLOAD) :
  {
    . = ALIGN(4);
    *(.led_dma)
    *(.led_dma*)
    . = ALIGN(4);
  } >LED_DMA

  .sbus_dma (NOLOAD) :
  {
    . = ALIGN(4);
    *(.sbus_dma)
    *(.sbus_dma*)
    . = ALIGN(4);
  } >SBUS_DMA

  .bss.lqr_record (NOLOAD) :
  {
    . = ALIGN(4);
    *(.bss.lqr_record)
    *(.bss.lqr_record*)
    . = ALIGN(4);
  } >LQR_REC

  .bss.lqr_parking_trace (NOLOAD) :
  {
    KEEP(*(.bss.lqr_parking_trace))
  } >PARK_REC

  .bss :
  {
    . = ALIGN(4);
    _sbss = .;
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
    __bss_end__ = _ebss;
  } >DTCMRAM

  ._user_heap_stack :
  {
    . = ALIGN(8);
    PROVIDE(end = .);
    PROVIDE(_end = .);
    . = . + _Min_Heap_Size;
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } >DTCMRAM

  /DISCARD/ :
  {
    libc.a (*)
    libm.a (*)
    libgcc.a (*)
  }

  .ARM.attributes 0 : { *(.ARM.attributes) }
}
