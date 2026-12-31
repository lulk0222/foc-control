/* Entry point */
ENTRY(Reset_Handler)

/* Memory regions */
MEMORY
{
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 124K
  CONFIG (r)  : ORIGIN = 0x0801F000, LENGTH = 4K
  RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 32K
}

/* Stack top (end of RAM) */
_estack = ORIGIN(RAM) + LENGTH(RAM);

/* Bounds of the settings pages, end exclusive. */
_config_start = ORIGIN(CONFIG);
_config_end = _config_start + LENGTH(CONFIG);

/* Sections */
SECTIONS
{
  /* Vector table + code */
  .isr_vector :
  {
    KEEP(*(.isr_vector))
  } > FLASH

  .text :
  {
    *(.text)
    *(.text*)
    *(.rodata)
    *(.rodata*)

    KEEP(*(.init))
    KEEP(*(.fini))

    _etext = .;
  } > FLASH

  /* Initialized data (copied to RAM at startup) */
  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    *(.data)
    *(.data*)
    _edata = .;
    . = ALIGN(4);
  } > RAM AT > FLASH
  _sidata = LOADADDR(.data);
  /* Zero-initialized data */
  .bss :
  {
    _sbss = .;
    *(.bss)
    *(.bss*)
    *(COMMON)
    _ebss = .;
  } > RAM
  
  /* Ram critical func */
  .ramfunc :
  {
    . = ALIGN(4);
    _start_ram_func = .;
    *(.ramfunc)
    *(.ramfunc*)
    _end_ram_func = .;
    . = ALIGN(4);
  } > RAM AT > FLASH
  _siram_func = LOADADDR(.ramfunc);
  /* Heap + stack */
  ._user_heap_stack :
  {
    . = ALIGN(8);
    _end = .;

    . = . + 0x400; /* heap (1 KB) */
    . = . + 0x400; /* stack (1 KB) */

    . = ALIGN(8);
  } > RAM

  /* Runtime settings must stay out of the firmware image. */
  ._config_flash_memory (NOLOAD) :
  {
    KEEP(*(.config .config.*))
  } > CONFIG
}
