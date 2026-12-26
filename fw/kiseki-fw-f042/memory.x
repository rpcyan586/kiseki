/* STM32F042x6 behind an 8 KiB Katapult. The core has no vector offset
   register: SYSCFG maps the SRAM, which starts with the vectors' copy, to
   address 0. Its last 8 bytes are Katapult's request.

   The stack lies between the vectors and the statics, so an overflow never
   reaches a static; its lowest 8 words, an exception frame's worth, are a
   guard the loop checks. */
MEMORY {
  FLASH   : ORIGIN = 0x08002000, LENGTH = 24K
  VECTORS : ORIGIN = 0x20000000, LENGTH = 192
  STACK   : ORIGIN = 0x200000C0, LENGTH = 6K - 192 - 3K
  RAM     : ORIGIN = 0x20000C00, LENGTH = 3K - 8
  SLOT    : ORIGIN = 0x200017F8, LENGTH = 8
}
_stack_start = ORIGIN(STACK) + LENGTH(STACK);
_stack_end = ORIGIN(STACK);
SECTIONS {
  .kiseki_vectors (NOLOAD) : { KEEP(*(.bss.*RAM_VECTORS*)) } > VECTORS
  .kiseki_guard (NOLOAD) : { KEEP(*(.bss.*STACK_GUARD*)) } > STACK
  .kiseki_bootreq (NOLOAD) : { KEEP(*(.bss.*KATAPULT_SLOT*)) } > SLOT
}
ASSERT(SIZEOF(.kiseki_vectors) == 192, "the vectors' copy is not at the start of the SRAM");
ASSERT(SIZEOF(.kiseki_guard) == 32, "STACK_GUARD is not at the bottom of the stack");
ASSERT(SIZEOF(.kiseki_bootreq) == 8, "KATAPULT_SLOT is not in Katapult's request slot");
ASSERT(_stack_start == ORIGIN(RAM), "the stack does not end at the statics");
