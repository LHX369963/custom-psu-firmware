#ifndef BOOTLOADER_INTERFACE_H
#define BOOTLOADER_INTERFACE_H

#include <stdint.h>

/* The linker starts the stack immediately below this reserved last SRAM word.
   The word survives NVIC_SystemReset and is consumed by the bootloader. */
#define BOOTLOADER_REQUEST_ADDRESS 0x20004FFCu
#define BOOTLOADER_REQUEST_MAGIC   0x42544C31u

static inline void Bootloader_Request(void)
{
  *(volatile uint32_t *)BOOTLOADER_REQUEST_ADDRESS =
      BOOTLOADER_REQUEST_MAGIC;
  __asm volatile ("dsb" ::: "memory");
}

#endif
