/*
 * Zero the CCM observer buffers before main().
 * The AC5 startup zeroes ZI sections automatically; the GCC startup only zeroes
 * _sbss.._ebss in main SRAM, so .ccm_observer (NOLOAD) needs an explicit clear.
 */
#include <stdint.h>

extern uint32_t __ccm_start[];
extern uint32_t __ccm_end[];

__attribute__((constructor)) static void ccm_clear(void)
{
    uint32_t *p = __ccm_start;
    while (p < __ccm_end)
    {
        *p++ = 0u;
    }
}
