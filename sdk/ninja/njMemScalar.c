#include <ninja.h>
#include <sg_xpt.h>

#include "../ninja/copy_elements.h"

void njMemCopy4(void *dst, const void *src, Sint32 num)
{
#ifdef NONMATCHING
    shz_memmove(dst, src, (size_t)num * sizeof(Uint32));
#else
    COPY_ELEMENTS(Uint32, dst, src, num);
#endif
}

/* njMemCopy2 starts at the next four-byte boundary */
/* clang-format off */
#ifdef DREAMCAST
#ifdef NONMATCHING
#else
/* @asm open: no inspect rule reads the NOPs its .ALIGN pads with */
#pragma asm
        .ALIGN      4
#pragma endasm
#endif
#endif
/* clang-format on */

void njMemCopy2(void *dst, const void *src, Sint32 num)
{
#ifdef NONMATCHING
    shz_memmove(dst, src, (size_t)num * sizeof(Sint16));
#else
    COPY_ELEMENTS(Sint16, dst, src, num);
#endif
}

/* njMemCopy starts at the next four-byte boundary */
/* clang-format off */
#ifdef DREAMCAST
#ifdef NONMATCHING
#else
/* @asm open: no inspect rule reads the NOPs its .ALIGN pads with */
#pragma asm
        .ALIGN      4
#pragma endasm
#endif
#endif
/* clang-format on */

void njMemCopy(void *dst, const void *src, Sint32 num)
{
#ifdef NONMATCHING
    shz_memmove(dst, src, (size_t)num * sizeof(Sint8));
#else
    COPY_ELEMENTS(Sint8, dst, src, num);
#endif
}
