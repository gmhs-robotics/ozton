#include <stdarg.h>
#include <stdio.h>

/* The MSVC headers supply vsnprintf as an inline wrapper around the UCRT. */
int ozton_sim_vsnprintf(char *output, size_t size, const char *format, va_list args) {
    return vsnprintf(output, size, format, args);
}
