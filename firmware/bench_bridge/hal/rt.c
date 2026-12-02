/* The four string functions the compiler may call, because the firmware links without a C library.
 * The attribute stops the compiler from turning these loops back into calls to themselves. */
#include <stddef.h>

#define NOPATTERN __attribute__((optimize("no-tree-loop-distribute-patterns")))

NOPATTERN void *memset(void *d, int v, size_t n) {
    unsigned char *p = d;
    while (n--) *p++ = (unsigned char)v;
    return d;
}

NOPATTERN void *memcpy(void *d, const void *s, size_t n) {
    unsigned char *p = d;
    const unsigned char *q = s;
    while (n--) *p++ = *q++;
    return d;
}

NOPATTERN void *memmove(void *d, const void *s, size_t n) {
    unsigned char *p = d;
    const unsigned char *q = s;
    if (p < q) {
        while (n--) *p++ = *q++;
    } else {
        p += n;
        q += n;
        while (n--) *--p = *--q;
    }
    return d;
}

NOPATTERN int memcmp(const void *a, const void *b, size_t n) {
    const unsigned char *p = a, *q = b;
    for (; n; n--, p++, q++)
        if (*p != *q) return *p < *q ? -1 : 1;
    return 0;
}
