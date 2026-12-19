/* Minimal byte copies for compiler-generated aggregate operations in the
   freestanding emulator images. No target runtime or board startup. */
#include <stddef.h>

extern "C" {
void *memcpy(void *dst,const void *src,size_t n)
{
    for(size_t j=0;j<n;j++) ((unsigned char *)dst)[j]=((const unsigned char *)src)[j];
    return dst;
}
void *memset(void *dst,int byte,size_t n)
{
    for(size_t j=0;j<n;j++) ((unsigned char *)dst)[j]=(unsigned char)byte;
    return dst;
}
#if defined(__arm__)
void __aeabi_memcpy(void *d,const void *s,size_t n) { (void)memcpy(d,s,n); }
void __aeabi_memcpy4(void *d,const void *s,size_t n) { (void)memcpy(d,s,n); }
void __aeabi_memclr4(void *d,size_t n) { (void)memset(d,0,n); }
#endif
}
