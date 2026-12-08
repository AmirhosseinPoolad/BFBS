/* Test program for rv32i_core. Each result goes to MMIO 0x80000000 via emit(); on the
 * host (gcc) the same code prints the values, which gives the expected sequence.
 * Exercises: byte/half/word loads+stores (signed/unsigned), shifts, compares,
 * branches, calls/returns (jal/jalr), lui/auipc, deep recursion through the stack. */
#include <stdint.h>
#ifdef HOST
#include <stdio.h>
static void emit(uint32_t v) { printf("%08x\n", v); }
#else
static inline void emit(uint32_t v) { *(volatile uint32_t *)0x80000000u = v; }
__asm__(".text\n.globl _start\n_start:\n"
        "  lui sp, 0x10\n"            /* sp = 0x10000 (top of 64 KB) */
        "  call main\n"
        "  lui t0, 0x80000\n"
        "  sw a0, 4(t0)\n"            /* halt with exit code */
        "1: j 1b\n");
#endif
#define NOINLINE __attribute__((noinline))

static NOINLINE uint32_t umul(uint32_t a, uint32_t b) {      /* shift-add multiply */
    uint32_t r = 0;
    while (b) { if (b & 1) r += a; a <<= 1; b >>= 1; }
    return r;
}
static NOINLINE uint32_t udivmod(uint32_t n, uint32_t d, uint32_t *rem) {
    uint32_t q = 0, r = 0;
    for (int i = 31; i >= 0; i--) {
        r = (r << 1) | ((n >> i) & 1);
        if (r >= d) { r -= d; q |= 1u << i; }
    }
    *rem = r; return q;
}
static NOINLINE uint32_t crc32(const uint8_t *p, int n) {
    uint32_t c = 0xFFFFFFFFu;
    for (int i = 0; i < n; i++) {
        c ^= p[i];
        for (int k = 0; k < 8; k++) c = (c & 1) ? (c >> 1) ^ 0xEDB88320u : c >> 1;
    }
    return ~c;
}
static NOINLINE void isort16(int16_t *a, int n) {           /* signed halfwords */
    for (int i = 1; i < n; i++) {
        int16_t v = a[i]; int j = i - 1;
        while (j >= 0 && a[j] > v) { a[j + 1] = a[j]; j--; }
        a[j + 1] = v;
    }
}
static NOINLINE int ackermann_lite(int m, int n) {          /* recursion depth */
    if (m == 0) return n + 1;
    if (n == 0) return ackermann_lite(m - 1, 1);
    return ackermann_lite(m - 1, ackermann_lite(m, n - 1));
}
static NOINLINE uint32_t xorshift(uint32_t *s) {
    uint32_t x = *s; x ^= x << 13; x ^= x >> 17; x ^= x << 5; return *s = x;
}

int main(void) {
    uint32_t seed = 0x12345678u;
    /* 1. arithmetic */
    uint32_t r;
    emit(umul(123456789u, 987u));
    emit(udivmod(0xDEADBEEFu, 1234u, &r)); emit(r);
    int32_t neg = -1234567;
    emit((uint32_t)(neg >> 5)); emit((uint32_t)neg >> 5); emit((uint32_t)(neg << 7));
    emit((uint32_t)(neg < 3)); emit((uint32_t)((uint32_t)neg < 3u));
    /* 2. bytes: crc over a pseudo-random buffer, signed/unsigned byte loads */
    uint8_t buf[200];
    for (int i = 0; i < 200; i++) buf[i] = (uint8_t)xorshift(&seed);
    emit(crc32(buf, 200));
    int32_t sacc = 0; for (int i = 0; i < 200; i++) sacc += (int8_t)buf[i];
    emit((uint32_t)sacc);
    /* 3. halfwords: sort */
    int16_t h[64];
    for (int i = 0; i < 64; i++) h[i] = (int16_t)xorshift(&seed);
    isort16(h, 64);
    uint32_t hs = 0;
    for (int i = 0; i < 64; i++) hs = (hs << 3 | hs >> 29) ^ (uint16_t)h[i];
    emit(hs); emit((uint32_t)(int32_t)h[0]); emit((uint32_t)(int32_t)h[63]);
    /* 4. sieve of Eratosthenes on words */
    uint32_t sieve[32];                                       /* 1024 bits */
    for (int i = 0; i < 32; i++) sieve[i] = 0;
    int primes = 0; uint32_t last = 0;
    for (uint32_t i = 2; i < 1024; i++) {
        if (!(sieve[i >> 5] >> (i & 31) & 1)) {
            primes++; last = i;
            for (uint32_t j = i + i; j < 1024; j += i) sieve[j >> 5] |= 1u << (j & 31);
        }
    }
    emit((uint32_t)primes); emit(last);
    /* 5. recursion */
    emit((uint32_t)ackermann_lite(2, 3));
    emit((uint32_t)ackermann_lite(3, 3));
    return 0x600D;
}
