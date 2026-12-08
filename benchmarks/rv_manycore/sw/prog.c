/* SPMD test program for rv_manycore. Every core computes local_work(row, col) (sieve,
 * byte/half arrays, insertion sort, RV32M incl. corner cases), then two systolic all-to-all
 * shifts over the torus: C-1 sends east / receives from west, then R-1 sends south /
 * receives from north, folding each received word into a hash. The core halts with the
 * hash as its result. Built with -DHOST, the same code computes every core's expected
 * result (the shifts unrolled analytically) and prints them, one per line, row-major. */
#include <stdint.h>
#ifdef HOST
#include <stdio.h>
#include <stdlib.h>
static uint32_t m_div(int32_t a, int32_t b)  { return b == 0 ? 0xffffffffu : (a == INT32_MIN && b == -1) ? (uint32_t)a : (uint32_t)(a / b); }
static uint32_t m_rem(int32_t a, int32_t b)  { return b == 0 ? (uint32_t)a : (a == INT32_MIN && b == -1) ? 0 : (uint32_t)(a % b); }
static uint32_t m_divu(uint32_t a, uint32_t b) { return b == 0 ? 0xffffffffu : a / b; }
static uint32_t m_remu(uint32_t a, uint32_t b) { return b == 0 ? a : a % b; }
static uint32_t m_mulh(int32_t a, int32_t b)  { return (uint32_t)(((int64_t)a * b) >> 32); }
static uint32_t m_mulhsu(int32_t a, uint32_t b) { return (uint32_t)(((int64_t)a * (int64_t)(uint64_t)b) >> 32); }
static uint32_t m_mulhu(uint32_t a, uint32_t b) { return (uint32_t)(((uint64_t)a * b) >> 32); }
#else
#define RV(op) static inline uint32_t m_##op(uint32_t a, uint32_t b) { uint32_t r; __asm__ volatile(#op " %0,%1,%2" : "=r"(r) : "r"(a), "r"(b)); return r; }
RV(div) RV(rem) RV(divu) RV(remu) RV(mulh) RV(mulhsu) RV(mulhu)
#define IO ((volatile uint32_t *)0x80000000u)
static inline void send(int d, uint32_t v) { IO[4 + d] = v; }
static inline uint32_t recv(int d) { return IO[8 + d]; }
__asm__(".text\n.globl _start\n_start:\n"
        "  lui sp, 0x2\n"             /* sp = 0x2000 (top of 8 KB data memory) */
        "  call main\n"
        "  lui t0, 0x80000\n"
        "  sw a0, 4(t0)\n"            /* halt, result = a0 */
        "1: j 1b\n");
#endif
#define NOINLINE __attribute__((noinline))

static uint32_t mix(uint32_t h, uint32_t v) { h ^= v; h *= 0x01000193u; return h ^ (h >> 13); }

static NOINLINE uint32_t local_work(uint32_t r, uint32_t c) {
    uint8_t  sieve[300];
    int16_t  arr[24];
    uint32_t h = 0x811c9dc5u ^ (r << 8 | c), x = 0x9E3779B9u * (r * 131 + c + 1);
    /* sieve of Eratosthenes up to 300 + core-dependent offset (byte stores/loads) */
    int lim = 200 + (int)((r * 7 + c * 3) % 97);
    for (int i = 0; i < lim; i++) sieve[i] = 1;
    for (int i = 2; i * i < lim; i++) if (sieve[i]) for (int j = i * i; j < lim; j += i) sieve[j] = 0;
    for (int i = 2; i < lim; i++) if (sieve[i]) h = mix(h, (uint32_t)i);
    /* signed halfword array, insertion sort */
    for (int i = 0; i < 24; i++) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; arr[i] = (int16_t)x; }
    for (int i = 1; i < 24; i++) { int16_t v = arr[i]; int j = i - 1; while (j >= 0 && arr[j] > v) { arr[j + 1] = arr[j]; j--; } arr[j + 1] = v; }
    for (int i = 0; i < 24; i++) h = mix(h, (uint32_t)(int32_t)arr[i]);
    /* RV32M, including divide-by-zero and overflow cases */
    static const uint32_t sp[6] = {0, 1, 0xffffffffu, 0x80000000u, 7, 0xfffffff9u};
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++) {
            uint32_t a = sp[i] ^ (i == 4 ? x : 0), b = sp[j];
            h = mix(h, m_div(a, b)); h = mix(h, m_rem(a, b)); h = mix(h, m_divu(a, b)); h = mix(h, m_remu(a, b));
            h = mix(h, m_mulh(a, b)); h = mix(h, m_mulhsu(a, b)); h = mix(h, m_mulhu(a, b)); h = mix(h, a * b);
        }
    for (int i = 0; i < 16; i++) {
        x ^= x << 13; x ^= x >> 17; x ^= x << 5;
        uint32_t y = x * 2654435761u + i;
        h = mix(h, m_div(x, (y >> (i + 8)) | 1)); h = mix(h, m_remu(x, y >> i)); h = mix(h, m_mulh(x, y));
    }
    return h;
}

#ifdef HOST
int main(int argc, char **argv) {
    int R = atoi(argv[1]), C = atoi(argv[2]);
    uint32_t *v = malloc(4 * R * C), *s = malloc(4 * R * C);
    for (int r = 0; r < R; r++) for (int c = 0; c < C; c++) v[r * C + c] = local_work(r, c);
    for (int r = 0; r < R; r++) for (int c = 0; c < C; c++) {
        uint32_t h = v[r * C + c];
        for (int k = 1; k < C; k++) h = mix(h, v[r * C + (c - k + C) % C]);
        s[r * C + c] = h;
    }
    for (int r = 0; r < R; r++) for (int c = 0; c < C; c++) {
        uint32_t h = s[r * C + c];
        for (int k = 1; k < R; k++) h = mix(h, s[((r - k + R) % R) * C + c]);
        printf("%08x\n", h);
    }
    return 0;
}
#else
int main(void) {
    uint32_t id = IO[0], dims = IO[2];
    uint32_t r = id >> 8, c = id & 0xff, R = dims >> 8, C = dims & 0xff;
    uint32_t h = local_work(r, c), t = h;
    for (uint32_t k = 1; k < C; k++) { send(1, t); t = recv(3); h = mix(h, t); }
    t = h;
    for (uint32_t k = 1; k < R; k++) { send(2, t); t = recv(0); h = mix(h, t); }
    return (int)h;
}
#endif
