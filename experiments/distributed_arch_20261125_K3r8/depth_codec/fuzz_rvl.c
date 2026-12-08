/* Sanitizer stress test for rvl.c (build with -fsanitize=address,undefined).
 * 1) round trip on random/structured images of random size -> must be bit exact;
 * 2) decoder on random garbage and on truncated/bit-flipped valid streams -> must return an error code
 *    or decode within bounds (ASan/UBSan abort on any out-of-bounds access or UB).
 * Exit 0 on success. Deterministic (fixed seed) so failures are reproducible. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

size_t rvl_max_compressed_size(size_t num_pixels);
long rvl_encode(const uint16_t *in, size_t num_pixels, uint8_t *out, size_t out_cap);
int rvl_decode(const uint8_t *in, size_t in_len, uint16_t *out, size_t num_pixels);

static uint64_t s = 0x9E3779B97F4A7C15ull;
static uint32_t rnd(void) { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (uint32_t)s; }

int main(int argc, char **argv) {
    int iters = argc > 1 ? atoi(argv[1]) : 3000;
    long roundtrips = 0, garbage_err = 0, garbage_ok = 0, mutated = 0;
    for (int it = 0; it < iters; it++) {
        size_t n = 1 + rnd() % 5000;
        uint16_t *img = malloc(n * sizeof *img), *dec = malloc(n * sizeof *dec);
        int mode = rnd() % 4;
        uint16_t v = rnd();
        for (size_t i = 0; i < n; i++) {
            if (mode == 0) img[i] = (uint16_t)rnd();
            else if (mode == 1) img[i] = (rnd() % 5 == 0) ? 0 : (uint16_t)(v += (rnd() % 7) - 3);
            else if (mode == 2) img[i] = (rnd() & 1) ? 0 : 65535;
            else img[i] = (rnd() % 50 == 0) ? (uint16_t)rnd() : 0;
        }
        size_t cap = rvl_max_compressed_size(n);
        uint8_t *buf = malloc(cap);
        long k = rvl_encode(img, n, buf, cap);
        if (k < 0) { fprintf(stderr, "encode overflow n=%zu\n", n); return 1; }
        if (rvl_decode(buf, (size_t)k, dec, n) != 0 || memcmp(img, dec, n * sizeof *img) != 0) {
            fprintf(stderr, "round trip mismatch it=%d n=%zu mode=%d\n", it, n, mode); return 1;
        }
        roundtrips++;
        /* too-small output buffer must be reported, not overflowed */
        if (k > 8) { uint8_t *small = malloc((size_t)k / 2); if (rvl_encode(img, n, small, (size_t)k / 2) >= 0) { fprintf(stderr, "no overflow report\n"); return 1; } free(small); }
        /* truncated + bit flipped valid stream (exact-size heap buffer so ASan catches overreads) */
        size_t tl = (size_t)(rnd() % (k + 1));
        uint8_t *tb = malloc(tl ? tl : 1);
        memcpy(tb, buf, tl);
        if (tl) tb[rnd() % tl] ^= (uint8_t)(1u << (rnd() % 8));
        (void)rvl_decode(tb, tl, dec, n);
        mutated++;
        free(tb);
        /* pure garbage */
        size_t gl = rnd() % 64;
        uint8_t *g = malloc(gl ? gl : 1);
        for (size_t i = 0; i < gl; i++) g[i] = (uint8_t)rnd();
        if (rvl_decode(g, gl, dec, n) == 0) garbage_ok++; else garbage_err++;
        free(g); free(buf); free(img); free(dec);
    }
    printf("roundtrips=%ld mutated=%ld garbage_rejected=%ld garbage_decoded_in_bounds=%ld\n",
           roundtrips, mutated, garbage_err, garbage_ok);
    return 0;
}
