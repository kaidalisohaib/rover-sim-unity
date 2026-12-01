/*
 * Particle (droplet) hydraulic erosion on a float32 height grid, used by make_rill_map.py.
 *
 *   rill_erosion <in.f32> <out.f32> <flux.f32> <n> <cell_m> <droplets> <seed> [capacity erode deposit inertia radius evaporate max_life]
 *
 * Grid is n x n, row-major, heights in metres. Each droplet starts at a random cell, rolls downhill with a little
 * inertia, picks up sediment while it accelerates and drops it where it slows, so runoff concentrates into rills
 * that merge downslope and end in small fans at the slope toe. flux receives the water volume that passed each
 * cell (used for wash streaks). Threads race on the shared grid, which only adds a little noise to the result.
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

typedef struct { float inertia, capacity, minCap, erode, deposit, evaporate, gravity, maxStep; int maxLife, radius; } Params;

static inline uint64_t rng_next(uint64_t *s) {
    *s ^= *s << 13; *s ^= *s >> 7; *s ^= *s << 17; return *s;
}
static inline float rng_f(uint64_t *s) { return (rng_next(s) >> 40) * (1.0f / 16777216.0f); }

static inline void grad_h(const float *h, int n, float x, float y, float *gx, float *gy, float *hh) {
    int ix = (int)x, iy = (int)y;
    float u = x - ix, v = y - iy;
    int i = iy * n + ix;
    float a = h[i], b = h[i + 1], c = h[i + n], d = h[i + n + 1];
    *gx = (b - a) * (1 - v) + (d - c) * v;
    *gy = (c - a) * (1 - u) + (d - b) * u;
    *hh = a * (1 - u) * (1 - v) + b * u * (1 - v) + c * (1 - u) * v + d * u * v;
}

int main(int argc, char **argv) {
    if (argc < 8) { fprintf(stderr, "usage: rill_erosion in out flux n cell_m droplets seed\n"); return 2; }
    int n = atoi(argv[4]);
    float cell = (float)atof(argv[5]);
    long drops = atol(argv[6]);
    uint64_t seed = (uint64_t)atoll(argv[7]);
    size_t N = (size_t)n * n;
    float *h = malloc(N * sizeof(float)), *flux = calloc(N, sizeof(float));
    FILE *f = fopen(argv[1], "rb");
    if (!f || fread(h, sizeof(float), N, f) != N) { fprintf(stderr, "read failed\n"); return 1; }
    fclose(f);

    /* Heights are in metres on a cell_m grid; work in cell units so slopes are dimensionless. */
    float inv = 1.0f / cell;
    for (size_t i = 0; i < N; i++) h[i] *= inv;

    Params P = { 0.08f, 2.0f, 0.002f, 0.06f, 0.25f, 0.015f, 6.0f, 0.0f, 120, 1 };
    if (argc > 8) P.capacity = (float)atof(argv[8]);
    if (argc > 9) P.erode = (float)atof(argv[9]);
    if (argc > 10) P.deposit = (float)atof(argv[10]);
    if (argc > 11) P.inertia = (float)atof(argv[11]);
    if (argc > 12) P.radius = atoi(argv[12]);
    if (argc > 13) P.evaporate = (float)atof(argv[13]);
    if (argc > 14) P.maxLife = atoi(argv[14]);

    /* Erosion brush: weights falling off linearly to the radius. */
    int R = P.radius, bw = 2 * R + 1;
    float *brush = malloc(sizeof(float) * bw * bw);
    float bsum = 0;
    for (int dy = -R; dy <= R; dy++)
        for (int dx = -R; dx <= R; dx++) {
            float w = fmaxf(0.0f, R + 0.5f - sqrtf((float)(dx * dx + dy * dy)));
            brush[(dy + R) * bw + dx + R] = w; bsum += w;
        }
    for (int i = 0; i < bw * bw; i++) brush[i] /= bsum;

    #pragma omp parallel
    {
        uint64_t s = seed * 0x9E3779B97F4A7C15ull + 1;
        #ifdef _OPENMP
        extern int omp_get_thread_num(void);
        s += (uint64_t)omp_get_thread_num() * 0xD1B54A32D192ED03ull;
        #endif
        for (int k = 0; k < 8; k++) rng_next(&s);
        #pragma omp for schedule(dynamic, 4096)
        for (long d = 0; d < drops; d++) {
            float x = 8 + rng_f(&s) * (n - 17), y = 8 + rng_f(&s) * (n - 17);
            float dx = 0, dy = 0, speed = 1, water = 1, sed = 0;
            for (int life = 0; life < P.maxLife; life++) {
                int ix = (int)x, iy = (int)y;
                float u = x - ix, v = y - iy;
                float gx, gy, h0;
                grad_h(h, n, x, y, &gx, &gy, &h0);
                dx = dx * P.inertia - gx * (1 - P.inertia);
                dy = dy * P.inertia - gy * (1 - P.inertia);
                float len = sqrtf(dx * dx + dy * dy);
                if (len < 1e-6f) break;
                dx /= len; dy /= len;
                float nx = x + dx, ny = y + dy;
                if (nx < 8 || ny < 8 || nx >= n - 9 || ny >= n - 9) break;
                float g2x, g2y, h1;
                grad_h(h, n, nx, ny, &g2x, &g2y, &h1);
                float dh = h1 - h0;
                flux[iy * n + ix] += water;
                float cap = fmaxf(-dh * speed * water * P.capacity, P.minCap);
                if (sed > cap || dh > 0) {
                    float amt = dh > 0 ? fminf(dh, sed) : (sed - cap) * P.deposit;
                    sed -= amt;
                    int i = iy * n + ix;
                    h[i] += amt * (1 - u) * (1 - v); h[i + 1] += amt * u * (1 - v);
                    h[i + n] += amt * (1 - u) * v;   h[i + n + 1] += amt * u * v;
                } else {
                    float amt = fminf((cap - sed) * P.erode, -dh);
                    for (int by = -R; by <= R; by++)
                        for (int bx = -R; bx <= R; bx++) {
                            int cx = ix + bx, cy = iy + by;
                            if (cx < 0 || cy < 0 || cx >= n || cy >= n) continue;
                            float w = brush[(by + R) * bw + bx + R];
                            if (w <= 0) continue;
                            float *p = &h[cy * n + cx];
                            /* Never dig a brush cell below where the droplet goes next: no runaway pits. */
                            float e = fminf(amt * w, fmaxf(0.0f, *p - h1));
                            *p -= e; sed += e;
                        }
                }
                speed = sqrtf(fmaxf(0.0f, speed * speed - dh * P.gravity));
                water *= 1 - P.evaporate;
                x = nx; y = ny;
            }
        }
    }

    for (size_t i = 0; i < N; i++) h[i] *= cell;
    f = fopen(argv[2], "wb"); fwrite(h, sizeof(float), N, f); fclose(f);
    f = fopen(argv[3], "wb"); fwrite(flux, sizeof(float), N, f); fclose(f);
    return 0;
}
