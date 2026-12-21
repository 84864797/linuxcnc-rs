// SPDX-License-Identifier: GPL-2.0-only
#include "simple_tp.h"
#include "cubic.h"
#include <assert.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>

static void bits(double d) {
    uint64_t raw;
    memcpy(&raw, &d, sizeof raw);
    printf(" %016llx", (unsigned long long)raw);
}

int main(void) {
    simple_tp_t p = {0};
    CUBIC_STRUCT c = {0};
    uint32_t seed = 84864797;
    assert(cubicInit(&c) == 0);
    assert(cubicSetSegmentTime(&c, 0) == -1);
    assert(cubicSetInterpolationRate(&c, -1) == -1);
    for (int i = 0; i < 50000; ++i) {
        seed = 1664525u*seed + 1013904223u;
        if (i % 173 == 0) {
            p.max_acc = 1. + seed % 400;
            p.max_vel = .25 + seed % 25;
            p.pos_cmd = ((int)(seed % 10001) - 5000) / 100.;
        }
        p.enable = i % 701 < 600;
        if (i % 997 == 0) p.pos_cmd = p.curr_pos + 1e-13;
        simple_tp_update(&p, i % 2 ? .001 : .0005);
        if (i % 2000 == 0) {
            assert(cubicDrain(&c) == 0);
            assert(cubicSetInterpolationRate(&c, 1 + seed % 17) == 0);
            assert(cubicSetSegmentTime(&c, .001 * (1 + seed % 8)) == 0);
        }
        if (cubicNeedNextPoint(&c) && i % 19)
            assert(cubicAddPoint(&c, p.curr_pos) == 0);
        if (i % 131 == 0) assert(cubicOffset(&c, .125) == 0);
        double x,v,a,j;
        double result = cubicInterpolate(&c, &x, &v, &a, &j);
        CUBIC_COEFF q = cubicGetCubicCoeff(&c);
        printf("%d %d %d %d", p.active, cubicNeedNextPoint(&c), cubicFilled(&c),
               cubicGetInterpolationRate(&c));
        bits(p.pos_cmd); bits(p.curr_pos); bits(p.curr_vel);
        bits(result); bits(x); bits(v); bits(a); bits(j);
        bits(q.a); bits(q.b); bits(q.c); bits(q.d);
        bits(cubicGetSegmentTime(&c)); bits(cubicGetInterpolationIncrement(&c));
        putchar('\n');
    }
    return 0;
}
