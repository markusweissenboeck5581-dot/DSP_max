/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#pragma once
#include <stdint.h>

// 5 stereo frames x 64 bits x 2 clock edges = 64 words x 10 triplets.
// Each PIO OUT drives DATA, BCLK and LRCLK. LRCLK leads the MSB by one bit.
static inline uint32_t lab_left(unsigned i) {
    return 0x13579bdu + i*0x0ae43121u;
}
static inline void lab_encode(uint32_t words[64]) {
    for (unsigned w=0; w<64; w++) {
        uint32_t v=0;
        for (unsigned k=0; k<10; k++) {
            unsigned edge=w*10+k, bit=edge/2;
            uint32_t channel=lab_left(bit/64);
            if (bit&32) channel=~channel;
            unsigned data=(channel>>(31-(bit&31)))&1;
            unsigned lr=((bit+1)>>5)&1;
            v |= (data | ((edge&1)<<1) | (lr<<2)) << (k*3);
        }
        words[w]=v;
    }
}

typedef struct {
    volatile uint32_t frames, errors;
    unsigned next;
    volatile unsigned enabled;
} lab_check_t;

static inline void lab_verify(lab_check_t *s, const int32_t *l, const int32_t *r, unsigned n) {
    unsigned i=s->next;
    for (unsigned j=0; j<n; j++) {
        uint32_t x=(uint32_t)l[j];
        if (i==5 || x!=lab_left(i)) {
            if (i!=5) ++s->errors;
            for (i=0;i<5 && x!=lab_left(i);i++) {}
            if (i==5) { ++s->errors; continue; }
        }
        if ((uint32_t)r[j]!=~x) ++s->errors;
        if (++i==5) i=0;
    }
    s->next=i;
    s->frames+=n;
}
