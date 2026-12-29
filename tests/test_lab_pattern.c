/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include <assert.h>
#include "lab_pattern.h"

int main(void) {
    uint32_t data[64];
    lab_encode(data);
    int32_t l[5], r[5];
    for (unsigned i=0;i<10;i++) {
        uint32_t sample=0;
        for (unsigned bit=0;bit<32;bit++) {
            unsigned k=i*64+bit*2;
            uint32_t pair=(data[k/10] >> ((k%10)*3))&63;
            assert(((pair>>3)^ (pair&7))==2 && (pair&2)==0);
            assert((pair>>2&1)==((i&1)^(bit==31)));
            sample=sample*2+(pair&1);
        }
        if (i%2) r[i/2]=(int32_t)sample;
        else l[i/2]=(int32_t)sample;
    }
    lab_check_t s={.next=5};
    lab_verify(&s,l,r,5);
    assert(s.frames==5 && s.errors==0);
    r[2]^=1;
    lab_verify(&s,l,r,5);
    assert(s.errors==1);
    lab_verify(&s,l+1,r+1,1);
    assert(s.errors==2);
}
