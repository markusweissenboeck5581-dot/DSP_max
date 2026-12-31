/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */
#include <assert.h>
#include "dac_format.h"

int main(void) {
    const unsigned rates[] = {44100,48000,88200,96000,176400,192000};
    const unsigned widths[] = {24,16,18,18,20,24,32,18,20,18,18,16,16,16,14,16,32,20,18,16,18,16,16,20};
    assert(sizeof(widths)/sizeof(*widths)==DP_COUNT);
    assert(!dac_profile_matches(63, DSPMAX_DAC_BURRBROWN_24));
    assert(!dac_profile_matches(DP_PCM1702, DSPMAX_DAC_BURRBROWN_24));
    for (unsigned id=1; id<DP_COUNT; ++id) {
        const dac_profile_t *p=&dac_profiles[id];
        const dac_format_t *f=dac_format_for(p->normal);
        assert(p->name && f->width==widths[id] && f->normal==p->normal);
        assert(dac_profile_matches(id,f->normal));
        assert(dac_profile_matches(id,f->balanced) == (id != DP_PCM1704));
        assert(dac_profile_mode(id,f->balanced) == (id == DP_PCM1704 ? f->normal : f->balanced));
        for (unsigned i=0;i<6;++i) {
            unsigned n=dac_limit_osr(id,rates[i],16);
            assert(n*rates[i]<=p->max_rate && (n==16 || 2*n*rates[i]>p->max_rate));
            if (f->family!=DAC_BB) continue;
            for (unsigned b=0;b<=BCK_CONTINUOUS;++b) {
                unsigned cycles=dac_bb_cycles(f->width,id,b);
                assert(cycles>=2*f->width && cycles-2*f->width<=33);
                assert((cycles==2*f->width)==(dac_bck_selectable(id)&&b==BCK_CONTINUOUS));
                if (!dac_bck_selectable(id)) continue;
                unsigned min_ns=id==DP_PCM1702 ? 50 : 40;
                unsigned half_ns=id==DP_PCM1702 ? 20 : 14;
                const unsigned clocks[]={512000000,307200000};
                for (unsigned k=0;k<2;++k) {
                    // Minimum real pulse under fractional division and +1000 ppm trim.
                    double div=clocks[k]/(double)(cycles*n*rates[i])*0.999-1.0/256;
                    assert((unsigned)div*1e9/clocks[k]>half_ns);
                    assert((unsigned)(2*div)*1e9/clocks[k]>=min_ns);
                }
            }
        }
    }
    assert(dac_bb_cycles(20,DP_PCM1702,BCK_AUTO)==48);
    assert(dac_bb_cycles(24,DP_PCM1704,BCK_AUTO)==54);
    assert(dac_bb_cycles(20,DP_SAA7350,BCK_AUTO)==60);
    return 0;
}
