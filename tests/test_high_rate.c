/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include <assert.h>
#include <stdio.h>
#include <math.h>
#include "fir_filter.c"
#include "filter_profiles.h"

static double magnitude(const int32_t *h, double w) {
    double re=0, im=0;
    for (unsigned i=0;i<256;i++) {
        re+=h[i]*cos(w*i);
        im+=h[i]*sin(w*i);
    }
    return hypot(re,im)/16777216.0;
}

static void compare_blocks(dspmax_runtime_config_t cfg) {
    uint32_t seed=12345678;
    dspmax_channel_state_t a,b;
    dspmax_channel_init(&a,12);
    b=a;
    for (unsigned order=0;order<=5;order++)
    for (unsigned bits=14;bits<=24;bits+=2)
    for (unsigned n=4;n<=16;n*=2)
    for (unsigned mask=0;mask<16;mask++) {
        cfg.output_bits=bits;
        cfg.shaper_order=order;
        cfg.dither_enabled=(mask&1)!=0;
        cfg.dc_blocker=(mask&2)!=0;
        cfg.invert_phase=(mask&4)!=0;
        cfg.deemph_mode=mask&8 ? DSPMAX_DEEMPH_ON : DSPMAX_DEEMPH_OFF;
        int32_t x[16],y[64],z[64];
        for (unsigned j=0;j<n;j++) {
            seed=1664525u*seed+1013904223u;
            x[j]=(int32_t)seed;
            dspmax_process_sample(&a,x[j],&cfg,INT32_MAX,152893,y+j*4);
        }
        dspmax_process_hr4(&b,x,n,&cfg,INT32_MAX,152893,z);
        assert(!memcmp(y,z,n*4*sizeof(*z)));
        assert(!memcmp(&a,&b,sizeof(a)));
    }
}

int main(void) {
    dspmax_filter_design_init();
    for (unsigned fs=176400;fs<=192000;fs+=15600) {
        for (unsigned k=0;k<FILTER_PROFILE_COUNT;k++) {
            dspmax_runtime_config_t cfg=DSPMAX_RUNTIME_CONFIG_DEFAULT;
            cfg.sample_rate_hz=fs;
            cfg.osr_factor=4;
            cfg.filter_mode=filter_profiles[k].id;
            compare_blocks(cfg);
            cfg.output_bits=24;
            cfg.dither_enabled=false;
            cfg.shaper_order=0;
            dspmax_channel_state_t ch;
            dspmax_channel_init(&ch,1);
            ch.vol_gain_q31=INT32_MAX;
            int32_t h[256];
            unsigned peak=0;
            for (unsigned n=0;n<64;n++)
                dspmax_process_sample(&ch,n ? 0 : (1<<30),&cfg,INT32_MAX,0,h+n*4);
            for (unsigned n=1;n<256;n++) if (h[n]>h[peak]) peak=n;
            double ripple=0,image=0;
            for (int freq=-20000;freq<=20000;freq+=125) {
                double w=M_PI*freq/(2*fs);
                ripple=fmax(ripple,fabs(20*log10(magnitude(h,w))));
                image=fmax(image,magnitude(h,w+M_PI/2));
                image=fmax(image,magnitude(h,w+M_PI));
            }
            printf("HR %u %u peak %u ripple %.7f dB images %.2f dB\n",fs,k,peak,ripple,20*log10(image));
            fflush(stdout);
            assert(ripple<0.001 && image<1.0e-5);
            assert(fabs(peak-4*dspmax_rate_delay(cfg.filter_mode,4,fs))<=2);
        }
    }
}
