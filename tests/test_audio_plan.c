/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include <assert.h>
#include <stdio.h>
#include "audio_plan.h"

int main(void) {
    const unsigned rates[] = {44100,48000,88200,96000,176400,192000};
    const unsigned ms[] = {20,4,8,15,20};
    dspmax_runtime_config_t cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT;
    unsigned cases = 0;
    for (unsigned r=0;r<6;r++)
    for (unsigned p=0;p<=4;p++)
    for (unsigned os=1;os<=16;os*=2)
    for (unsigned b=28;b<=128;b+=4) {
        if (rates[r]*os>768000) continue;
        cfg.sample_rate_hz=rates[r];
        cfg.osr_factor=os;
        cfg.latency_profile=p;
        cfg.fifo_target_frames=2048;
        unsigned n=audio_frames(p,os);
        unsigned words=n*os*b/32;
        unsigned delay=os==1 ? 0 : os==2 ? 64 : 97;
        audio_plan_t plan=audio_plan(&cfg,words,delay);
        assert(plan.frames==n && n<=DSPMAX_MAX_INPUT_FRAMES);
        assert(n*os<=DSPMAX_MAX_OSR_SAMPLES && n*os%8==0);
        assert(plan.target>=32 && plan.target<=2048 && plan.target<=plan.ceiling);
        assert(plan.slots*words<=TX_POOL_WORDS && plan.slots>=2);
        unsigned total=plan.ceiling+n+delay+n*plan.slots+(8+os-1)/os;
        assert(total*1000u<=rates[r]*ms[p]);
        if (p==1) assert(plan.target==64);
        ++cases;
    }
    printf("PASS: %u latency plans\n",cases);
}
