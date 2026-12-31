# SPDX-FileCopyrightText: 2026 Markus Weissenböck
# SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial
"""Inject TX faults into the firmware ISR, prefill, supervisor and startup checks."""
from pathlib import Path
import subprocess
import tempfile

dma = Path("src/audio_dma.c").read_text()
engine = Path("src/audio_engine.c").read_text()


def section(source, start, end):
    i = source.index(start)
    return source[i:source.index(end, i)]


code = r"""
#include <assert.h>
#include <stddef.h>
#include "rt02.h"
#include "tx_guard.h"
#include "audio_plan.h"
#include "dspmax_config.h"
typedef unsigned uint;
typedef struct fake_pio { uint32_t fdebug, level[2]; } *PIO;
#define __not_in_flash_func(x) x
#define __isr
#define PIO_FDEBUG_TXSTALL_LSB 24
enum { SM_EXT_MCLK = 2 };
#define DMA_CH0_CTRL_TRIG_READ_ERROR_BITS (1u<<30)
#define DMA_CH0_CTRL_TRIG_WRITE_ERROR_BITS (1u<<29)
#define DMA_CH0_CTRL_TRIG_BUSY_BITS (1u<<26)
#define DMA_CH0_CTRL_TRIG_CHAIN_TO_LSB 13
#define DMA_CH0_CTRL_TRIG_CHAIN_TO_BITS (15u<<13)
#define hw_write_masked(p,v,m) (*(p)=(*(p)&~(m))|((v)&(m)))
#define GPIO_OVERRIDE_NORMAL 0
#define GPIO_OVERRIDE_INVERT 1
static uint polarity[32];
static void gpio_set_outover(uint pin, uint value) { polarity[pin]=value; }
#define AUDIO_DMA_TX_MAX_WORDS 128
"""
code += section(Path("src/audio_dma.h").read_text(), "typedef void (*audio_dma_fill_cb_t", "void     audio_dma_init")
code += r"""
static struct { uint32_t ints0, inte0; struct { uint32_t al1_ctrl, transfer_count; } ch[8]; } regs;
static struct { uint32_t timerawl, timerawh; } clock_us;
static void advance_us(uint32_t delta) {
    clock_us.timerawl+=delta;
    if (clock_us.timerawl<delta) ++clock_us.timerawh;
}
static audio_dma_t g_audio_dma;
static bool g_flash_busy, g_muted, g_reset_input;
static rt02_job_t g_right_job;
static unsigned muted, stopped, filled, started, retries, locks, stalls, depth;
static tx_fault_t logged;
#define timer_hw (&clock_us)
#define dma_hw (&regs)
#define hw_clear_bits(p,m) (*(p) &= ~(m))
#define hw_set_bits(p,m) (*(p) |= (m))
#define __dmb() ((void)0)
#define perf_diag_record_pio_txstall() (++stalls)
#define perf_diag_record_dma_err(r,w) assert((r) || (w))
#define perf_diag_record_bal_skew(s) ((void)(s))
#define perf_diag_record_dma_conflict(a,b) assert((a)||(b))
static uint32_t *reads[8];
static void dma_channel_set_read_addr(uint c,uint32_t *p,bool t) {
    assert(!t && p && c<8);
    reads[c]=p;
}
#define pio_set_sm_mask_enabled(p,m,on) do { assert(!(on) && (p) && muted); stopped=(m); } while(0)
static unsigned save_and_disable_interrupts(void) { return depth++; }
static void restore_interrupts(unsigned n) { assert(--depth == n); }
static unsigned pio_sm_get_tx_fifo_level(PIO p, unsigned sm) {
    advance_us(1);
    return p->level[sm];
}
static unsigned requests;
static void irq_set_pending(unsigned irq) { assert(irq==9); ++requests; }
static void queued_fill(uint32_t *p, uint32_t n) {
    assert(p!=reads[0] && p!=reads[2] && n==40);
    p[0]=++filled;
}
static void relay_drop(void) { ++muted; }
static unsigned link_to(unsigned c) { return (regs.ch[c].al1_ctrl >> 13)&15; }
static unsigned delay_mask;
static void fill(uint32_t *p, uint32_t n) {
    for (unsigned c=0;c<4;c+=g_audio_dma.tx_inv_enabled ? 1 : 2) assert(link_to(c)==c);
    ++filled;
    for (unsigned i=0;i<n;++i) p[i]=i;
    regs.ints0 |= delay_mask;
}
"""
code += section(engine, "static void configure_dac_polarity", "static void load_and_init_dac_pio")
code += section(dma, "static rt02_tx_t", "static void configure_tx_channels")
code += section(dma, "bool audio_dma_wait_tx_ready", "static inline uint32_t __not_in_flash_func(rx_producer)")
code += r"""
#define audio_dma_stop_tx(d) assert(muted && (d)->guard.fault)
#define event_log_push(sev,ev,reason) do { logged=(reason); if ((ev)==1) ++locks; } while(0)
enum { EVT_TX_RESTART, EVT_TX_LOCKED };
static bool ext_mclk;
static dspmax_runtime_config_t g_cfg=DSPMAX_RUNTIME_CONFIG_DEFAULT;
static unsigned producer;
#define audio_dma_rx_producer(p) producer
static unsigned gp20_khz=24576;
static void tcxo_gpin_start(void) {}
static unsigned tcxo_gpin_finish(void) { return gp20_khz; }
static struct { bool ready; } g_ext_mclk;
static bool word_sync_selected(void) { return ext_mclk; }
static void apply_dac_and_dma_reconfig_stopped(bool change_clock) {
    assert(!change_clock && g_muted && g_reset_input && muted && !rt02_pending(&g_right_job));
    ++retries;
    g_audio_dma.guard=(tx_guard_t){.last_progress_us=clock_us.timerawl};
}
"""
code += section(engine, "unsigned audio_engine_tx_history", "void audio_engine_get_status")
code += section(engine, "static bool supervise_tx(", "/* Supervisor: CPU-Last")
code += r"""
static void check_shaper(unsigned order) {
    dspmax_runtime_config_t g_cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT;
    uint8_t g_user_dither_pref;
    g_cfg.shaper_order = order;
    g_cfg.dither_enabled = DSPMAX_DITHER_OFF;
"""
code += section(engine, "    if (g_cfg.shaper_order >", "    const uint8_t max_osr =")
code += r"""
    assert(g_cfg.shaper_order == (order<=5 ? order : 1));
    assert(g_user_dither_pref == DSPMAX_DITHER_OFF &&
           g_cfg.dither_enabled == ((order>=2 && order<=5) ? DSPMAX_DITHER_HP_TPDF : DSPMAX_DITHER_OFF));
}
static void setup(bool bal) {
    static struct fake_pio fake;
    fake=(struct fake_pio){0};
    g_audio_dma=(audio_dma_t){.tx_chan={0,2}, .tx_inv_chan={1,3}, .tx_inv_enabled=bal,
        .tx_block_words=40, .tx_pio=&fake, .sm_dac_inv=1};
    g_dma_ctx=&g_audio_dma;
    g_fill_cb=fill;
    g_mute_tx=relay_drop;
    g_tx.mask[0]=bal ? 3 : 1;
    g_tx.mask[1]=g_tx.mask[0]<<2;
    rt02_start(&g_tx);
    regs.inte0=255;
    for (unsigned i=0; i<8; ++i) regs.ch[i].al1_ctrl=regs.ch[i].transfer_count=0;
    tx_link(0,2); tx_link(2,2);
    if (bal) { tx_link(1,3); tx_link(3,3); }
    configure_dac_polarity(bal);
    delay_mask=0;
    muted=stopped=filled=started=stalls=0;
    clock_us.timerawl=UINT32_MAX-200;
    clock_us.timerawh=0;
}
static void irq(unsigned m) {
    for (unsigned c=0;c<4;c++)
        if ((m & (1u<<c)) && link_to(c)!=c && !(regs.ch[c].al1_ctrl & (7u<<28 | 1u<<26)))
            started |= 1u<<link_to(c);
    regs.ints0=m;
    audio_dma_tx_irq_handler();
}
static void check_fault(tx_fault_t reason) {
    tx_observation_t history[TX_TRACE_DEPTH];
    assert(audio_engine_tx_history(history)>0 && history[0].reason==reason);
    assert(g_dma_ctx->guard.fault==reason && muted==1 && !depth);
    assert(stopped==(g_dma_ctx->tx_inv_enabled ? 3u : 1u));
    assert(regs.inte0==(g_dma_ctx->tx_inv_enabled ? 240u : 250u));
    unsigned n=filled;
    // A stale IRQ after shutdown is not another physical DMA completion.
    regs.ints0=g_tx.pending;
    audio_dma_tx_irq_handler();
    assert(filled==n && muted==1);
}
int main(void) {
    for (unsigned n=0;n<256;n++) check_shaper(n);
    unsigned score=0;
    assert(!tx_overload(&score,88,77));
    assert(!tx_overload(&score,52,77) && !tx_overload(&score,58,77) && !score);
    for (unsigned n=0;n<15;n++) assert(!tx_overload(&score,77,77));
    assert(tx_overload(&score,82,77));
    setup(true);
    audio_dma_overload(&g_audio_dma);
    check_fault(TX_DSP_OVERLOAD);
    setup(true);
    audio_dma_set_queue(5,NULL);
    queue.irq=9;
    queue.read=2;
    queue.low=3;
    queue.released=queue.produced=UINT32_MAX-10;
    g_fill_cb=queued_fill;
    for (unsigned n=0;n<1000;n++) {
        unsigned ch=2*g_tx.active;
        irq(g_tx.pending);
        assert(reads[ch]==pool+40*((n+2)%5) && reads[ch+1]==reads[ch]);
        assert(!muted && requests==n+1 && filled==n);
        produce_audio();
        assert(filled==n+1 && queue.produced==queue.released);
    }
    for (unsigned i=0;i<3;i++) irq(g_tx.pending);
    assert(!muted && audio_dma_queue_low()==1);
    irq(g_tx.pending);
    check_fault(TX_QUEUE_EMPTY);
    assert(audio_dma_queue_misses()==1 && !audio_dma_queue_low());
    audio_dma_set_queue(2,NULL);
    tx_guard_t window={0};
    assert(tx_guard_stall(&window,1,1,0)==TX_OK);
    assert(tx_guard_stall(&window,1,1,99000)==TX_OK);
    assert(tx_guard_stall(&window,1,1,100000)==TX_OK);
    assert(tx_guard_stall(&window,1,1,101000)==TX_STALL_BURST);
    assert(tx_guard_stall(&window,1,1,(1ULL<<32)+101001)==TX_OK);
    setup(true);
    tx_observation_t history[TX_TRACE_DEPTH];
    assert(!audio_engine_tx_history(history));
    g_audio_dma.trace.next=UINT32_MAX-3u;
    for (unsigned i=0;i<12;i++) {
        advance_us(TX_STALL_WINDOW_US);
        g_audio_dma.tx_pio->fdebug=3u<<24;
        irq(g_tx.pending);
    }
    assert(!muted && audio_engine_tx_history(history)==TX_TRACE_DEPTH && !depth);
    for (unsigned i=0;i<TX_TRACE_DEPTH;i++) {
        assert(history[i].at_us==(uint64_t)UINT32_MAX-200+(12u-i)*TX_STALL_WINDOW_US);
        assert(history[i].stalled_sms==3 && history[i].reason==TX_OK);
        assert(history[i].slot==(i&1u));
    }
    setup(false);
    g_audio_dma.ext_mclk_counter=true;
    g_audio_dma.tx_pio->fdebug=1u<<24;
    irq(g_tx.pending);
    assert(g_audio_dma.guard.fault==TX_STALL_BURST && muted && stopped==5u);
    setup(true);
    PIO p=g_audio_dma.tx_pio;
    p->level[0]=8; p->level[1]=7;
    assert(!audio_dma_wait_tx_ready(g_dma_ctx));
    check_fault(TX_PREFILL_TIMEOUT);
    setup(true);
    p->level[0]=p->level[1]=7;
    g_dma_ctx->tx_block_words=7;
    assert(audio_dma_wait_tx_ready(g_dma_ctx));
    irq(2); assert(started==8 && !filled);
    irq(1); assert(started==12 && filled==1);
    assert(reads[0]==g_audio_dma.tx_buf[0] && reads[1]==reads[0]);
    assert(polarity[18]==1 && polarity[19]==1 && reads[0][6]==6u);
    assert((reads[1][6] ^ (0u-polarity[18]))==~6u);
    for (unsigned i=0;i<1000;i++) {
        started=0;
        irq(g_tx.pending);
        assert(started==g_tx.pending && filled==i+2 && !muted);
    }
    assert(audio_engine_tx_history(history)==0);
    advance_us(TX_PROGRESS_US-1);
    assert(audio_dma_poll_tx(g_dma_ctx)==TX_OK);
    advance_us(1);
    assert(audio_dma_poll_tx(g_dma_ctx)==TX_NO_PROGRESS);
    check_fault(TX_NO_PROGRESS);
    assert(audio_engine_tx_history(history)==1 && history[0].progress_age_us==TX_PROGRESS_US);
    setup(true);
    regs.ch[1].al1_ctrl=DMA_CH0_CTRL_TRIG_READ_ERROR_BITS;
    irq(2); check_fault(TX_DMA_ERROR); assert(!started && !filled);
    setup(true); delay_mask=4;
    irq(3); check_fault(TX_SLOT_CONFLICT); assert(g_dma_ctx->late_refills==1);
    setup(false); assert(!polarity[18] && !polarity[19]);
    irq(4); check_fault(TX_SLOT_CONFLICT);
    setup(true); regs.ch[0].al1_ctrl=DMA_CH0_CTRL_TRIG_BUSY_BITS;
    irq(1); check_fault(TX_SLOT_CONFLICT);
    setup(true); regs.ch[2].transfer_count=3;
    irq(3); check_fault(TX_BAL_DESYNC);
    setup(true); p->fdebug=2u<<24; irq(3); check_fault(TX_BAL_DESYNC);
    setup(false); p->fdebug=2u<<24; irq(1); assert(!stalls && !muted);
    setup(true);
    p->fdebug=3u<<24; irq(3);
    advance_us(TX_STALL_WINDOW_US);
    irq(12); irq(3); assert(!muted && stalls==3);
    irq(12); check_fault(TX_STALL_BURST);
    g_flash_busy=true; assert(!supervise_tx() && !retries);
    g_flash_busy=false; rt02_publish(&g_right_job,true);
    assert(!supervise_tx() && !retries);
    rt02_publish(&g_right_job,false);
    assert(!supervise_tx() && retries==1 && !g_muted && logged==TX_STALL_BURST);
    assert(audio_engine_tx_history(history)==4 && history[0].reason==TX_STALL_BURST);
    advance_us(TX_HEALTHY_US);
    g_audio_dma.guard.last_progress_us=clock_us.timerawl;
    assert(supervise_tx());
    g_muted=true;
    for (unsigned i=0;i<5;i++) {
        g_audio_dma.guard.fault=TX_NO_PROGRESS;
        assert(!supervise_tx() && g_muted);
    }
    assert(retries==3 && locks==1);
    g_audio_dma.guard.fault=TX_OK;
    assert(supervise_tx());
    ext_mclk=true;
    advance_us(TX_PROGRESS_US+1);
    assert(!supervise_tx() && g_audio_dma.guard.fault==TX_OK && retries==3);
    g_ext_mclk.ready=true;
    assert(!supervise_tx() && retries==3);
    advance_us(3000);
    assert(!supervise_tx() && retries==4 && logged==TX_NO_PROGRESS);
    gp20_khz=0;
    for (unsigned i=0;i<6;i++) {
        advance_us(TX_PROGRESS_US+1);
        assert(!supervise_tx());
        advance_us(3000);
        assert(!supervise_tx() && retries==5+i);
    }
    g_cfg.clk_source=DSPMAX_CLK_SRC_BCLK;
    gp20_khz=24576;
    for (unsigned i=0;i<6;i++) {
        advance_us(TX_PROGRESS_US+1);
        assert(!supervise_tx());
        advance_us(3000);
        assert(!supervise_tx() && retries==11+i);
    }
    return 0;
}
"""
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp)/"tx_guard"
    subprocess.run(["gcc", "-std=c11", "-O2", "-g", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=undefined", "-fno-sanitize-recover=all", "-Itests/stubs", "-Isrc",
                    "-DDSPMAX_ENABLE_PERF_DIAG=0", "-x", "c", "-", "-o", exe],
                   input=code, text=True, check=True)
    subprocess.run([exe], check=True)
print("PASS: DAC prefill, TX fault injection, retry lockout, NS restore")
