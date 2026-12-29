# SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial
"""Exercise the actual TX stop/start sequence against a recording SDK stub."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / "src/audio_dma.c").read_text(encoding="utf-8")


def function(signature):
    start = source.index(signature)
    return source[start:source.index("\n}", start) + 2]


stub = r"""
#include <assert.h>
#include "rt02.h"
typedef struct { int tx_chan[2], tx_inv_chan[2]; } audio_dma_t;
static struct { struct { unsigned al1_ctrl; } ch[16]; } regs;
#define dma_hw (&regs)
#define DMA_CH0_CTRL_TRIG_EN_BITS 1u
#define hw_clear_bits(p,m) (*(p)&=~(m))
enum { DMA_IRQ_0 = 0 };
static rt02_tx_t g_tx;
static struct { unsigned irq; } queue={9};
static bool producer_cleared;
static bool enabled = true, reconfig, cleared, barrier;
static unsigned cleaned;
static void perf_diag_set_reconfig(bool b) { reconfig = b; }
static void irq_set_enabled(unsigned irq, bool b) {
    assert(irq == DMA_IRQ_0 && reconfig);
    if (b) assert(cleared && barrier);
    enabled = b;
}
static void dma_channel_cleanup(unsigned ch) {
    assert(!enabled && !cleared && ch < 16 && !(cleaned & (1u << ch)));
    for (unsigned i=0;i<16;i++)
        assert(regs.ch[i].al1_ctrl == (i==3 || i==5 || i==8 || i==12 ? 2u : 3u));
    cleaned |= 1u << ch;
}
static void irq_clear(unsigned irq) {
    if (irq==queue.irq) { assert(!enabled && !cleaned); producer_cleared=true; return; }
    assert(irq == DMA_IRQ_0 && !enabled && producer_cleared);
    assert(cleaned == ((1u << 3) | (1u << 5) | (1u << 8) | (1u << 12)));
    cleared = true;
}
static void __dmb(void) { barrier = true; }
static void dma_start_channel_mask(unsigned mask) {
    assert(enabled && barrier && g_tx.active == 0 && mask == g_tx.mask[0]);
}
"""

exercise = r"""
int main(void) {
    audio_dma_t dma = {{3, 5}, {8, 12}};
    for (unsigned n = 0; n < 1000; ++n) {
        cleaned = 0;
        producer_cleared=false;
        reconfig = cleared = barrier = false;
        for (unsigned i=0;i<16;i++) regs.ch[i].al1_ctrl=3;
        audio_dma_stop_tx(&dma);
        assert(cleared && !enabled);
        g_tx.mask[0] = (1u << 3) | ((n & 1) ? 1u << 8 : 0);
        g_tx.mask[1] = (1u << 5) | ((n & 1) ? 1u << 12 : 0);
        barrier=false;
        start_tx_channels();
        assert(enabled && g_tx.pending == g_tx.mask[0]);
        assert(!rt02_complete(&g_tx, 0, 0));
        assert(rt02_complete(&g_tx, g_tx.mask[0], 0));
        if (n & 1) assert(!rt02_complete(&g_tx, 1u << 12, 0));
    }
}
"""

with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / "restart"
    code = "\n".join((stub, function("void audio_dma_stop_tx("),
                      function("static void start_tx_channels("), exercise))
    subprocess.run(["gcc", "-std=c11", "-O2", "-g", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=undefined", "-fno-sanitize-recover=all",
                    "-I", str(root / "src"), "-x", "c", "-", "-o", str(exe)],
                   input=code, text=True, check=True)
    subprocess.run([exe], check=True)
print("PASS: 1000 TX restarts with simulated SDK calls and split balanced IRQs")
