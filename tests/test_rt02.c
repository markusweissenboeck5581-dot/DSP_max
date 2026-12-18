/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include <assert.h>
#include <stdio.h>
#include "rt02.h"

static void check_tx(void) {
    rt02_tx_t tx = {.mask = {1u, 4u}};
    rt02_start(&tx);
    assert(!rt02_complete(&tx, 0u, 0u));
    assert(!rt02_complete(&tx, 1u, 1u));
    assert(tx.active == 0u && tx.pending == 1u);
    assert(!rt02_complete(&tx, 4u, 0u));
    assert(rt02_complete(&tx, 1u, 0u));
    assert(tx.active == 1u && tx.pending == 4u);
    assert(!rt02_complete(&tx, 1u, 0u));
    assert(rt02_complete(&tx, 4u, 0u));
    assert(tx.active == 0u);

    tx.mask[0] = 3u;
    tx.mask[1] = 12u;
    rt02_start(&tx);
    assert(!rt02_complete(&tx, 3u, 1u));
    assert(!rt02_complete(&tx, 2u, 0u));
    assert(tx.active == 0u && tx.pending == 1u);
    assert(rt02_complete(&tx, 1u, 0u));
    assert(!rt02_complete(&tx, 4u, 0u));
    assert(rt02_complete(&tx, 8u, 0u));
    assert(rt02_complete(&tx, 3u, 0u));
    assert(!rt02_complete(&tx, 8u, 0u));
    rt02_start(&tx);
    assert(tx.active == 0u && tx.pending == 3u);
}

static uint32_t tick;
static uint32_t fake_timer(void) { return ++tick; }

static void check_timeout(void) {
    assert(rt02_budget_us(4, 48000) == 62u);
    assert(rt02_budget_us(4, 192000) == 15u);
    assert(rt02_budget_us(8, 44100) == 136u);
    assert(rt02_budget_us(4, 0) == 1u);
    rt02_job_t job = {0};
    assert(!rt02_pending(&job));
    rt02_publish(&job, true);
    uint32_t start = UINT32_MAX - 5u;
    tick = start;
    assert(!rt02_wait(&job, start, 15u, fake_timer));
    assert(tick == 9u);
    assert(!rt02_expired(start, 8u, 15u));
    assert(rt02_expired(start, 9u, 15u));
    assert(rt02_pending(&job));
    rt02_publish(&job, false);
    assert(rt02_wait(&job, tick, 15u, fake_timer));
    assert(tick == 9u);
    assert(!rt02_pending(&job));
}

int main(void) {
    check_tx();
    check_timeout();
    puts("PASS: RT-02 TX ownership, balanced IRQ order, restart and timeout wrap");
    return 0;
}
