/* SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
 */

#include <stdlib.h>
#include <string.h>

#include "limesuiteng/embedded/lms7002m/lms7002m.h"
#include "privates.h"
#include "sim.h"

/* No wait with a simulated chip (replaces the one of the C library). */
int usleep(unsigned us); /* Not from unistd.h. */
int usleep(unsigned us) { (void)us; return 0; }

void sim_init(struct sim *sim, uint32_t ref_clk_hz)
{
    memset(sim, 0, sizeof(*sim));
    sim->ref_clk_hz = ref_clk_hz;
    sim->stuck      = -1;
    sim->regs[0][0x0020] = 0xfffd;
    sim->regs[0][0x002f] = 0x3841;
    sim->regs[0][0x0021] = 0x0e9f;
    sim->phase[0] = -37; sim->gain[0] = 1990;
    sim->phase[1] =  21; sim->gain[1] = 1875;
}

static unsigned field(uint16_t v, int msb, int lsb)
{
    return (v >> lsb) & ((1u << (msb - lsb + 1)) - 1);
}

/* Reference x (integer + offset + fraction/2^20). */
static uint64_t vco_hz(const struct sim *sim, uint16_t frac, uint16_t integer, unsigned offset)
{
    uint64_t n = ((uint64_t)field(integer, 13, 0) << 16) | frac;
    return ((n + ((uint64_t)offset << 20))*sim->ref_clk_hz) >> 20;
}

/* Comparators: 0 below the locking range, 2 in it, 3 above. */
static unsigned compare(const struct sim *sim, int csw, int target)
{
    target += sim->vco_offset;
    if (sim->pll_broken)
        return 0;
    return abs(csw - target) <= 3 ? 2 : csw < target ? 0 : 3;
}

static uint16_t sx_compare(struct sim *sim, int ch)
{
    const uint16_t *r = sim->regs[ch];
    struct lms7002m_context *ctx;
    lms7002m_hooks hooks;
    struct lms7002m_vco_csw_model model;
    unsigned sel = field(r[0x0121], 2, 1);
    uint64_t f   = vco_hz(sim, r[0x011d], r[0x011e], 4) << field(r[0x011c], 10, 10);
    int target;

    if (sel > 2 || field(r[0x011c], 2, 1) || !field(r[0x011c], 0, 0))
        return 0;
    memset(&hooks, 0, sizeof(hooks));
    hooks.spi16_transact = sim_spi;
    ctx = lms7002m_create(&hooks);
    lms7002m_get_vco_csw_model(ctx, ch == 1, sel, &model);
    lms7002m_destroy(ctx);
    target = lms7002m_predict_vco_csw(&model, f, field(r[0x0120], 7, 0));
    return compare(sim, field(r[0x0121], 10, 3), target);
}

static uint16_t cgen_compare(struct sim *sim)
{
    const uint16_t *r = sim->regs[0];
    struct lms7002m_context *ctx;
    lms7002m_hooks hooks;
    struct lms7002m_vco_csw_model model;
    uint64_t f = vco_hz(sim, r[0x0087], r[0x0088], 1);

    if (field(r[0x0086], 2, 1))
        return 0;
    memset(&hooks, 0, sizeof(hooks));
    hooks.spi16_transact = sim_spi;
    ctx = lms7002m_create(&hooks);
    lms7002m_get_cgen_vco_csw_model(ctx, &model);
    lms7002m_destroy(ctx);
    return compare(sim, field(r[0x008b], 8, 1), lms7002m_predict_cgen_vco_csw(&model, f, field(r[0x008b], 13, 9)));
}

static int sext12(unsigned v)
{
    return v & 0x800 ? (int)v - 0x1000 : (int)v;
}

static uint32_t rssi(const struct sim *sim, int ch)
{
    const uint16_t *r = sim->regs[ch];
    uint32_t level;
    int tx;

    if (sim->no_signal)
        return 0;
    level = 3000 + 1500*field(r[0x0113], 5, 2) + 200*field(r[0x0119], 4, 0);
    if (level > 24000)
        level = 24000;
    /* Imbalance on the gain of Q for RX, of I for TX. */
    for (tx = 0; tx < 2; tx++) {
        uint16_t base = tx ? 0x0200 : 0x0400;
        int gi = field(r[base + 2], 10, 0), gq = field(r[base + 1], 10, 0);
        int diff = tx ? gi - gq : gq - gi;
        level += 8*abs(sext12(field(r[base + 3], 11, 0)) - sim->phase[tx]);
        level += 8*abs(diff - (sim->gain[tx] - 2047));
    }
    return level;
}

static uint16_t sim_read(struct sim *sim, uint16_t addr)
{
    int ch = addr < 0x0100 ? 0 : (sim->regs[0][0x0020] & 3) == 2;

    switch (addr) {
    case 0x008c: return (uint16_t)((sim->regs[0][addr] & ~0x3000) | (cgen_compare(sim) << 12));
    case 0x0123: return (uint16_t)((sim->regs[ch][addr] & ~0x3000) | (sx_compare(sim, ch) << 12));
    case 0x040e: return rssi(sim, ch) & 3;
    case 0x040f: return (uint16_t)(rssi(sim, ch) >> 2);
    case 0x0601: return 1 << 5;                   /* Measurement ADC calibrated at once.  */
    case 0x0606: return (uint16_t)(100 << 8) | 98; /* 45 - 2 x 1.752 degrees.              */
    case 0x05c1:
    case 0x05c2: return sim->regs[0][addr] & 0x00ff; /* DC calibrations done.              */
    default:     return sim->regs[ch][addr];
    }
}

static void sim_write(struct sim *sim, uint16_t addr, uint16_t value)
{
    int mac = sim->regs[0][0x0020] & 3;

    if (addr == 0x0020 && (value & ~sim->regs[0][0x0020] & 0xaa00) &&
        ((sim->regs[0][0x0020] & 0x00c0) != 0x00c0 || !(sim->regs[0][0x0086] & (1 << 4))))
        sim->bad_releases++;
    if (addr == 0x002f) {
        sim->read_only_writes++;
        return;
    }
    if (addr >= 0x05c3 && addr <= 0x05ca && (value & 0x8000) && !(sim->regs[0][addr] & 0x8000))
        sim->dc_loads |= 1u << (addr - 0x05c3);
    if (addr < 0x0100) {
        sim->regs[0][addr] = value;
        return;
    }
    if (mac & 1)
        sim->regs[0][addr] = value;
    if (mac & 2)
        sim->regs[1][addr] = value;
}

int sim_spi(const uint32_t *mosi, uint32_t *miso, uint32_t count, void *data)
{
    struct sim *sim = data;
    uint32_t i;

    for (i = 0; i < count; i++) {
        uint16_t addr = (mosi[i] >> 16) & 0x7fff;
        if (sim->fail_after && ++sim->transfers >= sim->fail_after)
            return -1;
        if (mosi[i] >> 31)
            sim_write(sim, addr, mosi[i] & 0xffff);
        else if (miso)
            miso[i] = sim->stuck >= 0 ? (uint32_t)sim->stuck : sim_read(sim, addr);
    }
    return 0;
}
