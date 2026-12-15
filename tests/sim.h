/* SPDX-License-Identifier: BSD-2-Clause
 *
 * Simulated LMS7002M for the tests: registers of each channel, comparators of the three PLLs,
 * measurement ADC, and RSSI of a receiver with a gain and phase imbalance.
 *
 * Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
 */

#ifndef LMS7002M_SIM_H
#define LMS7002M_SIM_H

#include <stdint.h>

struct sim {
    uint16_t regs[2][0x8000];   /* Below 0x0100: regs[0] only.                         */
    uint32_t ref_clk_hz;
    unsigned transfers;
    unsigned fail_after;        /* SPI errors from this transfer (0: none).            */
    int      stuck;             /* Value of all the reads, or -1.                      */
    int      pll_broken;        /* The PLLs never lock.                                */
    int      no_signal;         /* RSSI at 0.                                          */
    int      vco_offset;        /* Difference of the VCOs with the models of the driver. */
    int      phase[2], gain[2]; /* Correction (RX, TX) that cancels the imbalance.     */
    unsigned read_only_writes;
    unsigned bad_releases; /* Logic resets released before the ones of the FIFOs or with CGEN running. */
    unsigned dc_loads;          /* Rising edges of bit 15 of 0x05c3..0x05ca, one bit each. */
};

void sim_init(struct sim *sim, uint32_t ref_clk_hz);
int  sim_spi(const uint32_t *mosi, uint32_t *miso, uint32_t count, void *data);

#endif
