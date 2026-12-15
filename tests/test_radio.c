/* SPDX-License-Identifier: BSD-2-Clause
 *
 * Tests of the LMS7002M radio on a simulated chip.
 *
 * Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "lms7002m/lms7002m_radio.h"
#include "sim.h"

#define CHECK(cond) do { \
    if (!(cond)) { \
        printf("%s:%d: %s\n", __FILE__, __LINE__, #cond); \
        failures++; \
    } \
} while (0)
#define CHECK_EQ(a, b) do { \
    long long _a = (long long)(a), _b = (long long)(b); \
    if (_a != _b) { \
        printf("%s:%d: %s = %lld (0x%llx), expected %lld (0x%llx)\n", __FILE__, __LINE__, #a, _a, _a, _b, _b); \
        failures++; \
    } \
} while (0)
#define FIELD(v, msb, lsb) (((v) >> (lsb)) & ((1u << ((msb) - (lsb) + 1)) - 1))

static int failures;
static struct sim sim;

/* Settings of the XTRX Rev5 (subset). */
static const struct lms7002m_reg board_regs[] = {
    {0x0022, 0x0fff}, {0x0085, 0x0019}, {0x0092, 0x0d15}, {0x0093, 0x01b1}, {0x00a6, 0x000f},
};

static void log_errors(int level, const char *message, void *data)
{
    (void)data;
    if (getenv("VERBOSE"))
        printf("[%d] %s\n", level, message);
}

static struct lms7002m_radio *open_radio(unsigned rx_port, int init)
{
    struct lms7002m_radio_config config;
    struct lms7002m_radio *radio = NULL;

    sim_init(&sim, 26000000);
    memset(&config, 0, sizeof(config));
    config.spi        = sim_spi;
    config.spi_data   = &sim;
    config.log        = log_errors;
    config.ref_clk_hz = 26000000;
    config.rx_port    = rx_port;
    config.regs       = board_regs;
    config.nregs      = sizeof(board_regs)/sizeof(board_regs[0]);
    CHECK_EQ(lms7002m_radio_create(&radio, &config), LMS7002M_OK);
    if (init)
        CHECK_EQ(lms7002m_radio_init(radio), LMS7002M_OK);
    return radio;
}

static void test_create(void)
{
    static const struct lms7002m_reg reserved = {0x002a, 0};
    struct lms7002m_radio_config config;
    struct lms7002m_radio *radio;

    memset(&config, 0, sizeof(config));
    config.ref_clk_hz = 26000000;
    config.rx_port    = 1;
    CHECK_EQ(lms7002m_radio_create(&radio, &config), LMS7002M_ERR_INVAL); /* No SPI. */
    config.spi     = sim_spi;
    config.rx_port = 3;
    CHECK_EQ(lms7002m_radio_create(&radio, &config), LMS7002M_ERR_INVAL);
    config.rx_port = 1;
    config.regs    = &reserved;
    config.nregs   = 1;
    CHECK_EQ(lms7002m_radio_create(&radio, &config), LMS7002M_ERR_INVAL);
    CHECK_EQ(lms7002m_radio_init(NULL), LMS7002M_ERR_INVAL);
    lms7002m_radio_destroy(NULL);
}

static void test_probe(void)
{
    struct lms7002m_radio *radio = open_radio(1, 0);
    struct lms7002m_chip_id id;
    uint16_t before = sim.regs[0][0x0024] = 0xe4e4;

    CHECK_EQ(lms7002m_radio_probe(radio, &id), LMS7002M_OK);
    CHECK_EQ(id.version, 7);
    CHECK_EQ(id.revision, 1);
    CHECK_EQ(id.mask, 1);
    CHECK_EQ(sim.regs[0][0x0024], before);

    /* No chip: bus pulled up or down, or chip kept in reset. */
    sim.stuck = 0xffff;
    CHECK_EQ(lms7002m_radio_probe(radio, &id), LMS7002M_ERR_NO_CHIP);
    sim.stuck = 0x0000;
    CHECK_EQ(lms7002m_radio_init(radio), LMS7002M_ERR_NO_CHIP);
    sim.stuck = 0x3841;
    CHECK_EQ(lms7002m_radio_probe(radio, &id), LMS7002M_ERR_NO_CHIP);
    sim.stuck = -1;

    /* SPI errors reported, even in the middle of a sequence where the driver ignores them. */
    sim.fail_after = 1;
    CHECK_EQ(lms7002m_radio_probe(radio, &id), LMS7002M_ERR_IO);
    sim.transfers  = 0;
    sim.fail_after = 300;
    CHECK_EQ(lms7002m_radio_init(radio), LMS7002M_ERR_IO);
    lms7002m_radio_destroy(radio);
}

static void test_init(void)
{
    struct lms7002m_radio *radio = open_radio(1, 1);
    unsigned ch;
    int gain;

    /* Resets released, both channels on, channel A selected. */
    CHECK_EQ(sim.regs[0][0x0020], 0xfffd);
    for (ch = 0; ch < 2; ch++) {
        CHECK_EQ(sim.regs[ch][0x0200] & 1, 1);       /* EN_TXTSP.    */
        CHECK_EQ(sim.regs[ch][0x0400] & 1, 1);       /* EN_RXTSP.    */
        CHECK_EQ(FIELD(sim.regs[ch][0x040c], 7, 7), 1); /* CMIX_BYP. */
        CHECK_EQ(lms7002m_radio_get_gain(radio, true, ch, &gain), LMS7002M_OK);
        CHECK_EQ(gain, LMS7002M_TX_GAIN_MIN);
        CHECK_EQ(lms7002m_radio_get_gain(radio, false, ch, &gain), LMS7002M_OK);
        CHECK_EQ(gain, LMS7002M_RX_GAIN_MIN);
    }
    /* Registers of the board after the defaults. */
    CHECK_EQ(sim.regs[0][0x0085], 0x0019);
    CHECK_EQ(sim.regs[0][0x0092], 0x0d15);
    CHECK_EQ(sim.read_only_writes, 1); /* The default table has the identification register. */
    lms7002m_radio_destroy(radio);
}

static void test_ports(void)
{
    unsigned port;

    for (port = 1; port <= 2; port++) {
        struct lms7002m_radio *radio = open_radio(port, 1);
        uint32_t rates[] = {61440000, 30720000, 1920000};
        unsigned i;

        for (i = 0; i < 3; i++) {
            uint16_t mux, src;
            CHECK_EQ(lms7002m_radio_set_sample_rate(radio, rates[i]), LMS7002M_OK);
            mux = sim.regs[0][0x002a];
            src = sim.regs[0][0x002b];
            CHECK_EQ(sim.regs[0][0x0023], port == 1 ? 0x5542 : 0x5550);
            CHECK_EQ(FIELD(mux, 11, 10), 0);                 /* RX FIFO from the RXTSP.          */
            CHECK_EQ(FIELD(mux, 9, 8), port == 1 ? 1 : 0);   /* TX FIFO from the other port.     */
            CHECK_EQ(FIELD(mux, 7, 6), 2);                   /* TXRDCLK: TXTSP.                  */
            CHECK_EQ(FIELD(mux, 5, 4), port == 1 ? 1 : 0);   /* TXWRCLK: FCLK of the TX port.    */
            CHECK_EQ(FIELD(mux, 3, 2), port == 1 ? 0 : 1);   /* RXRDCLK: MCLK of the RX port.    */
            CHECK_EQ(FIELD(mux, 1, 0), 2);                   /* RXWRCLK: RXTSP.                  */
            CHECK_EQ(FIELD(src, port == 1 ? 2 : 4, port == 1 ? 2 : 4), 1); /* RXTSP clock.       */
            CHECK_EQ(FIELD(src, port == 1 ? 4 : 2, port == 1 ? 4 : 2), 0); /* TXTSP clock.       */
            /* Divided clocks, except at the lowest oversampling. */
            CHECK_EQ(FIELD(src, 1, 0), i ? 3 : 0);
            CHECK_EQ(FIELD(src, 3, 3), i ? 0 : 1);
            CHECK_EQ(FIELD(src, 5, 5), i ? 0 : 1);
        }
        lms7002m_radio_destroy(radio);
    }
}

/* LimeLight setup of the register files of an XTRX that worked with another software. */
static void test_reference_files(void)
{
    struct lms7002m_radio *radio = open_radio(1, 1);
    uint16_t mux;
    uint32_t rate;

    CHECK_EQ(lms7002m_radio_set_sample_rate(radio, 61440000), LMS7002M_OK);
    mux = sim.regs[0][0x002a];
    CHECK_EQ(lms7002m_radio_load(radio, "tests/data/xtrx_rf.ini"), LMS7002M_OK);
    CHECK_EQ(sim.regs[0][0x0023], 0x5542);
    CHECK_EQ(sim.regs[0][0x002a], 0x0196);
    CHECK_EQ(sim.regs[0][0x0020], 0xfffd);
    /* Same multiplexers, but RXRDCLK: MCLK2 in the file, MCLK1 (clock of the port) here. */
    CHECK_EQ(mux & ~0x000c, 0x0196 & ~0x000c);
    CHECK_EQ(lms7002m_radio_get_sample_rate(radio, &rate), LMS7002M_OK);
    CHECK(rate > 0);

    CHECK_EQ(lms7002m_radio_load(radio, "tests/data/missing.ini"), LMS7002M_ERR_FILE);
    CHECK_EQ(lms7002m_radio_load(radio, "Makefile"), LMS7002M_ERR_FILE);
    CHECK_EQ(sim.regs[0][0x002a], 0x0196); /* Refused files change nothing. */
    lms7002m_radio_destroy(radio);
}

static void test_rates(void)
{
    struct lms7002m_radio *radio = open_radio(1, 1);
    struct lms7002m_rate_plan plan;
    uint32_t rate, readback;
    unsigned ch;

    for (rate = LMS7002M_RATE_MIN; rate <= LMS7002M_RATE_MAX; rate += rate < 2000000 ? 77777 : 1234567) {
        int error;
        CHECK_EQ(lms7002m_plan_rate(rate, &plan), LMS7002M_OK);
        CHECK(plan.cgen_hz <= 640000000);
        CHECK_EQ(plan.cgen_hz, (uint64_t)rate*4*plan.oversampling);
        CHECK(plan.oversampling == 32 || (uint64_t)plan.cgen_hz*2 > 640000000);
        CHECK_EQ(lms7002m_radio_set_sample_rate(radio, rate), LMS7002M_OK);
        CHECK_EQ(lms7002m_radio_get_sample_rate(radio, &readback), LMS7002M_OK);
        error = (int)(readback - rate);
        CHECK(error >= -2 && error <= 2);
        for (ch = 0; ch < 2; ch++) {
            CHECK_EQ(FIELD(sim.regs[ch][0x0403], 14, 12), plan.hb); /* HBD_OVR_RXTSP. */
            CHECK_EQ(FIELD(sim.regs[ch][0x0203], 14, 12), plan.hb); /* HBI_OVR_TXTSP. */
        }
    }
    CHECK_EQ(lms7002m_plan_rate(61440000, &plan), LMS7002M_OK);
    CHECK_EQ(plan.cgen_hz, 491520000);
    CHECK_EQ(plan.data_clk_hz, 122880000);
    CHECK_EQ(plan.hb, 0);

    CHECK_EQ(lms7002m_radio_set_sample_rate(radio, LMS7002M_RATE_MAX + 1), LMS7002M_ERR_RANGE);
    CHECK_EQ(lms7002m_radio_set_sample_rate(radio, 0), LMS7002M_ERR_RANGE);
    sim.pll_broken = 1;
    CHECK_EQ(lms7002m_radio_set_sample_rate(radio, 30720000), LMS7002M_ERR_LOCK);
    lms7002m_radio_destroy(radio);
}

static void test_frequency(void)
{
    struct lms7002m_radio *radio = open_radio(1, 1);
    struct lms7002m_radio_status status;
    uint64_t freq, readback;
    int offset, tx;

    /* VCOs off the models of the driver: the search has to find the lock. */
    for (offset = -20; offset <= 20; offset += 10) {
        sim.vco_offset = offset;
        for (tx = 0; tx < 2; tx++) {
            for (freq = LMS7002M_LO_MIN + 20000000; freq < LMS7002M_LO_MAX - 40000000; freq += 111111111) {
                CHECK_EQ(lms7002m_radio_set_frequency(radio, tx, freq), LMS7002M_OK);
                CHECK_EQ(lms7002m_radio_get_frequency(radio, tx, &readback), LMS7002M_OK);
                CHECK(llabs((long long)(readback - freq)) <= 50);
            }
        }
    }
    sim.vco_offset = 0;
    CHECK_EQ(lms7002m_radio_set_sample_rate(radio, 30720000), LMS7002M_OK);
    CHECK_EQ(lms7002m_radio_set_frequency(radio, false, 2450000000ULL), LMS7002M_OK);
    CHECK_EQ(lms7002m_radio_set_frequency(radio, true,  2400000000ULL), LMS7002M_OK);
    CHECK_EQ(lms7002m_radio_get_frequency(radio, false, &readback), LMS7002M_OK);
    CHECK(llabs((long long)(readback - 2450000000ULL)) <= 50); /* Independent LOs. */
    CHECK_EQ(lms7002m_radio_get_status(radio, &status), LMS7002M_OK);
    CHECK(status.cgen_locked && status.rx_locked && status.tx_locked);
    CHECK_EQ(status.temperature_mc, 45000 - 2*1752);

    CHECK_EQ(lms7002m_radio_set_frequency(radio, false, 10000000), LMS7002M_ERR_RANGE);
    CHECK_EQ(lms7002m_radio_set_frequency(radio, false, 6000000000ULL), LMS7002M_ERR_RANGE);
    sim.pll_broken = 1;
    CHECK_EQ(lms7002m_radio_set_frequency(radio, false, 2450000000ULL), LMS7002M_ERR_LOCK);
    CHECK_EQ(lms7002m_radio_get_status(radio, &status), LMS7002M_OK);
    CHECK(!status.cgen_locked && !status.rx_locked && !status.tx_locked);
    lms7002m_radio_destroy(radio);
}

static void test_gains(void)
{
    struct lms7002m_radio *radio = open_radio(1, 1);
    int gain, previous_lna = 0, readback, lna, tia, pga;

    for (gain = LMS7002M_RX_GAIN_MIN; gain <= LMS7002M_RX_GAIN_MAX; gain++) {
        CHECK_EQ(lms7002m_radio_set_gain(radio, false, 1, gain), LMS7002M_OK);
        CHECK_EQ(lms7002m_radio_get_gain(radio, false, 1, &readback), LMS7002M_OK);
        CHECK_EQ(readback, gain);
        lms7002m_radio_get_stage_gain(radio, 1, LMS7002M_GAIN_LNA, &lna);
        lms7002m_radio_get_stage_gain(radio, 1, LMS7002M_GAIN_TIA, &tia);
        lms7002m_radio_get_stage_gain(radio, 1, LMS7002M_GAIN_PGA, &pga);
        CHECK(lna >= previous_lna);
        CHECK(tia == 0 || lna == 30);
        CHECK(pga <= 2 || lna == 30);
        previous_lna = lna;
    }
    CHECK_EQ(lms7002m_radio_get_gain(radio, false, 0, &readback), LMS7002M_OK);
    CHECK_EQ(readback, LMS7002M_RX_GAIN_MIN); /* Other channel unchanged. */
    for (gain = LMS7002M_TX_GAIN_MIN; gain <= LMS7002M_TX_GAIN_MAX; gain++) {
        CHECK_EQ(lms7002m_radio_set_gain(radio, true, 0, gain), LMS7002M_OK);
        CHECK_EQ(lms7002m_radio_get_gain(radio, true, 0, &readback), LMS7002M_OK);
        CHECK(abs(readback - gain) <= 1); /* 2 dB steps at the low gains. */
    }
    CHECK_EQ(lms7002m_radio_set_gain(radio, true, 0, 1000), LMS7002M_OK);
    CHECK_EQ(lms7002m_radio_get_gain(radio, true, 0, &readback), LMS7002M_OK);
    CHECK_EQ(readback, LMS7002M_TX_GAIN_MAX);
    CHECK_EQ(lms7002m_radio_set_gain(radio, true, 2, 0), LMS7002M_ERR_INVAL);
    lms7002m_radio_destroy(radio);
}

static void test_bandwidth(void)
{
    static const uint32_t bandwidths[] = {1500000, 5000000, 20000000, 40000000, 56000000, 130000000, 200000000};
    struct lms7002m_radio *radio = open_radio(1, 1);
    unsigned i;
    int tx, gain;

    for (tx = 0; tx < 2; tx++)
        for (gain = 20; gain <= 60; gain += 40)
            for (i = 0; i < sizeof(bandwidths)/sizeof(bandwidths[0]); i++) {
                int readback, expected = tx && gain > 52 ? 52 : gain;
                CHECK_EQ(lms7002m_radio_set_gain(radio, tx, 1, gain), LMS7002M_OK);
                CHECK_EQ(lms7002m_radio_set_bandwidth(radio, tx, 1, bandwidths[i]), LMS7002M_OK);
                CHECK_EQ(lms7002m_radio_get_gain(radio, tx, 1, &readback), LMS7002M_OK);
                CHECK_EQ(readback, expected); /* Gain kept. */
            }
    CHECK_EQ(lms7002m_radio_set_bandwidth(radio, false, 0, 0), LMS7002M_ERR_INVAL);
    lms7002m_radio_destroy(radio);
}

static void test_antennas(void)
{
    struct lms7002m_radio *radio = open_radio(1, 1);
    enum lms7002m_antenna antenna;

    CHECK_EQ(lms7002m_antenna_from_name(false, "LNAW", &antenna), LMS7002M_OK);
    CHECK_EQ(antenna, LMS7002M_RX_LNAW);
    CHECK_EQ(lms7002m_radio_set_antenna(radio, false, 1, antenna), LMS7002M_OK);
    CHECK_EQ(FIELD(sim.regs[1][0x010d], 8, 7), 3); /* SEL_PATH_RFE. */
    CHECK(FIELD(sim.regs[0][0x010d], 8, 7) != 3);
    CHECK_EQ(lms7002m_radio_set_antenna(radio, true, 0, LMS7002M_TX_BAND2), LMS7002M_OK);
    CHECK_EQ(FIELD(sim.regs[0][0x0103], 11, 10), 1); /* SEL_BAND1/2_TRF. */
    CHECK_EQ(lms7002m_radio_set_antenna(radio, true, 0, LMS7002M_TX_BAND1), LMS7002M_OK);
    CHECK_EQ(FIELD(sim.regs[0][0x0103], 11, 10), 2);
    CHECK_EQ(lms7002m_antenna_from_name(true, "LNAW", &antenna), LMS7002M_ERR_INVAL);
    CHECK_EQ(lms7002m_radio_set_antenna(radio, true, 0, LMS7002M_RX_LB2), LMS7002M_ERR_INVAL);
    CHECK(!strcmp(lms7002m_antenna_name(true, LMS7002M_TX_BAND1), "BAND1"));
    lms7002m_radio_destroy(radio);
}

static void test_calibration(void)
{
    unsigned ch;
    int tx;

    for (tx = 0; tx < 2; tx++) {
        for (ch = 0; ch < 2; ch++) {
            struct lms7002m_radio *radio = open_radio(1, 1);
            uint16_t base = tx ? 0x0200 : 0x0400;
            uint32_t rate;
            uint16_t mux;
            int gain, phase, diff;

            CHECK_EQ(lms7002m_radio_set_sample_rate(radio, 30720000), LMS7002M_OK);
            CHECK_EQ(lms7002m_radio_set_frequency(radio, false, 2450000000ULL), LMS7002M_OK);
            CHECK_EQ(lms7002m_radio_set_frequency(radio, true,  2450000000ULL), LMS7002M_OK);
            CHECK_EQ(lms7002m_radio_set_gain(radio, false, ch, 30), LMS7002M_OK);
            CHECK_EQ(lms7002m_radio_set_gain(radio, true,  ch, 40), LMS7002M_OK);
            mux = sim.regs[0][0x002a];
            CHECK_EQ(lms7002m_radio_calibrate(radio, tx, ch, 20000000), LMS7002M_OK);

            /* Imbalance of the simulated chip found, on the right channel. */
            phase = FIELD(sim.regs[ch][base + 3], 11, 0);
            phase = phase & 0x800 ? phase - 0x1000 : phase;
            CHECK(abs(phase - sim.phase[tx]) <= 1);
            diff = tx ? FIELD(sim.regs[ch][0x0202], 10, 0) - FIELD(sim.regs[ch][0x0201], 10, 0) :
                        FIELD(sim.regs[ch][0x0401], 10, 0) - FIELD(sim.regs[ch][0x0402], 10, 0);
            CHECK(abs(diff - (sim.gain[tx] - 2047)) <= 2);
            CHECK_EQ(FIELD(sim.regs[!ch][base + 3], 11, 0), 0);

            /* Configuration back. */
            CHECK_EQ(lms7002m_radio_get_sample_rate(radio, &rate), LMS7002M_OK);
            CHECK(abs((int)(rate - 30720000)) <= 2);
            CHECK_EQ(lms7002m_radio_get_gain(radio, false, ch, &gain), LMS7002M_OK);
            CHECK_EQ(gain, 30);
            CHECK_EQ(lms7002m_radio_get_gain(radio, true, ch, &gain), LMS7002M_OK);
            CHECK_EQ(gain, 40);
            CHECK_EQ(sim.regs[0][0x002a], mux);
            CHECK_EQ(sim.regs[0][0x0020], 0xfffd);

            sim.no_signal = 1;
            CHECK_EQ(lms7002m_radio_calibrate(radio, tx, ch, 20000000), LMS7002M_ERR_CALIBRATION);
            CHECK_EQ(sim.regs[0][0x002a], mux);
            lms7002m_radio_destroy(radio);
        }
    }
}

static void test_interface_test(void)
{
    struct lms7002m_radio *radio = open_radio(1, 1);
    uint16_t before[2] = {sim.regs[0][0x040c], sim.regs[1][0x040c]};
    uint16_t mux       = sim.regs[0][0x002a];
    unsigned ch;

    sim.bad_releases = 0;
    CHECK_EQ(lms7002m_radio_reset_interface(radio), LMS7002M_OK);
    CHECK_EQ(sim.bad_releases, 0);
    CHECK_EQ(sim.regs[0][0x0086] & (1 << 4), 0); /* Clock running again. */
    CHECK_EQ(lms7002m_radio_set_rx_pattern(radio, true, 0x555, 0xaaa), LMS7002M_OK);
    CHECK_EQ(lms7002m_radio_set_rx_pattern(radio, true, 0x123, 0xedc), LMS7002M_OK);
    for (ch = 0; ch < 2; ch++) {
        CHECK_EQ(FIELD(sim.regs[ch][0x040c], 8, 0), 0x1ff);
        CHECK_EQ(FIELD(sim.regs[ch][0x0400], 2, 2), 1);  /* INSEL_RXTSP: test signal. */
        CHECK_EQ(sim.regs[ch][0x040b], 0xedc8);          /* Last DC value loaded: Q.  */
    }
    CHECK_EQ(lms7002m_radio_set_rx_pattern(radio, false, 0, 0), LMS7002M_OK);
    for (ch = 0; ch < 2; ch++) {
        CHECK_EQ(sim.regs[ch][0x040c], before[ch]);
        CHECK_EQ(FIELD(sim.regs[ch][0x0400], 2, 2), 0);
    }
    CHECK_EQ(lms7002m_radio_set_digital_loopback(radio, true), LMS7002M_OK);
    CHECK_EQ(FIELD(sim.regs[0][0x002a], 11, 10), 1);
    CHECK_EQ(lms7002m_radio_set_digital_loopback(radio, false), LMS7002M_OK);
    CHECK_EQ(sim.regs[0][0x002a], mux);
    lms7002m_radio_destroy(radio);
}

static void test_registers(const char *path)
{
    struct lms7002m_radio *radio = open_radio(1, 1);
    struct sim saved;
    uint64_t freq;
    uint32_t rate;
    uint16_t value;
    int gain;

    CHECK_EQ(lms7002m_radio_write(radio, 1, 0x0404, 0x1234), LMS7002M_OK);
    CHECK_EQ(lms7002m_radio_read(radio, 1, 0x0404, &value), LMS7002M_OK);
    CHECK_EQ(value, 0x1234);
    CHECK_EQ(sim.regs[1][0x0404], 0x1234);
    CHECK(sim.regs[0][0x0404] != 0x1234);

    CHECK_EQ(lms7002m_radio_set_sample_rate(radio, 15360000), LMS7002M_OK);
    CHECK_EQ(lms7002m_radio_set_frequency(radio, false, 1800000000ULL), LMS7002M_OK);
    CHECK_EQ(lms7002m_radio_set_gain(radio, false, 1, 41), LMS7002M_OK);
    CHECK_EQ(lms7002m_radio_write(radio, 0, 0x05c7, 0x8015), LMS7002M_OK);
    CHECK_EQ(lms7002m_radio_save(radio, path), LMS7002M_OK);
    saved = sim;
    lms7002m_radio_destroy(radio);

    /* Other chip. */
    radio = open_radio(1, 1);
    sim.dc_loads = 0;
    CHECK_EQ(lms7002m_radio_load(radio, path), LMS7002M_OK);
    CHECK_EQ(sim.dc_loads, 0xff);           /* The 8 analog DC corrections loaded. */
    CHECK_EQ(sim.regs[0][0x05c7] & 0x3fff, 0x0015);
    CHECK_EQ(lms7002m_radio_get_sample_rate(radio, &rate), LMS7002M_OK);
    CHECK(abs((int)(rate - 15360000)) <= 2);
    CHECK_EQ(lms7002m_radio_get_frequency(radio, false, &freq), LMS7002M_OK);
    CHECK(llabs((long long)(freq - 1800000000ULL)) <= 50);
    CHECK_EQ(lms7002m_radio_get_gain(radio, false, 1, &gain), LMS7002M_OK);
    CHECK_EQ(gain, 41);
    CHECK(!memcmp(saved.regs[1] + 0x0400, sim.regs[1] + 0x0400, 0x20*sizeof(uint16_t)));
    /* Gain of the file kept by a change of bandwidth. */
    CHECK_EQ(lms7002m_radio_set_bandwidth(radio, false, 1, 10000000), LMS7002M_OK);
    CHECK_EQ(lms7002m_radio_get_gain(radio, false, 1, &gain), LMS7002M_OK);
    CHECK_EQ(gain, 41);
    lms7002m_radio_destroy(radio);
}

int main(int argc, char **argv)
{
    test_create();
    test_probe();
    test_init();
    test_ports();
    test_reference_files();
    test_rates();
    test_frequency();
    test_gains();
    test_bandwidth();
    test_antennas();
    test_calibration();
    test_interface_test();
    test_registers(argc > 1 ? argv[1] : "build/test_radio.ini");
    printf("%s\n", failures ? "FAILED" : "OK");
    return failures != 0;
}
