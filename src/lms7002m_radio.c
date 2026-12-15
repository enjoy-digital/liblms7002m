/* SPDX-License-Identifier: BSD-2-Clause
 *
 * LMS7002M radio, see lms7002m/lms7002m_radio.h.
 *
 * Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "lms7002m/lms7002m_radio.h"

/* Private headers of the embedded driver (upstream/lms7002m). */
#include "csr_data.h"
#include "privates.h"
#include "spi.h"

#include "lms7002m_defaults.h"

#define ARRAY_SIZE(x) (sizeof(x)/sizeof((x)[0]))

#define CGEN_MAX_HZ   640000000U
#define VERSION       7

/* SPI_READ batch: the registers are transferred by blocks. */
#define BLOCK         64

struct lms7002m_radio {
    struct lms7002m_radio_config config;
    struct lms7002m_reg         *regs; /* Copy of config.regs. */
    struct lms7002m_context     *ctx;
    int                          io_error; /* An SPI transfer failed since lms_enter(). */
    /* The RX filter setup of the driver changes the PGA and depends on the TIA: gains restored. */
    int                          pga_db[LMS7002M_CHANNELS];
    /* RX pattern: bypasses of the RXTSP (0x040c) to restore. */
    bool                         pattern;
    uint16_t                     pattern_saved[LMS7002M_CHANNELS];
};

/* Helpers ----------------------------------------------------------------------------------------*/

/* The driver does not check the SPI transfers: the errors are kept here for the end of the call. */
static int lms_spi_hook(const uint32_t *mosi, uint32_t *miso, uint32_t count, void *data)
{
    struct lms7002m_radio *radio = data;
    int rc;

    if (miso)
        memset(miso, 0, count*sizeof(*miso));
    rc = radio->config.spi(mosi, miso, count, radio->config.spi_data);
    if (rc != 0)
        radio->io_error = 1;
    return rc;
}

static int lms_enter(struct lms7002m_radio *radio)
{
    if (!radio)
        return LMS7002M_ERR_INVAL;
    radio->io_error = 0;
    return LMS7002M_OK;
}

/* Result of a call: an SPI error explains any other one. */
static int lms_leave(struct lms7002m_radio *radio, int rc)
{
    return radio->io_error ? LMS7002M_ERR_IO : rc;
}

static enum lms7002m_channel lms_mac(unsigned channel)
{
    return channel ? LMS7002M_CHANNEL_B : LMS7002M_CHANNEL_A;
}

static struct lms7002m_decibel lms_db(int db)
{
    struct lms7002m_decibel v = { db*(1 << 16) };
    return v;
}

static int lms_db_int(struct lms7002m_decibel v)
{
    return v.data/(1 << 16);
}

static int lms_clip(int v, int min, int max)
{
    return v < min ? min : v > max ? max : v;
}

const char *lms7002m_strerror(int error)
{
    switch (error) {
    case LMS7002M_OK:              return "OK";
    case LMS7002M_ERR_INVAL:       return "invalid argument";
    case LMS7002M_ERR_RANGE:       return "value out of range";
    case LMS7002M_ERR_IO:          return "SPI transfer failed";
    case LMS7002M_ERR_NO_CHIP:     return "no LMS7002M on the SPI";
    case LMS7002M_ERR_LOCK:        return "PLL not locked";
    case LMS7002M_ERR_CALIBRATION: return "calibration failed";
    case LMS7002M_ERR_FILE:        return "invalid register file";
    case LMS7002M_ERR_NOMEM:       return "out of memory";
    default:                       return "unknown error";
    }
}

/* Create / Destroy -------------------------------------------------------------------------------*/

int lms7002m_radio_create(struct lms7002m_radio **out, const struct lms7002m_radio_config *config)
{
    struct lms7002m_radio *radio;
    lms7002m_hooks hooks;
    size_t i;

    if (!out || !config || !config->spi || config->ref_clk_hz < 10000000 || config->ref_clk_hz > 52000000 ||
        (config->rx_port != 1 && config->rx_port != 2) || (config->nregs && !config->regs))
        return LMS7002M_ERR_INVAL;
    *out = NULL;
    for (i = 0; i < config->nregs; i++) {
        uint16_t addr = config->regs[i].addr;
        if (addr == 0x0020 || addr == 0x0023 || addr == 0x002a || addr == 0x002b)
            return LMS7002M_ERR_INVAL;
    }

    if (!(radio = calloc(1, sizeof(*radio))))
        return LMS7002M_ERR_NOMEM;
    radio->config = *config;
    if (config->nregs) {
        if (!(radio->regs = malloc(config->nregs*sizeof(*radio->regs)))) {
            free(radio);
            return LMS7002M_ERR_NOMEM;
        }
        memcpy(radio->regs, config->regs, config->nregs*sizeof(*radio->regs));
        radio->config.regs = radio->regs;
    }

    memset(&hooks, 0, sizeof(hooks));
    hooks.log            = config->log;
    hooks.log_userData   = config->log_data;
    hooks.spi16_transact = lms_spi_hook;
    hooks.spi16_userData = radio;
    if (!(radio->ctx = lms7002m_create(&hooks))) {
        free(radio->regs);
        free(radio);
        return LMS7002M_ERR_NOMEM;
    }
    lms7002m_set_reference_clock(radio->ctx, config->ref_clk_hz);
    *out = radio;
    return LMS7002M_OK;
}

void lms7002m_radio_destroy(struct lms7002m_radio *radio)
{
    if (!radio)
        return;
    lms7002m_destroy(radio->ctx);
    free(radio->regs);
    free(radio);
}

struct lms7002m_context *lms7002m_radio_context(struct lms7002m_radio *radio)
{
    return radio ? radio->ctx : NULL;
}

/* Probe / Init -----------------------------------------------------------------------------------*/

static int lms_probe(struct lms7002m_radio *radio, struct lms7002m_chip_id *id)
{
    static const uint16_t patterns[] = {0x5a5a, 0xa5a5, 0x0000, 0xffff, 0x1234};
    struct lms7002m_context *ctx = radio->ctx;
    uint16_t v, saved;
    size_t i;
    int rc = LMS7002M_OK;

    v = lms7002m_spi_read(ctx, 0x002f);
    if (id) {
        id->version  = (v >> 11) & 0x1f;
        id->revision = (v >>  6) & 0x1f;
        id->mask     = v & 0x3f;
    }
    if (v == 0x0000 || v == 0xffff || (v >> 11) != VERSION)
        return LMS7002M_ERR_NO_CHIP;

    /* LML1 sample positions: 16 bits without effect while they are restored. */
    saved = lms7002m_spi_read(ctx, 0x0024);
    for (i = 0; i < ARRAY_SIZE(patterns); i++) {
        lms7002m_spi_write(ctx, 0x0024, patterns[i]);
        if (lms7002m_spi_read(ctx, 0x0024) != patterns[i])
            rc = LMS7002M_ERR_NO_CHIP;
    }
    lms7002m_spi_write(ctx, 0x0024, saved);
    return rc;
}

int lms7002m_radio_probe(struct lms7002m_radio *radio, struct lms7002m_chip_id *id)
{
    int rc = lms_enter(radio);
    return rc ? rc : lms_leave(radio, lms_probe(radio, id));
}

static void lms_write_regs(struct lms7002m_radio *radio, const struct lms7002m_reg *regs, size_t count)
{
    uint32_t mosi[BLOCK];
    size_t i, n = 0;

    for (i = 0; i < count; i++) {
        mosi[n++] = (1u << 31) | ((uint32_t)regs[i].addr << 16) | regs[i].value;
        if (n == BLOCK || i == count - 1) {
            lms_spi_hook(mosi, NULL, (uint32_t)n, radio);
            n = 0;
        }
    }
}

/* LimeLight ports: directions, and the clocks of the FIFOs and of MCLK1/MCLK2 for the port of each
 * direction. The driver only knows RX on port 2 (as the LimeSDR boards): its set_interface_frequency()
 * selects MCLK2 to read the RX FIFO whatever the port, while the samples go out on port 1 with MCLK1.
 * Called again after it. */
static void lms_setup_ports(struct lms7002m_radio *radio)
{
    struct lms7002m_context *ctx = radio->ctx;
    const bool rx1 = radio->config.rx_port == 1;

    /* Pads directions automatic, interface enabled, TRXIQ modes, frames starting with IQSEL low. */
    lms7002m_spi_write(ctx, 0x0023, rx1 ? 0x5542 : 0x5550);
    lms7002m_spi_modify_csr(ctx, LMS7002M_TX_MUX,      rx1 ? 1 : 0); /* TX samples from port 2/1.  */
    lms7002m_spi_modify_csr(ctx, LMS7002M_TXWRCLK_MUX, rx1 ? 1 : 0); /* ... written with FCLK2/1,  */
    lms7002m_spi_modify_csr(ctx, LMS7002M_TXRDCLK_MUX, 2);           /* ... read by the TXTSP.     */
    lms7002m_spi_modify_csr(ctx, LMS7002M_RXWRCLK_MUX, 2);           /* RX: written by the RXTSP,  */
    lms7002m_spi_modify_csr(ctx, LMS7002M_RXRDCLK_MUX, rx1 ? 0 : 1); /* ... read with MCLK1/2.     */
    /* MCLK of the RX port from the RXTSP clock, the other one from the TXTSP clock (bit 0); divided
     * or not (bit 1) by set_interface_frequency(). */
    lms7002m_spi_modify(ctx, 0x002b, 2, 2, rx1 ? 1 : 0);
    lms7002m_spi_modify(ctx, 0x002b, 4, 4, rx1 ? 0 : 1);
}

static int lms_set_stage_gain(struct lms7002m_radio *radio, unsigned channel, enum lms7002m_gain_stage stage, int db)
{
    enum lms7002m_channel mac = lms_mac(channel);

    switch (stage) {
    case LMS7002M_GAIN_LNA:
        lms7002m_set_rfelna_db(radio->ctx, lms_db(lms_clip(db, 0, 30)), mac);
        break;
    case LMS7002M_GAIN_TIA:
        lms7002m_set_rfetia_db(radio->ctx, lms_db(lms_clip(db, 0, 12)), mac);
        break;
    case LMS7002M_GAIN_PGA:
        radio->pga_db[channel] = lms_clip(db, -12, 19);
        lms7002m_set_rbbpga_db(radio->ctx, lms_db(radio->pga_db[channel]), mac);
        break;
    case LMS7002M_GAIN_PAD:
        lms7002m_set_trfpad_db(radio->ctx, lms_db(lms_clip(db, 0, 52)), mac);
        break;
    default:
        return LMS7002M_ERR_INVAL;
    }
    return LMS7002M_OK;
}

static int lms_set_gain(struct lms7002m_radio *radio, bool tx, unsigned channel, int db);

static void lms_enable(struct lms7002m_radio *radio, bool tx, unsigned channel, bool enable)
{
    enum lms7002m_channel saved;

    lms7002m_enable_channel(radio->ctx, tx, lms_mac(channel), enable);
    /* NCOs/mixers not used. */
    saved = lms7002m_set_active_channel_readback(radio->ctx, lms_mac(channel));
    lms7002m_spi_modify_csr(radio->ctx, tx ? LMS7002M_CMIX_BYP_TXTSP : LMS7002M_CMIX_BYP_RXTSP, 1);
    lms7002m_set_active_channel(radio->ctx, saved);
}

/* Resets of 0x0020, active low. */
#define RESET_LOGIC 0xaa00 /* LRST_TX_B/A, LRST_RX_B/A. */
#define RESET_FIFOS 0x00c0 /* SRST_RXFIFO/TXFIFO.       */

static void lms_reset_interface(struct lms7002m_radio *radio)
{
    const uint16_t released = lms7002m_spi_read(radio->ctx, 0x0020) | 0xffc0;
    uint16_t mux     = lms7002m_spi_read_csr(radio->ctx, LMS7002M_TX_MUX);
    uint16_t divider = lms7002m_spi_read_csr(radio->ctx, LMS7002M_PD_FDIV_O_CGEN);

    /* Released with the clocks running (as the driver does), the TXTSP of a channel can latch its
     * samples wrongly (I/Q image at -5 dBc, until the next reset), for up to a third of the resets
     * depending on the rate. Output divider of CGEN stopped during the resets (the PLL stays
     * locked) and FIFOs released first: measured at 2 resets out of 2160. */
    lms7002m_spi_write(radio->ctx, 0x0020, released & (uint16_t)~(RESET_LOGIC | RESET_FIFOS));
    lms7002m_spi_modify_csr(radio->ctx, LMS7002M_PD_FDIV_O_CGEN, 1);
    lms7002m_sleep(20);
    lms7002m_spi_write(radio->ctx, 0x0020, released & (uint16_t)~RESET_LOGIC);
    lms7002m_spi_write(radio->ctx, 0x0020, released);
    /* Flushes the sample kept by the TX interface (as LimeSuiteNG). */
    lms7002m_spi_modify_csr(radio->ctx, LMS7002M_TX_MUX, 2);
    lms7002m_spi_modify_csr(radio->ctx, LMS7002M_TX_MUX, mux);
    lms7002m_sleep(20);
    lms7002m_spi_modify_csr(radio->ctx, LMS7002M_PD_FDIV_O_CGEN, divider);
}

int lms7002m_radio_init(struct lms7002m_radio *radio)
{
    struct lms7002m_context *ctx;
    unsigned ch;
    int rc = lms_enter(radio);

    if (rc)
        return rc;
    ctx = radio->ctx;
    radio->pattern = false;
    lms7002m_spi_modify_csr(ctx, LMS7002M_SPIMODE, 1); /* 4-wire SPI. */
    if ((rc = lms_probe(radio, NULL)))
        return lms_leave(radio, rc);

    /* Registers of the SPI switch (baseband side), then of the two channels at once. */
    lms7002m_spi_write(ctx, 0x0006, 0x0000);
    lms7002m_spi_write(ctx, 0x0020, 0xffff);
    lms_write_regs(radio, lms7002m_defaults, ARRAY_SIZE(lms7002m_defaults));
    lms_write_regs(radio, radio->config.regs, radio->config.nregs);
    lms7002m_spi_write(ctx, 0x0020, 0xfffd);
    lms7002m_spi_modify_csr(ctx, LMS7002M_MIMO_SISO, 0);
    lms_setup_ports(radio);

    /* Lowest gains before the channels are enabled. */
    for (ch = 0; ch < LMS7002M_CHANNELS; ch++) {
        lms_set_gain(radio, true,  ch, LMS7002M_TX_GAIN_MIN);
        lms_set_gain(radio, false, ch, LMS7002M_RX_GAIN_MIN);
        lms_enable(radio, true,  ch, true);
        lms_enable(radio, false, ch, true);
    }
    lms_reset_interface(radio);
    return lms_leave(radio, LMS7002M_OK);
}

int lms7002m_radio_enable(struct lms7002m_radio *radio, bool tx, unsigned channel, bool enable)
{
    int rc = lms_enter(radio);

    if (rc)
        return rc;
    if (channel >= LMS7002M_CHANNELS)
        return LMS7002M_ERR_INVAL;
    lms_enable(radio, tx, channel, enable);
    return lms_leave(radio, LMS7002M_OK);
}

/* Sample Rate ------------------------------------------------------------------------------------*/

int lms7002m_plan_rate(uint32_t rate, struct lms7002m_rate_plan *plan)
{
    uint8_t hb;

    if (!plan)
        return LMS7002M_ERR_INVAL;
    if (rate < LMS7002M_RATE_MIN || rate > LMS7002M_RATE_MAX)
        return LMS7002M_ERR_RANGE;
    /* CGEN = 4 x ADC rate, the ADC rate being 2^(hb + 1) x the sample rate: the highest one. The
     * same ratio is used for TX: the two MCLKs and the dividers are then valid for both ports. */
    for (hb = 4; hb > 0; hb--)
        if ((uint64_t)rate*4*(2u << hb) <= CGEN_MAX_HZ)
            break;
    plan->rate         = rate;
    plan->hb           = hb;
    plan->oversampling = 2u << hb;
    plan->adc_hz       = rate*plan->oversampling;
    plan->cgen_hz      = plan->adc_hz*4;
    plan->data_clk_hz  = rate*2;
    return LMS7002M_OK;
}

int lms7002m_radio_set_sample_rate(struct lms7002m_radio *radio, uint32_t rate)
{
    struct lms7002m_rate_plan plan;
    struct lms7002m_context *ctx;
    lime_Result result;
    unsigned mac;
    int rc = lms_enter(radio);

    if (rc || (rc = lms7002m_plan_rate(rate, &plan)))
        return rc;
    ctx = radio->ctx;

    /* DAC clock = ADC clock = CGEN/4. */
    lms7002m_spi_modify_csr(ctx, LMS7002M_EN_ADCCLKH_CLKGN, 0);
    lms7002m_spi_modify_csr(ctx, LMS7002M_CLKH_OV_CLKL_CGEN, 2);
    for (mac = 2; mac >= 1; mac--) {
        lms7002m_spi_modify_csr(ctx, LMS7002M_MAC, mac);
        lms7002m_spi_modify_csr(ctx, LMS7002M_HBD_OVR_RXTSP, plan.hb);
        lms7002m_spi_modify_csr(ctx, LMS7002M_HBI_OVR_TXTSP, plan.hb);
    }
    result = lms7002m_set_interface_frequency(ctx, plan.cgen_hz, plan.hb, plan.hb);
    lms_setup_ports(radio);
    lms_reset_interface(radio);
    return lms_leave(radio, result == lime_Result_Success ? LMS7002M_OK : LMS7002M_ERR_LOCK);
}

int lms7002m_radio_get_sample_rate(struct lms7002m_radio *radio, uint32_t *rate)
{
    int rc = lms_enter(radio);

    if (rc)
        return rc;
    if (!rate)
        return LMS7002M_ERR_INVAL;
    *rate = lms7002m_get_sample_rate(radio->ctx, false, LMS7002M_CHANNEL_A);
    return lms_leave(radio, LMS7002M_OK);
}

int lms7002m_radio_reset_interface(struct lms7002m_radio *radio)
{
    int rc = lms_enter(radio);

    if (rc)
        return rc;
    lms_reset_interface(radio);
    return lms_leave(radio, LMS7002M_OK);
}

/* Frequency --------------------------------------------------------------------------------------*/

int lms7002m_radio_set_frequency(struct lms7002m_radio *radio, bool tx, uint64_t freq_hz)
{
    lime_Result result;
    int rc = lms_enter(radio);

    if (rc)
        return rc;
    if (freq_hz < LMS7002M_LO_MIN || freq_hz > LMS7002M_LO_MAX)
        return LMS7002M_ERR_RANGE;
    result = lms7002m_set_frequency_sx(radio->ctx, tx, freq_hz);
    return lms_leave(radio, result == lime_Result_Success ? LMS7002M_OK : LMS7002M_ERR_LOCK);
}

int lms7002m_radio_get_frequency(struct lms7002m_radio *radio, bool tx, uint64_t *freq_hz)
{
    int rc = lms_enter(radio);

    if (rc)
        return rc;
    if (!freq_hz)
        return LMS7002M_ERR_INVAL;
    *freq_hz = lms7002m_get_frequency_sx(radio->ctx, tx);
    return lms_leave(radio, LMS7002M_OK);
}

/* Antennas ---------------------------------------------------------------------------------------*/

static const struct {
    bool                  tx;
    enum lms7002m_antenna antenna;
    const char           *name;
} lms_antennas[] = {
    {false, LMS7002M_RX_LNAH,  "LNAH"},
    {false, LMS7002M_RX_LNAL,  "LNAL"},
    {false, LMS7002M_RX_LNAW,  "LNAW"},
    {false, LMS7002M_RX_LB1,   "LB1"},
    {false, LMS7002M_RX_LB2,   "LB2"},
    {true,  LMS7002M_TX_BAND1, "BAND1"},
    {true,  LMS7002M_TX_BAND2, "BAND2"},
};

const char *lms7002m_antenna_name(bool tx, enum lms7002m_antenna antenna)
{
    size_t i;

    for (i = 0; i < ARRAY_SIZE(lms_antennas); i++)
        if (lms_antennas[i].tx == tx && lms_antennas[i].antenna == antenna)
            return lms_antennas[i].name;
    return NULL;
}

int lms7002m_antenna_from_name(bool tx, const char *name, enum lms7002m_antenna *antenna)
{
    size_t i;

    if (!name || !antenna)
        return LMS7002M_ERR_INVAL;
    for (i = 0; i < ARRAY_SIZE(lms_antennas); i++) {
        if (lms_antennas[i].tx == tx && !strcmp(lms_antennas[i].name, name)) {
            *antenna = lms_antennas[i].antenna;
            return LMS7002M_OK;
        }
    }
    return LMS7002M_ERR_INVAL;
}

int lms7002m_radio_set_antenna(struct lms7002m_radio *radio, bool tx, unsigned channel, enum lms7002m_antenna antenna)
{
    int rc = lms_enter(radio);

    if (rc)
        return rc;
    if (channel >= LMS7002M_CHANNELS || !lms7002m_antenna_name(tx, antenna))
        return LMS7002M_ERR_INVAL;
    lms7002m_set_path(radio->ctx, tx, lms_mac(channel), (uint8_t)antenna);
    return lms_leave(radio, LMS7002M_OK);
}

/* Bandwidth --------------------------------------------------------------------------------------*/

int lms7002m_radio_set_bandwidth(struct lms7002m_radio *radio, bool tx, unsigned channel, uint32_t bandwidth_hz)
{
    enum lms7002m_channel saved;
    lime_Result result;
    int rc = lms_enter(radio);

    if (rc)
        return rc;
    if (channel >= LMS7002M_CHANNELS || bandwidth_hz == 0)
        return LMS7002M_ERR_INVAL;
    saved = lms7002m_set_active_channel_readback(radio->ctx, lms_mac(channel));
    if (tx) {
        result = lms7002m_set_tx_lpf(radio->ctx, bandwidth_hz);
    } else {
        /* The driver sets the PGA to 0 dB. */
        result = lms7002m_set_rx_lpf(radio->ctx, bandwidth_hz);
        lms_set_stage_gain(radio, channel, LMS7002M_GAIN_PGA, radio->pga_db[channel]);
    }
    lms7002m_set_active_channel(radio->ctx, saved);
    return lms_leave(radio, result == lime_Result_Success ? LMS7002M_OK : LMS7002M_ERR_RANGE);
}

/* Gains ------------------------------------------------------------------------------------------*/

/* RX gain distribution: LNA first (noise figure) with the PGA around 0 dB, then the PGA, then the
 * TIA. The LNA has 3 dB steps up to 24 dB and 1 dB ones above: the PGA fills them. */
static void lms_rx_gain_stages(int db, int *lna, int *tia, int *pga)
{
    db   = lms_clip(db, LMS7002M_RX_GAIN_MIN, LMS7002M_RX_GAIN_MAX);
    *tia = db > 49 ? 12 : 0;
    db  -= *tia;
    if (db <= 0)
        *lna = 0;
    else if (db < 24)
        *lna = db - db % 3;
    else
        *lna = db < 30 ? db : 30;
    *pga = db - *lna;
}

static int lms_set_gain(struct lms7002m_radio *radio, bool tx, unsigned channel, int db)
{
    int lna, tia, pga;

    if (tx)
        return lms_set_stage_gain(radio, channel, LMS7002M_GAIN_PAD, db);
    lms_rx_gain_stages(db, &lna, &tia, &pga);
    lms_set_stage_gain(radio, channel, LMS7002M_GAIN_LNA, lna);
    lms_set_stage_gain(radio, channel, LMS7002M_GAIN_TIA, tia);
    lms_set_stage_gain(radio, channel, LMS7002M_GAIN_PGA, pga);
    return LMS7002M_OK;
}

int lms7002m_radio_set_gain(struct lms7002m_radio *radio, bool tx, unsigned channel, int gain_db)
{
    int rc = lms_enter(radio);

    if (rc)
        return rc;
    if (channel >= LMS7002M_CHANNELS)
        return LMS7002M_ERR_INVAL;
    return lms_leave(radio, lms_set_gain(radio, tx, channel, gain_db));
}

static int lms_get_stage_gain(struct lms7002m_radio *radio, unsigned channel, enum lms7002m_gain_stage stage, int *db)
{
    enum lms7002m_channel mac = lms_mac(channel);

    switch (stage) {
    case LMS7002M_GAIN_LNA: *db = lms_db_int(lms7002m_get_rfelna_db(radio->ctx, mac)); break;
    case LMS7002M_GAIN_TIA: *db = lms_db_int(lms7002m_get_rfetia_db(radio->ctx, mac)); break;
    case LMS7002M_GAIN_PGA: *db = lms_db_int(lms7002m_get_rbbpga_db(radio->ctx, mac)); break;
    case LMS7002M_GAIN_PAD: *db = lms_db_int(lms7002m_get_trfpad_db(radio->ctx, mac)); break;
    default:                return LMS7002M_ERR_INVAL;
    }
    return LMS7002M_OK;
}

int lms7002m_radio_get_gain(struct lms7002m_radio *radio, bool tx, unsigned channel, int *gain_db)
{
    int lna, tia, pga;
    int rc = lms_enter(radio);

    if (rc)
        return rc;
    if (channel >= LMS7002M_CHANNELS || !gain_db)
        return LMS7002M_ERR_INVAL;
    if (tx)
        return lms_leave(radio, lms_get_stage_gain(radio, channel, LMS7002M_GAIN_PAD, gain_db));
    lms_get_stage_gain(radio, channel, LMS7002M_GAIN_LNA, &lna);
    lms_get_stage_gain(radio, channel, LMS7002M_GAIN_TIA, &tia);
    lms_get_stage_gain(radio, channel, LMS7002M_GAIN_PGA, &pga);
    *gain_db = lna + tia + pga;
    return lms_leave(radio, LMS7002M_OK);
}

int lms7002m_radio_set_stage_gain(struct lms7002m_radio *radio, unsigned channel, enum lms7002m_gain_stage stage, int gain_db)
{
    int rc = lms_enter(radio);

    if (rc)
        return rc;
    if (channel >= LMS7002M_CHANNELS)
        return LMS7002M_ERR_INVAL;
    return lms_leave(radio, lms_set_stage_gain(radio, channel, stage, gain_db));
}

int lms7002m_radio_get_stage_gain(struct lms7002m_radio *radio, unsigned channel, enum lms7002m_gain_stage stage, int *gain_db)
{
    int rc = lms_enter(radio);

    if (rc)
        return rc;
    if (channel >= LMS7002M_CHANNELS || !gain_db)
        return LMS7002M_ERR_INVAL;
    return lms_leave(radio, lms_get_stage_gain(radio, channel, stage, gain_db));
}

/* Calibration ------------------------------------------------------------------------------------*/

int lms7002m_radio_calibrate(struct lms7002m_radio *radio, bool tx, unsigned channel, uint32_t bandwidth_hz)
{
    struct lms7002m_context *ctx;
    enum lms7002m_channel saved;
    lime_Result result;
    int rc = lms_enter(radio);

    if (rc)
        return rc;
    if (channel >= LMS7002M_CHANNELS || bandwidth_hz == 0)
        return LMS7002M_ERR_INVAL;
    ctx    = radio->ctx;
    saved  = lms7002m_set_active_channel_readback(ctx, lms_mac(channel));
    result = tx ? lms7002m_calibrate_tx(ctx, bandwidth_hz, false) :
                  lms7002m_calibrate_rx(ctx, bandwidth_hz, false, false);
    lms7002m_spi_modify_csr(ctx, LMS7002M_MAC, saved);
    /* CGEN is back at its frequency, the data clock had changed. */
    lms_reset_interface(radio);
    return lms_leave(radio, result == lime_Result_Success ? LMS7002M_OK : LMS7002M_ERR_CALIBRATION);
}

/* Status -----------------------------------------------------------------------------------------*/

int lms7002m_radio_get_status(struct lms7002m_radio *radio, struct lms7002m_radio_status *status)
{
    lime_Result result;
    int rc = lms_enter(radio);

    if (rc)
        return rc;
    if (!status)
        return LMS7002M_ERR_INVAL;
    memset(status, 0, sizeof(*status));
    status->cgen_locked = lms7002m_get_cgen_locked(radio->ctx);
    status->rx_locked   = lms7002m_get_sx_locked(radio->ctx, false);
    status->tx_locked   = lms7002m_get_sx_locked(radio->ctx, true);
    result = lms7002m_get_temperature(radio->ctx, &status->temperature_mc);
    return lms_leave(radio, result == lime_Result_Success ? LMS7002M_OK : LMS7002M_ERR_CALIBRATION);
}

/* Interface Test ---------------------------------------------------------------------------------*/

int lms7002m_radio_set_rx_pattern(struct lms7002m_radio *radio, bool enable, uint16_t i, uint16_t q)
{
    struct lms7002m_context *ctx;
    enum lms7002m_channel saved;
    unsigned ch;
    int rc = lms_enter(radio);

    if (rc)
        return rc;
    ctx   = radio->ctx;
    saved = lms7002m_get_active_channel(ctx);
    for (ch = 0; ch < LMS7002M_CHANNELS; ch++) {
        lms7002m_set_active_channel(ctx, lms_mac(ch));
        if (enable) {
            /* Everything that changes the samples bypassed; DC registers: 16 bits, the 12 upper
             * ones on the interface, after an arithmetic that rounds down (measured: 0x5550 gives
             * 0x554): value in the middle of the 12-bit step. */
            if (!radio->pattern)
                radio->pattern_saved[ch] = lms7002m_spi_read(ctx, 0x040c);
            lms7002m_spi_modify(ctx, 0x040c, 8, 0, 0x1ff);
            lms7002m_spi_modify_csr(ctx, LMS7002M_TSGFC_RXTSP, 1);
            lms7002m_spi_modify_csr(ctx, LMS7002M_TSGMODE_RXTSP, 1);
            lms7002m_spi_modify_csr(ctx, LMS7002M_INSEL_RXTSP, 1);
            lms7002m_load_dc_reg_iq(ctx, false, (int16_t)(((i & 0xfff) << 4) | 8), (int16_t)(((q & 0xfff) << 4) | 8));
        } else if (radio->pattern) {
            lms7002m_spi_modify_csr(ctx, LMS7002M_INSEL_RXTSP, 0);
            lms7002m_spi_modify_csr(ctx, LMS7002M_TSGMODE_RXTSP, 0);
            lms7002m_spi_modify_csr(ctx, LMS7002M_TSGFC_RXTSP, 0);
            lms7002m_spi_write(ctx, 0x040c, radio->pattern_saved[ch]);
        }
    }
    radio->pattern = enable;
    lms7002m_set_active_channel(ctx, saved);
    return lms_leave(radio, LMS7002M_OK);
}

int lms7002m_radio_set_digital_loopback(struct lms7002m_radio *radio, bool enable)
{
    int rc = lms_enter(radio);

    if (rc)
        return rc;
    lms7002m_spi_modify_csr(radio->ctx, LMS7002M_RX_MUX, enable ? 1 : 0);
    lms_reset_interface(radio);
    return lms_leave(radio, LMS7002M_OK);
}

/* Registers --------------------------------------------------------------------------------------*/

int lms7002m_radio_read(struct lms7002m_radio *radio, unsigned channel, uint16_t addr, uint16_t *value)
{
    enum lms7002m_channel saved;
    int rc = lms_enter(radio);

    if (rc)
        return rc;
    if (channel >= LMS7002M_CHANNELS || addr > 0x7fff || !value)
        return LMS7002M_ERR_INVAL;
    if (addr < 0x0100) {
        *value = lms7002m_spi_read(radio->ctx, addr);
    } else {
        saved  = lms7002m_set_active_channel_readback(radio->ctx, lms_mac(channel));
        *value = lms7002m_spi_read(radio->ctx, addr);
        lms7002m_set_active_channel(radio->ctx, saved);
    }
    return lms_leave(radio, LMS7002M_OK);
}

int lms7002m_radio_write(struct lms7002m_radio *radio, unsigned channel, uint16_t addr, uint16_t value)
{
    enum lms7002m_channel saved;
    int rc = lms_enter(radio);

    if (rc)
        return rc;
    if (channel >= LMS7002M_CHANNELS || addr > 0x7fff)
        return LMS7002M_ERR_INVAL;
    if (addr < 0x0100) {
        lms7002m_spi_write(radio->ctx, addr, value);
    } else {
        saved = lms7002m_set_active_channel_readback(radio->ctx, lms_mac(channel));
        lms7002m_spi_write(radio->ctx, addr, value);
        lms7002m_set_active_channel(radio->ctx, saved);
    }
    return lms_leave(radio, LMS7002M_OK);
}

int lms7002m_radio_save(struct lms7002m_radio *radio, const char *path)
{
    static const char sections[LMS7002M_CHANNELS] = {'a', 'b'};
    uint16_t saved;
    unsigned ch;
    size_t i;
    FILE *f;
    int rc = lms_enter(radio);

    if (rc)
        return rc;
    if (!path)
        return LMS7002M_ERR_INVAL;
    if (!(f = fopen(path, "w")))
        return LMS7002M_ERR_FILE;
    fprintf(f, "[file_info]\ntype=lms7002m_minimal_config\nversion=1\n");
    saved = lms7002m_spi_read(radio->ctx, 0x0020);
    for (ch = 0; ch < LMS7002M_CHANNELS; ch++) {
        fprintf(f, "[lms7002_registers_%c]\n", sections[ch]);
        lms7002m_spi_write(radio->ctx, 0x0020, (uint16_t)((saved & ~3u) | lms_mac(ch)));
        if (ch == 0)
            fprintf(f, "0x0020=0x%04X\n", (saved & ~3u) | LMS7002M_CHANNEL_A);
        for (i = 0; i < ARRAY_SIZE(lms7002m_defaults); i++) {
            uint16_t addr = lms7002m_defaults[i].addr;
            if (ch == 0 || addr >= 0x0100)
                fprintf(f, "0x%04X=0x%04X\n", addr, lms7002m_spi_read(radio->ctx, addr));
        }
    }
    lms7002m_spi_write(radio->ctx, 0x0020, saved);
    fprintf(f, "[reference_clocks]\nsxt_ref_clk_mhz=%g\nsxr_ref_clk_mhz=%g\n",
        radio->config.ref_clk_hz/1e6, radio->config.ref_clk_hz/1e6);
    rc = ferror(f) ? LMS7002M_ERR_FILE : LMS7002M_OK;
    if (fclose(f) != 0)
        rc = LMS7002M_ERR_FILE;
    return lms_leave(radio, rc);
}

struct lms_file {
    struct lms7002m_reg regs[LMS7002M_CHANNELS][1024];
    size_t              nregs[LMS7002M_CHANNELS];
    uint16_t            reg_0x0020;
    bool                is_config;
};

/* Whole file checked before the first write: the chip is not left with half a configuration. */
static int lms_parse_file(FILE *f, struct lms_file *file)
{
    char line[256];
    int section = -1;

    memset(file, 0, sizeof(*file));
    file->reg_0x0020 = 0xfffd;
    while (fgets(line, sizeof(line), f)) {
        unsigned addr, value;

        line[strcspn(line, "\r\n")] = 0;
        if (line[0] == '[') {
            section = !strcmp(line, "[lms7002_registers_a]") ? 0 :
                      !strcmp(line, "[lms7002_registers_b]") ? 1 : -1;
            continue;
        }
        if (!strcmp(line, "type=lms7002m_minimal_config"))
            file->is_config = true;
        if (section < 0 || line[0] == 0 || line[0] == ';' || line[0] == '#')
            continue;
        if (sscanf(line, "0x%x=0x%x", &addr, &value) != 2 || addr > 0x7fff || value > 0xffff ||
            file->nregs[section] >= ARRAY_SIZE(file->regs[0]))
            return LMS7002M_ERR_FILE;
        if (addr == 0x0020) {
            if (section == 0)
                file->reg_0x0020 = (uint16_t)value;
            continue;
        }
        file->regs[section][file->nregs[section]].addr    = (uint16_t)addr;
        file->regs[section][file->nregs[section]++].value = (uint16_t)value;
    }
    return file->is_config && file->nregs[0] && !ferror(f) ? LMS7002M_OK : LMS7002M_ERR_FILE;
}

int lms7002m_radio_load(struct lms7002m_radio *radio, const char *path)
{
    static const enum lms7002m_vco_type sx[LMS7002M_CHANNELS] = {LMS7002M_VCO_SXR, LMS7002M_VCO_SXT};
    struct lms7002m_context *ctx;
    struct lms_file *file;
    unsigned ch;
    size_t i;
    FILE *f;
    int rc = lms_enter(radio);

    if (rc)
        return rc;
    if (!path)
        return LMS7002M_ERR_INVAL;
    if (!(f = fopen(path, "r")))
        return LMS7002M_ERR_FILE;
    if (!(file = malloc(sizeof(*file)))) {
        fclose(f);
        return LMS7002M_ERR_NOMEM;
    }
    rc = lms_parse_file(f, file);
    fclose(f);
    if (rc) {
        free(file);
        return rc;
    }

    ctx = radio->ctx;
    for (ch = 0; ch < LMS7002M_CHANNELS; ch++) {
        lms7002m_spi_write(ctx, 0x0020, (uint16_t)(0xfffc | lms_mac(ch)));
        for (i = 0; i < file->nregs[ch]; i++) {
            uint16_t addr = file->regs[ch][i].addr, value = file->regs[ch][i].value;
            /* Analog DC corrections: loaded on the rising edge of bit 15. */
            if (addr >= 0x05c3 && addr <= 0x05ca) {
                lms7002m_spi_write(ctx, addr, value & 0x3fff);
                value |= 0x8000;
            }
            lms7002m_spi_write(ctx, addr, value);
        }
    }
    lms7002m_spi_write(ctx, 0x0020, (uint16_t)((file->reg_0x0020 & ~3u) | LMS7002M_CHANNEL_A));
    free(file);

    /* VCO tuning of the file not valid on another chip or at another temperature. */
    if (!lms7002m_spi_read_csr(ctx, LMS7002M_PD_VCO_CGEN) &&
        lms7002m_tune_vco(ctx, LMS7002M_VCO_CGEN) != lime_Result_Success)
        rc = LMS7002M_ERR_LOCK;
    for (ch = 0; ch < LMS7002M_CHANNELS; ch++) {
        bool off;
        lms7002m_set_active_channel(ctx, lms_mac(ch));
        off = lms7002m_spi_read_csr(ctx, LMS7002M_PD_VCO);
        if (!off && lms7002m_tune_vco(ctx, sx[ch]) != lime_Result_Success)
            rc = LMS7002M_ERR_LOCK;
    }
    lms7002m_set_active_channel(ctx, LMS7002M_CHANNEL_A);
    for (ch = 0; ch < LMS7002M_CHANNELS; ch++)
        lms_get_stage_gain(radio, ch, LMS7002M_GAIN_PGA, &radio->pga_db[ch]);
    lms_reset_interface(radio);
    return lms_leave(radio, rc);
}
