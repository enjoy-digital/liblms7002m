/* SPDX-License-Identifier: BSD-2-Clause
 *
 * LMS7002M radio: complete bring-up and control of an LMS7002M on top of the embedded driver of
 * LimeSuiteNG (upstream/): chip initialization, LimeLight ports, sample rate, LOs, antennas,
 * gains, filters, calibrations, interface test patterns, register dumps.
 *
 * - No dependency on a board or a framework: the board gives an SPI transfer function (and, if
 *   wanted, a log function). Supplies, reference clock and the RESET pin are the board's.
 * - 2T2R, common RX/TX sample rate, 100 kSPS to 61.44 MSPS, LimeLight in TRXIQ DDR mode:
 *   A.I, A.Q, B.I, B.Q on the edges of two clock cycles, IQSEL low for A and high for B.
 * - Channels are 0 (A) and 1 (B).
 * - Not thread safe: one caller at a time per radio.
 *
 * Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
 */

#ifndef LMS7002M_RADIO_H
#define LMS7002M_RADIO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "limesuiteng/embedded/lms7002m/lms7002m.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Errors -----------------------------------------------------------------------------------------*/

enum lms7002m_error {
    LMS7002M_OK              =  0,
    LMS7002M_ERR_INVAL       = -1, /* Invalid argument.                                      */
    LMS7002M_ERR_RANGE       = -2, /* Value out of the range of the chip.                    */
    LMS7002M_ERR_IO          = -3, /* SPI transfer failed (reported by the board function).  */
    LMS7002M_ERR_NO_CHIP     = -4, /* No LMS7002M answers on the SPI.                        */
    LMS7002M_ERR_LOCK        = -5, /* A PLL did not lock.                                    */
    LMS7002M_ERR_CALIBRATION = -6, /* Calibration failed, previous corrections kept.         */
    LMS7002M_ERR_FILE        = -7, /* Register file that cannot be read, written or parsed.  */
    LMS7002M_ERR_NOMEM       = -8,
};

const char *lms7002m_strerror(int error);

/* Ranges -----------------------------------------------------------------------------------------*/

#define LMS7002M_CHANNELS         2
#define LMS7002M_LO_MIN           30000000ULL
#define LMS7002M_LO_MAX           3800000000ULL
#define LMS7002M_RATE_MIN         100000U
#define LMS7002M_RATE_MAX         61440000U
#define LMS7002M_RX_BANDWIDTH_MIN 1500000U /* 4 MHz with the lowest TIA gain (see gains).   */
#define LMS7002M_RX_BANDWIDTH_MAX 160000000U
#define LMS7002M_TX_BANDWIDTH_MIN 5000000U
#define LMS7002M_TX_BANDWIDTH_MAX 160000000U
#define LMS7002M_RX_GAIN_MIN      (-12)    /* dB, LNA + TIA + PGA.                          */
#define LMS7002M_RX_GAIN_MAX      61
#define LMS7002M_TX_GAIN_MIN      0        /* dB, PAD.                                      */
#define LMS7002M_TX_GAIN_MAX      52

/* Radio ------------------------------------------------------------------------------------------*/

struct lms7002m_reg {
    uint16_t addr;
    uint16_t value;
};

struct lms7002m_radio_config {
    /* SPI: count 32-bit transfers (bit 31: write, 30-16: address, 15-0: data), the data read in
     * the 16 lower bits of miso (NULL: not wanted), in one chip select assertion or one per
     * transfer. Returns 0, or another value on error. */
    lms7002m_spi16_transact_hook spi;
    void                        *spi_data;
    lms7002m_log_hook            log;      /* Messages of the driver (lime_LogLevel), or NULL. */
    void                        *log_data;

    uint32_t ref_clk_hz;                   /* Reference clock (PLLs).                          */
    unsigned rx_port;                      /* LimeLight port of the RX samples: 1 or 2, the TX
                                            * samples use the other one.                        */
    /* Registers of the board, written after the defaults on both channels (LDOs, bias, pads...).
     * 0x0020, 0x0023, 0x002a and 0x002b are refused: they are set from rx_port and the rate. */
    const struct lms7002m_reg *regs;
    size_t                     nregs;
};

struct lms7002m_radio;

/* No access to the chip: lms7002m_radio_init() brings it up. */
int  lms7002m_radio_create(struct lms7002m_radio **radio, const struct lms7002m_radio_config *config);
void lms7002m_radio_destroy(struct lms7002m_radio *radio);

/* Context of the embedded driver (upstream/), for what this interface does not cover. */
struct lms7002m_context *lms7002m_radio_context(struct lms7002m_radio *radio);

struct lms7002m_chip_id {
    uint8_t version;  /* 7 for the LMS7002M. */
    uint8_t revision;
    uint8_t mask;
};

/* Identification and SPI write/read test (register restored): the chip has to be out of reset.
 * LMS7002M_ERR_NO_CHIP without a chip or with unreliable SPI transfers. */
int lms7002m_radio_probe(struct lms7002m_radio *radio, struct lms7002m_chip_id *id);

/* Initialization after a reset of the chip: probe, default and board registers, LimeLight ports,
 * both channels enabled with the lowest gains. The rate and LO frequencies have to be set next:
 * there is no data clock before lms7002m_radio_set_sample_rate(). */
int lms7002m_radio_init(struct lms7002m_radio *radio);

/* Receiver and/or transmitter of a channel on/off. */
int lms7002m_radio_enable(struct lms7002m_radio *radio, bool tx, unsigned channel, bool enable);

/* Sample Rate ------------------------------------------------------------------------------------*/

struct lms7002m_rate_plan {
    uint32_t rate;         /* Sample rate (SPS).                                             */
    uint32_t cgen_hz;      /* Clock generator.                                               */
    uint32_t adc_hz;       /* ADC/DAC rate.                                                  */
    uint32_t data_clk_hz;  /* LimeLight data clock (MCLK/FCLK): 2 x rate.                    */
    unsigned oversampling; /* ADC/DAC rate / sample rate: 2, 4, 8, 16 or 32.                 */
    uint8_t  hb;           /* HBD_OVR_RXTSP/HBI_OVR_TXTSP.                                   */
};

/* Clocks for a rate (the highest oversampling). No access to the chip. */
int lms7002m_plan_rate(uint32_t rate, struct lms7002m_rate_plan *plan);

/* Sets the rate (RX and TX). The data clock of the FPGA changes: the caller resynchronizes its side,
 * then calls lms7002m_radio_reset_interface(). */
int lms7002m_radio_set_sample_rate(struct lms7002m_radio *radio, uint32_t rate);
int lms7002m_radio_get_sample_rate(struct lms7002m_radio *radio, uint32_t *rate);
/* LimeLight FIFOs and logic reset, when the clocks of the two sides are running. */
int lms7002m_radio_reset_interface(struct lms7002m_radio *radio);

/* RF ---------------------------------------------------------------------------------------------*/

enum lms7002m_antenna {
    LMS7002M_RX_LNAH = LMS7002M_PATH_RFE_LNAH, /* RX, above about 1.5 GHz.  */
    LMS7002M_RX_LNAL = LMS7002M_PATH_RFE_LNAL, /* RX, below about 1.5 GHz.  */
    LMS7002M_RX_LNAW = LMS7002M_PATH_RFE_LNAW, /* RX, wideband.             */
    LMS7002M_RX_LB1  = LMS7002M_PATH_RFE_LB1,  /* RX, loopback of TX band 1. */
    LMS7002M_RX_LB2  = LMS7002M_PATH_RFE_LB2,  /* RX, loopback of TX band 2. */
    LMS7002M_TX_BAND1 = 1,
    LMS7002M_TX_BAND2 = 2,
};

/* LO, common to the two channels. */
int lms7002m_radio_set_frequency(struct lms7002m_radio *radio, bool tx, uint64_t freq_hz);
int lms7002m_radio_get_frequency(struct lms7002m_radio *radio, bool tx, uint64_t *freq_hz);

/* RF port of the chip (the RF switches of the board are the board's). */
int lms7002m_radio_set_antenna(struct lms7002m_radio *radio, bool tx, unsigned channel, enum lms7002m_antenna antenna);
const char *lms7002m_antenna_name(bool tx, enum lms7002m_antenna antenna);
int         lms7002m_antenna_from_name(bool tx, const char *name, enum lms7002m_antenna *antenna);

/* Analog filter, RF bandwidth (twice the baseband one), clipped to the range of the filters; there
 * is no TX setting between 33 and 56 MHz (56 MHz is used). */
int lms7002m_radio_set_bandwidth(struct lms7002m_radio *radio, bool tx, unsigned channel, uint32_t bandwidth_hz);

/* Gain in dB, clipped to the range. RX: distributed over the LNA, then the PGA, then the TIA.
 * TX: PAD. */
int lms7002m_radio_set_gain(struct lms7002m_radio *radio, bool tx, unsigned channel, int gain_db);
int lms7002m_radio_get_gain(struct lms7002m_radio *radio, bool tx, unsigned channel, int *gain_db);

enum lms7002m_gain_stage {
    LMS7002M_GAIN_LNA, /* RX: 0..30 dB.             */
    LMS7002M_GAIN_TIA, /* RX: 0, 9 or 12 dB.        */
    LMS7002M_GAIN_PGA, /* RX: -12..19 dB.           */
    LMS7002M_GAIN_PAD, /* TX: 0..52 dB.             */
};
int lms7002m_radio_set_stage_gain(struct lms7002m_radio *radio, unsigned channel, enum lms7002m_gain_stage stage, int gain_db);
int lms7002m_radio_get_stage_gain(struct lms7002m_radio *radio, unsigned channel, enum lms7002m_gain_stage stage, int *gain_db);

/* DC offset and IQ imbalance calibration of a channel, at the current LO, gain and antenna: the
 * samples are not usable meanwhile and the rate changes for its duration. Uses the internal
 * loopback between the transmitter and the receiver; the TX output is not muted. */
int lms7002m_radio_calibrate(struct lms7002m_radio *radio, bool tx, unsigned channel, uint32_t bandwidth_hz);

/* Status -----------------------------------------------------------------------------------------*/

struct lms7002m_radio_status {
    bool    cgen_locked;
    bool    rx_locked;
    bool    tx_locked;
    int32_t temperature_mc; /* Millidegrees Celsius. */
};
int lms7002m_radio_get_status(struct lms7002m_radio *radio, struct lms7002m_radio_status *status);

/* Interface Test ---------------------------------------------------------------------------------*/

/* RX samples replaced by constants (12-bit, same on the RX samples of the FPGA), to check the LMS to
 * FPGA direction: with i = ~q every data line toggles on each edge. */
int lms7002m_radio_set_rx_pattern(struct lms7002m_radio *radio, bool enable, uint16_t i, uint16_t q);
/* LimeLight loopback: TX samples of the FPGA back on its RX samples, to check the FPGA to LMS
 * direction once the other one is known to be good. */
int lms7002m_radio_set_digital_loopback(struct lms7002m_radio *radio, bool enable);

/* Registers --------------------------------------------------------------------------------------*/

/* Channel: 0 or 1 for the registers that each channel has (from 0x0100), any for the others. */
int lms7002m_radio_read(struct lms7002m_radio *radio, unsigned channel, uint16_t addr, uint16_t *value);
int lms7002m_radio_write(struct lms7002m_radio *radio, unsigned channel, uint16_t addr, uint16_t value);

/* Register files of LimeSuite/LimeSuiteNG (INI, lms7002m_minimal_config). Loading replaces the
 * whole configuration (rate, LOs, gains, ports...) and locks the PLLs of the file again. */
int lms7002m_radio_save(struct lms7002m_radio *radio, const char *path);
int lms7002m_radio_load(struct lms7002m_radio *radio, const char *path);

#ifdef __cplusplus
}
#endif

#endif /* LMS7002M_RADIO_H */
