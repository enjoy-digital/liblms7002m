# liblms7002m

C library to control a Lime Microsystems LMS7002M (2T2R, 30 MHz to 3.8 GHz) from any host or CPU
that can do SPI transfers: no dependency on a board, an FPGA design or a framework.

It is the embedded driver of [LimeSuiteNG](https://github.com/myriadrf/LimeSuiteNG) (PLLs, filters,
calibrations: `upstream/`, not modified) with a layer that brings up and controls the complete radio
(`include/lms7002m/lms7002m_radio.h`):

| | |
|---|---|
| Bring-up | Identification, SPI test, default registers, registers of the board |
| Interface | LimeLight TRXIQ DDR, samples received on port 1 or port 2, up to 61.44 MSPS 2T2R |
| RF | LOs, antennas, filters, overall gain or gain of each stage |
| Calibration | DC offset and IQ imbalance, RX and TX |
| Interface test | Constant RX pattern, digital loopback |
| Registers | Direct accesses, LimeSuite register files (INI) |

## Use

```c
static int spi(const uint32_t *mosi, uint32_t *miso, uint32_t count, void *data);

struct lms7002m_radio_config config = {
    .spi        = spi,
    .ref_clk_hz = 26000000,
    .rx_port    = 1,
    .regs       = board_regs, /* LDOs, bias, pads of the board. */
    .nregs      = nregs,
};
struct lms7002m_radio *radio;

lms7002m_radio_create(&radio, &config);
/* Supplies on, reference clock running, RESET released. */
lms7002m_radio_init(radio);
lms7002m_radio_set_sample_rate(radio, 30720000);
lms7002m_radio_set_frequency(radio, false, 2450000000ULL);
lms7002m_radio_set_antenna(radio, false, 0, LMS7002M_RX_LNAW);
lms7002m_radio_set_bandwidth(radio, false, 0, 20000000);
lms7002m_radio_set_gain(radio, false, 0, 40);
lms7002m_radio_calibrate(radio, false, 0, 20000000);
```

Every function returns `LMS7002M_OK` or a negative `enum lms7002m_error`; an SPI transfer that fails
anywhere in a sequence is reported by the call.

Differences with LimeSuiteNG worth knowing:

- **Ports:** the embedded driver only selects the RX clock of port 2 (LimeSDR boards).
  `lms7002m_radio_set_sample_rate()` puts back the clocks of the configured port.
- **Resets:** the output divider of CGEN is stopped during the resets of the interface. Released with
  the clocks running, a transmitter could start with a wrong IQ alignment (image at -5 dBc).
- **Calibration:** the TX calibration needs enough signal on the internal loopback. It fails above
  3 GHz with the TX attenuated; the previous corrections are kept.
- **Rates:** RX and TX use the same rate and oversampling (the highest one).
- **Gains:** the RX gain is the sum of the three stages in dB; it is kept when the bandwidth changes.

## Build and test

```sh
make                # build/liblms7002m.a
make test           # Tests on a simulated chip.
make test-sanitize  # ... with the address and undefined behavior sanitizers.
```

The simulated chip (`tests/sim.c`) has the registers of the two channels, the lock comparators of the
PLLs and a receiver with an imbalance to calibrate. `tests/data` has register files of a Fairwaves
XTRX. On hardware, the library is used by LiteX-SDR on a Fairwaves XTRX Pro: 1 to 61.44 MSPS, 2T2R,
100 MHz to 3.8 GHz.

## Update of the embedded driver

Copy `embedded/include` and `embedded/lms7002m` of LimeSuiteNG over `upstream/`, run
`./tools/gen_defaults.py <LimeSuiteNG checkout>`, change the commit in `NOTICE`, run the tests.

## License

BSD 2-Clause, and Apache 2.0 for `upstream/`: see `NOTICE`.
