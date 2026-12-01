/*
 * TX chain control: LMX2582 synth, CC2595 PA, QPL9547 LNA, interlocks.
 *
 * PA_EN is high only while all of these hold:
 *   - USB is configured (500 mA budget granted),
 *   - TX is requested: by the host (re-armed within TXCTL_ARM_TIMEOUT_MS)
 *     or by the demo button,
 *   - the synth reports lock,
 *   - nRF die temperature is below the hard limit, and inside the 50 %
 *     duty window when the soft limit is active,
 *   - no latched fault (overcurrent, undervoltage, power-good, lock).
 * Every shutdown path drops PA_EN first, then SYN_CE.
 */
#ifndef TXCTL_H_
#define TXCTL_H_

#include <stdbool.h>
#include <stdint.h>

#define TXCTL_ARM_TIMEOUT_MS   5000
#define TXCTL_DEFAULT_FREQ_HZ  2423600000ULL
#define TXCTL_FREQ_MIN_HZ      2400000000ULL
#define TXCTL_FREQ_MAX_HZ      2483500000ULL
/*
 * OUTA_POW for 0 dBm at the CC2595 input (its Pout = +20 dBm test point).
 * Path: RFoutAP (R41 50R pull-up, OUTAM terminated) -> C71 -> 3.0 dB pi pad
 * (R29 300R / R30 17.8R / R31 300R) -> PA_IN, so OUTAP needs about +3 dBm.
 * SNAS680E Fig 6-13 (50R pull-up, 5.4 GHz) plus ~0.9 dB at 2.42 GHz
 * (Fig 6-12), estimated power at the PA input:
 *   code 4: -1.1 dBm   5: -0.5 dBm   6: +0.2 dBm   7: +0.7 dBm   8: +1.3 dBm
 * Read off typical curves (about +/-1.5 dB) and assuming a 50R PA input:
 * trim on the bench. Maximum output (~+10 dBm, code 28-30) gives about
 * +7 dBm at PA_IN, below the CC2595 +10 dBm absolute maximum.
 */
#define TXCTL_DEFAULT_OUTA_POW 6U

enum txctl_thermal {
	TXCTL_THERMAL_OK,
	TXCTL_THERMAL_SOFT,   /* >= 60 C: 50 % duty, release < 55 C */
	TXCTL_THERMAL_HARD,   /* >= 68 C: everything off, release < 55 C */
	TXCTL_THERMAL_UNKNOWN,
};

enum txctl_fault {
	TXCTL_FAULT_NONE,
	TXCTL_FAULT_NO_LOCK,
	TXCTL_FAULT_OVERCURRENT,
	TXCTL_FAULT_UNDERVOLTAGE,
	TXCTL_FAULT_POWER_GOOD,
	TXCTL_FAULT_MONITOR,     /* INA219 not responding */
	TXCTL_FAULT_SYNTH,       /* SPI / GPIO error */
};

struct txctl_status {
	bool usb_configured;
	bool host_on;
	bool demo;
	bool synth_on;
	bool locked;
	bool pa_on;
	bool lna_on;
	bool power_monitor;      /* INA219s present on this board */
	uint32_t arm_left_ms;
	enum txctl_thermal thermal;
	int32_t temp_c_x100;
	uint8_t duty_pct;
	enum txctl_fault fault;
	uint64_t freq_hz;
	uint8_t outa_pow;
	int32_t i5v_ma;
	int32_t v3v3_mv;
};

int txctl_init(void);

void txctl_set_usb_configured(bool configured);

/** Host TX request. @p on = true also arms the watchdog and clears a
 *  latched fault. */
void txctl_request(bool on);

/** Host keep-alive: restarts the TXCTL_ARM_TIMEOUT_MS window. */
void txctl_arm(void);

int txctl_set_freq(uint64_t hz);
int txctl_set_outa_pow(uint8_t pow);

void txctl_get_status(struct txctl_status *st);

const char *txctl_thermal_str(enum txctl_thermal t);
const char *txctl_fault_str(enum txctl_fault f);

#endif /* TXCTL_H_ */
