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
/* PA input must stay <= 0 dBm. Start low; raise after bench measurement. */
#define TXCTL_DEFAULT_OUTA_POW 0U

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
