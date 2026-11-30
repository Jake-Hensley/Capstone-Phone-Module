/*
 * TI LMX2582 synthesizer: write-only SPI, MUXOUT as lock detect.
 * Output A only, through the channel divider (/2), CW.
 */
#ifndef LMX2582_H_
#define LMX2582_H_

#include <stdbool.h>
#include <stdint.h>

/* Output A range with the channel divider fixed at /2 (VCO 3550-7100 MHz). */
#define LMX2582_FOUT_MIN_HZ  1775000000ULL
#define LMX2582_FOUT_MAX_HZ  3550000000ULL

/* OUTA_POW: 0-31 linear, 48-63 extra boost; 32-47 are not valid. */
#define LMX2582_OUTA_POW_MAX 63U

struct lmx2582_pll {
	uint16_t n;      /* PLL_N, 12 bits */
	uint32_t num;    /* PLL_NUM */
	uint32_t den;    /* PLL_DEN */
	uint8_t mash;    /* MASH_ORDER: 0 = integer, 2 = second order */
};

typedef void (*lmx2582_lock_lost_cb_t)(void);

/**
 * Configure CE (low), the lock input and the SPI bus. Leaves the synth off.
 * @p cb runs in ISR context on a lock-detect falling edge.
 */
int lmx2582_init(lmx2582_lock_lost_cb_t cb);

/** Compute N/NUM/DEN for an output-A frequency. */
int lmx2582_calc(uint64_t fout_hz, struct lmx2582_pll *pll);

/** CE high, reset, program all registers, calibrate and wait for lock. */
int lmx2582_power_on(uint64_t fout_hz, uint8_t outa_pow);

/** CE low (lowest current; the register contents are lost). */
void lmx2582_power_off(void);

/** Retune while powered: N, NUM, DEN, then FCAL. Waits for lock. */
int lmx2582_set_freq(uint64_t fout_hz);

/** Recalibrate at the current frequency and wait for lock. */
int lmx2582_recalibrate(void);

/** Change the output A power code while powered (no recalibration). */
int lmx2582_set_outa_pow(uint8_t outa_pow);

bool lmx2582_is_powered(void);
bool lmx2582_is_locked(void);

#endif /* LMX2582_H_ */
