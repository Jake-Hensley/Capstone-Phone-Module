/*
 * TI LMX2582 driver (datasheet SNAS680E).
 *
 * Signal path: OSCin -> (doubler OSC_2X = 1, Pre-R = 1, MULT bypass,
 * Post-R = 1) -> PFD at 2 * fOSC -> N divider (PLL_N_PRE = 2) -> VCO ->
 * channel divider SEG1 = /2 -> output A. Output B and the VCO-direct
 * output A buffer are powered down.
 *
 *   fVCO = fPD * 2 * (PLL_N + NUM / DEN),  fOUT = fVCO / 2
 *
 * With the 26 MHz TCXO (fPD = 52 MHz) and fOUT = 2423.6 MHz:
 * fVCO = 4847.2 MHz, PLL_N = 46, NUM / DEN = 79 / 130 (exact),
 * third-order MASH.
 *
 * The board loop filter (C66 820p, R38 150R, C67 68n, R39 22R, C68 DNP,
 * R40 0R, C69 3.3n) is designed for fPD = 52 MHz and Icp = 7.27 mA:
 * about 60 kHz bandwidth, 62 deg phase margin
 * (BEACON_PhoneModule docs/lmx2582_loop_filter.md). Changing OSC_2X or
 * the charge-pump current below changes the loop dynamics.
 *
 * SPI frame (7.5): 24 bits, MSB first, mode 0. Bit 23 = R/W (0 = write),
 * bits 22:16 = address, bits 15:0 = data. Latched on CSB rising edge.
 */

#include <errno.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/sys/util.h>
#include <zephyr/logging/log.h>

#include "lmx2582.h"

LOG_MODULE_REGISTER(lmx2582, LOG_LEVEL_INF);

#define SYNTH_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(ti_lmx2582)

BUILD_ASSERT(DT_NODE_EXISTS(SYNTH_NODE), "no okay ti,lmx2582 node in devicetree");

static const struct spi_dt_spec spi = SPI_DT_SPEC_GET(
	SYNTH_NODE, SPI_OP_MODE_CONTROLLER | SPI_TRANSFER_MSB | SPI_WORD_SET(8));
static const struct gpio_dt_spec ce = GPIO_DT_SPEC_GET(SYNTH_NODE, ce_gpios);
static const struct gpio_dt_spec lock = GPIO_DT_SPEC_GET(SYNTH_NODE, lock_gpios);

#define REF_HZ ((uint32_t)DT_PROP(SYNTH_NODE, ref_freq_hz))

/* Reference doubler on, rest of the input path bypassed: fPD = 2 * fOSC.
 * Doubler input 5-200 MHz, output 10-400 MHz (Table 7-1); needs a ~50 %
 * duty-cycle reference, otherwise expect spurs at fOSC offset. */
#define OSC_2X 1U
#define PFD_HZ (REF_HZ * (OSC_2X + 1U))
BUILD_ASSERT(REF_HZ >= 5000000U && REF_HZ <= 200000000U,
	     "OSC_2X input range is 5-200 MHz");
BUILD_ASSERT(PFD_HZ >= 10000000U && PFD_HZ <= 100000000U,
	     "R0 FCAL_HPFD_ADJ/FCAL_LPFD_ADJ below assume 10 MHz <= fPD <= 100 MHz");

/* Timing */
#define CE_SETTLE_MS      10   /* supplies and TCXO after CE high */
#define LOCK_TIMEOUT_US   20000
#define LOCK_POLL_US      100
/* The datasheet does not say whether the Vtune lock detect (LD_TYPE = 1)
 * stays low while FCAL runs. If Vtune sits inside its "locked" window
 * during calibration, MUXOUT could read high before the VCO is on
 * frequency. So ignore MUXOUT for longer than a typical calibration
 * (590 us with default settings, section 8.1.8), then require it high on
 * several consecutive polls. The loop itself settles in ~55 us after
 * calibration. Tighten once the real calibration time is measured. */
#define LOCK_MIN_WAIT_US  1000
#define LOCK_STABLE_POLLS 5

/* Table 7-2: minimum N for third-order MASH. */
#define MASH_FRAC         3U
#define N_MIN_MASH3       18U
#define N_MIN_INTEGER     9U
#define N_MAX             4095U

/* ---------------------------------------------------------------------
 * Register values. Fixed bits are the Figure 7-5 register map defaults.
 * --------------------------------------------------------------------- */

/* R0: LD_EN(13) | 1(9) | FCAL_HPFD_ADJ(8:7)=0 | FCAL_LPFD_ADJ(6:5)=0 |
 *     ACAL_EN(4) | FCAL_EN(3) | MUXOUT_SEL(2)=lock detect | RESET(1) */
#define R0_BASE           0x2214U   /* LD_EN, ACAL_EN, MUXOUT_SEL = 1 */
#define R0_FCAL_EN        BIT(3)
#define R0_RESET          BIT(1)

/* R1: CAL_CLK_DIV(2:0). Cal clock = fOSC / 2^div, below but close to
 * 200 MHz. 26 MHz -> div 0. */
#define R1_VAL            (0x0808U | 0U)
BUILD_ASSERT(REF_HZ <= 200000000U, "CAL_CLK_DIV = 0 needs fOSC <= 200 MHz");

/* R4: ACAL_CMP_DLY(15:8) = 25 (default). Needs 2 * 25 * Tcal > 200 ns;
 * at 26 MHz that is 1.9 us. */
#define R4_VAL            0x1943U

/* R9: OSC_2X(11), REF_EN(9) = 1. */
#define R9_VAL            (0x0302U | (OSC_2X << 11))
/* R10: MULT(11:7) = 1 (bypass). */
#define R10_VAL           0x10D8U
/* R11: PLL_R(11:4) = 1. */
#define R11_VAL           0x0018U
/* R12: PLL_R_PRE(11:0) = 1. */
#define R12_VAL           0x7001U
/* R13: CP_EN(14) = 1, PFD_CTL(1:0) = 0 (dual PFD). */
#define R13_VAL           0x4000U

/*
 * R14: CP_IDN(11:7), CP_IUP(6:2), CP_ICOARSE(1:0).
 * Bit weights: 4 = 1.25 mA, 3 = 2.5 mA, 2 = 0.625 mA, 1 = 0.312 mA,
 * 0 = 0.156 mA. IDN must equal IUP. ICOARSE 0 or 2 is recommended for
 * lock-detect accuracy over temperature.
 *
 * Matches the board loop filter: code 31 (4.844 mA) x 1.5 (ICOARSE = 2)
 * = 7.27 mA. At fPD = 52 MHz that gives ~60 kHz / 62 deg. The old
 * setting (code 6, x1 = 0.937 mA at fPD = 26 MHz) gave ~8 kHz / 26 deg.
 * If OSC_2X has to be turned off (doubler spurs), use ICOARSE = 3
 * (12.1 mA): ~51 kHz / 61 deg, though TI advises against 3 for
 * lock-detect accuracy.
 */
#define CP_CODE           31U
#define CP_ICOARSE        2U
#define R14_VAL           ((CP_CODE << 7) | (CP_CODE << 2) | CP_ICOARSE)

#define R19_VAL           0x0965U   /* VCO_IDAC = 300 */
#define R20_VAL           0x012CU   /* ACAL_VCO_IDAC_STRT = 300 */
#define R22_VAL           0x2300U   /* VCO_CAPCTRL = 0 (not overridden) */
#define R23_VAL           0x8842U   /* VCO_SEL = 1, no force */
#define R24_VAL           0x0509U
#define R25_VAL           0x0000U
#define R28_VAL           0x2924U
#define R29_VAL           0x0084U
/* R30: MASH_DITHER(10) = 0, VTUNE_ADJ(7:6) = 0 for fVCO < 6500 MHz. */
#define R30_VAL           0x0034U
#define R30_VTUNE_ADJ_HI  (3U << 6)
#define VTUNE_ADJ_FVCO_HZ 6500000000ULL

/* R31: VCO_DISTB_PD(10) = 1, VCO_DISTA_PD(9) = 1 (output A is fed from
 * the channel divider, not the VCO), CHDIV_DIST_PD(7) = 0. */
#define R31_VAL           0x0601U
#define R32_VAL           0x210AU
#define R33_VAL           0x2A0AU
/* R34: CHDIV_EN(5) = 1. */
#define R34_VAL           0xC3EAU
/* R35: CHDIV_SEG2(12:9) = 1, SEG3_EN(8) = 0, SEG2_EN(7) = 0,
 *      CHDIV_SEG1(2) = 0 (/2), CHDIV_SEG1_EN(1) = 1. */
#define R35_VAL           0x021BU
/* R36: CHDIV_DISTB_EN(11) = 0, CHDIV_DISTA_EN(10) = 1,
 *      CHDIV_SEG_SEL(6:4) = 1 (SEG1 only), CHDIV_SEG3(3:0) = 1. */
#define R36_VAL           0x0411U
/* R37: PLL_N_PRE(12) = 0 (/2). */
#define R37_VAL           0x4000U
#define PLL_N_PRE         2U

/* R39: PFD_DLY(13:8). Table 7-2: 1 for integer-N, 2 for 2nd/3rd order. */
#define R39_VAL(dly)      (0x8004U | ((uint16_t)(dly) << 8))

/* R46: OUTA_POW(13:8), OUTB_PD(7) = 1, OUTA_PD(6), MASH_ORDER(2:0). */
#define R46_VAL(pow, mash) (((uint16_t)(pow) << 8) | 0x00A0U | (uint16_t)(mash))
/* R47: OUTA_MUX(12:11) = 0 (channel divider), OUTB_POW = 0. */
#define R47_VAL           0x00C0U
/* R48: OUTB_MUX = 0. */
#define R48_VAL           0x03FCU
/* R59: MUXOUT_HDRV(5) = 0. */
#define R59_VAL           0x0000U
/* R61: LD_TYPE(0) = 1, Vtune lock detect. */
#define R61_VAL           0x0001U
#define R62_VAL           0x0000U
/* R64: fast calibration off, jump sizes at default. */
#define R64_VAL           0x007FU

/* --------------------------------------------------------------------- */

static struct gpio_callback lock_cb_data;
static lmx2582_lock_lost_cb_t lock_lost_cb;
static bool powered;
static uint8_t cur_outa_pow;
static struct lmx2582_pll cur_pll;

static int reg_write(uint8_t addr, uint16_t val)
{
	uint8_t buf[3] = {
		addr & 0x7FU,          /* bit 23 = 0: write */
		(uint8_t)(val >> 8),
		(uint8_t)val,
	};
	const struct spi_buf b = { .buf = buf, .len = sizeof(buf) };
	const struct spi_buf_set tx = { .buffers = &b, .count = 1 };
	int err = spi_write_dt(&spi, &tx);

	if (err != 0) {
		LOG_ERR("SPI write R%u failed (%d)", addr, err);
	}
	return err;
}

static void lock_isr(const struct device *dev, struct gpio_callback *cb,
		     uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);

	if (lock_lost_cb != NULL) {
		lock_lost_cb();
	}
}

static void lock_irq_enable(bool on)
{
	(void)gpio_pin_interrupt_configure_dt(
		&lock, on ? GPIO_INT_EDGE_TO_INACTIVE : GPIO_INT_DISABLE);
}

bool lmx2582_is_locked(void)
{
	return powered && gpio_pin_get_dt(&lock) == 1;
}

bool lmx2582_is_powered(void)
{
	return powered;
}

int lmx2582_calc(uint64_t fout_hz, struct lmx2582_pll *pll)
{
	if (fout_hz < LMX2582_FOUT_MIN_HZ || fout_hz > LMX2582_FOUT_MAX_HZ) {
		return -ERANGE;
	}

	const uint64_t fvco = fout_hz * 2U;
	const uint64_t step = (uint64_t)PFD_HZ * PLL_N_PRE;  /* fVCO per N */
	const uint64_t n = fvco / step;
	uint64_t rem = fvco % step;
	uint64_t den = step;

	/* Reduce NUM/DEN; den <= 400e6 fits in 32 bits. */
	if (rem != 0U) {
		uint64_t a = rem;
		uint64_t b = den;

		while (b != 0U) {
			uint64_t t = a % b;

			a = b;
			b = t;
		}
		rem /= a;
		den /= a;
	} else {
		den = 1U;
	}

	pll->n = (uint16_t)n;
	pll->num = (uint32_t)rem;
	pll->den = (uint32_t)den;
	pll->mash = (rem == 0U) ? 0U : MASH_FRAC;

	if (n > N_MAX || n < ((pll->mash == 0U) ? N_MIN_INTEGER : N_MIN_MASH3)) {
		return -ERANGE;
	}
	return 0;
}

static int write_pll(const struct lmx2582_pll *pll, uint64_t fvco)
{
	int err = 0;

	/* 7.5.2 order: N, then NUM and DEN; FCAL follows. MASH order and
	 * PFD delay track integer vs fractional mode. */
	err |= reg_write(46, R46_VAL(cur_outa_pow, pll->mash));
	err |= reg_write(39, R39_VAL(pll->mash == 0U ? 1U : 2U));
	err |= reg_write(38, (uint16_t)(pll->n << 1));
	err |= reg_write(45, (uint16_t)pll->num);
	err |= reg_write(44, (uint16_t)(pll->num >> 16));
	err |= reg_write(41, (uint16_t)pll->den);
	err |= reg_write(40, (uint16_t)(pll->den >> 16));
	err |= reg_write(30, R30_VAL |
			 (fvco >= VTUNE_ADJ_FVCO_HZ ? R30_VTUNE_ADJ_HI : 0U));
	return (err != 0) ? -EIO : 0;
}

static int calibrate(void)
{
	lock_irq_enable(false);

	int err = reg_write(0, R0_BASE | R0_FCAL_EN);

	if (err != 0) {
		return err;
	}

	const int64_t start = k_uptime_get();
	unsigned int high = 0;

	k_usleep(LOCK_MIN_WAIT_US);
	do {
		if (gpio_pin_get_dt(&lock) == 1) {
			if (++high >= LOCK_STABLE_POLLS) {
				LOG_DBG("locked after ~%lld ms", k_uptime_get() - start);
				lock_irq_enable(true);
				return 0;
			}
		} else {
			high = 0;
		}
		k_usleep(LOCK_POLL_US);
	} while (k_uptime_get() - start < LOCK_TIMEOUT_US / 1000);

	LOG_WRN("no lock after %u us", LOCK_TIMEOUT_US);
	return -ETIMEDOUT;
}

int lmx2582_init(lmx2582_lock_lost_cb_t cb)
{
	int err;

	lock_lost_cb = cb;

	if (!gpio_is_ready_dt(&ce) || !gpio_is_ready_dt(&lock) ||
	    !spi_is_ready_dt(&spi)) {
		LOG_ERR("synth GPIO/SPI not ready");
		return -ENODEV;
	}

	err = gpio_pin_configure_dt(&ce, GPIO_OUTPUT_INACTIVE);
	if (err != 0) {
		return err;
	}
	err = gpio_pin_configure_dt(&lock, GPIO_INPUT);
	if (err != 0) {
		return err;
	}

	gpio_init_callback(&lock_cb_data, lock_isr, BIT(lock.pin));
	err = gpio_add_callback_dt(&lock, &lock_cb_data);
	if (err != 0) {
		return err;
	}
	lock_irq_enable(false);

	powered = false;
	return 0;
}

int lmx2582_power_on(uint64_t fout_hz, uint8_t outa_pow)
{
	struct lmx2582_pll pll;
	int err = lmx2582_calc(fout_hz, &pll);

	if (err != 0) {
		return err;
	}
	if (outa_pow > LMX2582_OUTA_POW_MAX ||
	    (outa_pow > 31U && outa_pow < 48U)) {
		return -EINVAL;
	}

	cur_outa_pow = outa_pow;
	cur_pll = pll;

	(void)gpio_pin_set_dt(&ce, 1);
	powered = true;
	k_msleep(CE_SETTLE_MS);

	/* 7.5.1: soft reset, program the rest high to low, then FCAL. */
	err = reg_write(0, R0_BASE | R0_RESET);
	err |= reg_write(64, R64_VAL);
	err |= reg_write(62, R62_VAL);
	err |= reg_write(61, R61_VAL);
	err |= reg_write(59, R59_VAL);
	err |= reg_write(48, R48_VAL);
	err |= reg_write(47, R47_VAL);
	err |= reg_write(46, R46_VAL(outa_pow, pll.mash));
	err |= reg_write(45, (uint16_t)pll.num);
	err |= reg_write(44, (uint16_t)(pll.num >> 16));
	err |= reg_write(43, 0U);
	err |= reg_write(42, 0U);
	err |= reg_write(41, (uint16_t)pll.den);
	err |= reg_write(40, (uint16_t)(pll.den >> 16));
	err |= reg_write(39, R39_VAL(pll.mash == 0U ? 1U : 2U));
	err |= reg_write(38, (uint16_t)(pll.n << 1));
	err |= reg_write(37, R37_VAL);
	err |= reg_write(36, R36_VAL);
	err |= reg_write(35, R35_VAL);
	err |= reg_write(34, R34_VAL);
	err |= reg_write(33, R33_VAL);
	err |= reg_write(32, R32_VAL);
	err |= reg_write(31, R31_VAL);
	err |= reg_write(30, R30_VAL |
			 (fout_hz * 2U >= VTUNE_ADJ_FVCO_HZ ? R30_VTUNE_ADJ_HI : 0U));
	err |= reg_write(29, R29_VAL);
	err |= reg_write(28, R28_VAL);
	err |= reg_write(25, R25_VAL);
	err |= reg_write(24, R24_VAL);
	err |= reg_write(23, R23_VAL);
	err |= reg_write(22, R22_VAL);
	err |= reg_write(20, R20_VAL);
	err |= reg_write(19, R19_VAL);
	err |= reg_write(14, R14_VAL);
	err |= reg_write(13, R13_VAL);
	err |= reg_write(12, R12_VAL);
	err |= reg_write(11, R11_VAL);
	err |= reg_write(10, R10_VAL);
	err |= reg_write(9, R9_VAL);
	err |= reg_write(8, 0x1084U);
	err |= reg_write(7, 0x28B2U);
	err |= reg_write(4, R4_VAL);
	err |= reg_write(2, 0x0500U);
	err |= reg_write(1, R1_VAL);
	if (err != 0) {
		lmx2582_power_off();
		return -EIO;
	}

	LOG_INF("fout %llu Hz: N %u + %u/%u, MASH %u, OUTA_POW %u",
		fout_hz, pll.n, pll.num, pll.den, pll.mash, outa_pow);

	err = calibrate();
	if (err != 0) {
		lmx2582_power_off();
	}
	return err;
}

void lmx2582_power_off(void)
{
	lock_irq_enable(false);
	(void)gpio_pin_set_dt(&ce, 0);
	powered = false;
}

int lmx2582_set_freq(uint64_t fout_hz)
{
	struct lmx2582_pll pll;
	int err = lmx2582_calc(fout_hz, &pll);

	if (err != 0) {
		return err;
	}
	if (!powered) {
		return -EAGAIN;
	}

	lock_irq_enable(false);
	err = write_pll(&pll, fout_hz * 2U);
	if (err != 0) {
		return err;
	}
	cur_pll = pll;
	return calibrate();
}

int lmx2582_recalibrate(void)
{
	if (!powered) {
		return -EAGAIN;
	}
	return calibrate();
}

int lmx2582_set_outa_pow(uint8_t outa_pow)
{
	if (outa_pow > LMX2582_OUTA_POW_MAX ||
	    (outa_pow > 31U && outa_pow < 48U)) {
		return -EINVAL;
	}
	cur_outa_pow = outa_pow;
	if (!powered) {
		return 0;
	}
	return reg_write(46, R46_VAL(outa_pow, cur_pll.mash));
}
