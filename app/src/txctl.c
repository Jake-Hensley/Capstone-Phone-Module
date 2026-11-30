/*
 * TX chain control thread. See txctl.h for the interlock rules.
 *
 * One thread owns the synth (SPI), PA_EN, LNA_PD and the LED. ISRs
 * (lock loss, power-good loss) only drop PA_EN and wake the thread.
 * Host commands update shared request state under txctl_mutex.
 *
 * TX and RX run simultaneously (backscatter): the LNA stays on whenever
 * USB is configured and the die is below the hard thermal limit.
 */

#include <errno.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/init.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/logging/log.h>

#include "lmx2582.h"
#include "txctl.h"

LOG_MODULE_REGISTER(txctl, LOG_LEVEL_INF);

/* ---------------------------------------------------------------------
 * Limits and timing
 * --------------------------------------------------------------------- */

#define TICK_MS               100     /* power monitor rate (10 Hz) */
#define TEMP_PERIOD_MS        1000

#define TEMP_SOFT_C_X100      6000
#define TEMP_HARD_C_X100      6800
#define TEMP_RELEASE_C_X100   5500
#define TEMP_FAIL_LIMIT       3       /* consecutive read failures */

#define DUTY_PERIOD_MS        1000    /* soft limit: 500 ms on / 500 off */
#define DUTY_SOFT_PCT         50

#define I5V_LIMIT_MA          450
#define I5V_LIMIT_HOLD_MS     100
#define V3V3_MIN_MV           3200
#define MON_FAIL_LIMIT        3

#define LOCK_RETRY_LIMIT      3
#define DEMO_DURATION_MS      60000
#define BUTTON_DEBOUNCE_MS    20

/* ---------------------------------------------------------------------
 * Devicetree
 * --------------------------------------------------------------------- */

#define USER_NODE DT_PATH(zephyr_user)

static const struct gpio_dt_spec pa_en = GPIO_DT_SPEC_GET(USER_NODE, pa_en_gpios);
static const struct gpio_dt_spec lna_pd = GPIO_DT_SPEC_GET(USER_NODE, lna_pd_gpios);

#define HAS_PG DT_NODE_HAS_PROP(USER_NODE, pg_gpios)
#if HAS_PG
static const struct gpio_dt_spec pg = GPIO_DT_SPEC_GET(USER_NODE, pg_gpios);
static struct gpio_callback pg_cb_data;
#endif

#define HAS_LED DT_NODE_EXISTS(DT_ALIAS(led0))
#if HAS_LED
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
#endif

#define HAS_BUTTON DT_NODE_EXISTS(DT_ALIAS(sw0))
#if HAS_BUTTON
static const struct gpio_dt_spec button = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);
static struct gpio_callback button_cb_data;
#endif

#define HAS_INA219 (DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(ina219_5v)) && \
		    DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(ina219_3v3)))
#if HAS_INA219
static const struct device *const ina_5v = DEVICE_DT_GET(DT_NODELABEL(ina219_5v));
static const struct device *const ina_3v3 = DEVICE_DT_GET(DT_NODELABEL(ina219_3v3));
static const struct device *const ina_bus = DEVICE_DT_GET(DT_BUS(DT_NODELABEL(ina219_5v)));
#endif

static const struct device *const temp_dev = DEVICE_DT_GET(DT_NODELABEL(temp));

/* ---------------------------------------------------------------------
 * State
 * --------------------------------------------------------------------- */

/* ISR -> thread */
static atomic_t lock_lost;
static atomic_t pg_lost;
static atomic_t button_edge;
static K_SEM_DEFINE(wake_sem, 0, 1);

/* Host -> thread, guarded by txctl_mutex */
static K_MUTEX_DEFINE(txctl_mutex);
static bool usb_configured;
static bool host_on;
static int64_t arm_deadline;
static bool clear_fault_req;
static bool freq_dirty;
static bool pow_dirty;
static uint64_t freq_hz = TXCTL_DEFAULT_FREQ_HZ;
static uint8_t outa_pow = TXCTL_DEFAULT_OUTA_POW;

/* Thread-owned; published to status under txctl_mutex */
static struct txctl_status status;

static void wake(void)
{
	k_sem_give(&wake_sem);
}

/* ---------------------------------------------------------------------
 * Outputs
 * --------------------------------------------------------------------- */

static void pa_off(void)
{
	(void)gpio_pin_set_dt(&pa_en, 0);
}

/* Raise PA_EN only if lock is present right now; atomic against the
 * lock-loss ISR so PA_EN cannot be left high after an unlock edge. */
static bool pa_on_if_locked(void)
{
	bool on = false;
	unsigned int key = irq_lock();

	if (atomic_get(&lock_lost) == 0 && atomic_get(&pg_lost) == 0 &&
	    lmx2582_is_locked()) {
		(void)gpio_pin_set_dt(&pa_en, 1);
		on = true;
	}
	irq_unlock(key);
	return on;
}

static void tx_shutdown(void)
{
	pa_off();               /* PA first */
	lmx2582_power_off();    /* then SYN_CE */
}

static void lna_set(bool on)
{
	(void)gpio_pin_set_dt(&lna_pd, on ? 0 : 1);
}

static void led_set(bool on)
{
#if HAS_LED
	(void)gpio_pin_set_dt(&led, on ? 1 : 0);
#else
	ARG_UNUSED(on);
#endif
}

/* ---------------------------------------------------------------------
 * ISRs
 * --------------------------------------------------------------------- */

static void on_lock_lost(void)
{
	pa_off();
	atomic_set(&lock_lost, 1);
	wake();
}

#if HAS_PG
static void pg_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);

	pa_off();
	atomic_set(&pg_lost, 1);
	wake();
}
#endif

#if HAS_BUTTON
static void button_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);

	atomic_set(&button_edge, 1);
	wake();
}
#endif

/* ---------------------------------------------------------------------
 * Early init: put the RF chain in its safe state as soon as the GPIO
 * drivers are up, before USB or Bluetooth start.
 * --------------------------------------------------------------------- */

static int txctl_early_init(void)
{
	if (gpio_is_ready_dt(&pa_en)) {
		(void)gpio_pin_configure_dt(&pa_en, GPIO_OUTPUT_INACTIVE);
	}
	if (gpio_is_ready_dt(&lna_pd)) {
		/* Output with the level already high: LNA off, no glitch. */
		(void)gpio_pin_configure_dt(&lna_pd, GPIO_OUTPUT_ACTIVE);
	}
	return 0;
}

SYS_INIT(txctl_early_init, PRE_KERNEL_2, 0);

/* ---------------------------------------------------------------------
 * Monitors
 * --------------------------------------------------------------------- */

static int read_temp(int32_t *c_x100)
{
	struct sensor_value v;
	int err;

	if (!device_is_ready(temp_dev)) {
		return -ENODEV;
	}
	err = sensor_sample_fetch(temp_dev);

	if (err == 0) {
		err = sensor_channel_get(temp_dev, SENSOR_CHAN_DIE_TEMP, &v);
	}
	if (err == 0) {
		*c_x100 = v.val1 * 100 + v.val2 / 10000;
	}
	return err;
}

static enum txctl_thermal thermal_next(enum txctl_thermal cur, int32_t t)
{
	if (t >= TEMP_HARD_C_X100) {
		return TXCTL_THERMAL_HARD;
	}
	switch (cur) {
	case TXCTL_THERMAL_HARD:
	case TXCTL_THERMAL_SOFT:
		/* Both limits release only below 55 C. */
		return (t < TEMP_RELEASE_C_X100) ? TXCTL_THERMAL_OK : cur;
	default:
		return (t >= TEMP_SOFT_C_X100) ? TXCTL_THERMAL_SOFT : TXCTL_THERMAL_OK;
	}
}

#if HAS_INA219
static int read_ina(const struct device *dev, enum sensor_channel ch, int32_t *milli)
{
	struct sensor_value v;
	int err;

	if (!device_is_ready(dev)) {
		return -ENODEV;
	}
	err = sensor_sample_fetch(dev);

	if (err == 0) {
		err = sensor_channel_get(dev, ch, &v);
	}
	if (err == 0) {
		*milli = v.val1 * 1000 + v.val2 / 1000;
	}
	return err;
}
#endif

/* ---------------------------------------------------------------------
 * Public API (any thread)
 * --------------------------------------------------------------------- */

void txctl_set_usb_configured(bool configured)
{
	k_mutex_lock(&txctl_mutex, K_FOREVER);
	usb_configured = configured;
	k_mutex_unlock(&txctl_mutex);
	if (!configured) {
		pa_off();   /* immediate; the thread finishes the shutdown */
	}
	wake();
}

void txctl_request(bool on)
{
	k_mutex_lock(&txctl_mutex, K_FOREVER);
	host_on = on;
	if (on) {
		arm_deadline = k_uptime_get() + TXCTL_ARM_TIMEOUT_MS;
		clear_fault_req = true;
	}
	k_mutex_unlock(&txctl_mutex);
	wake();
}

void txctl_arm(void)
{
	k_mutex_lock(&txctl_mutex, K_FOREVER);
	arm_deadline = k_uptime_get() + TXCTL_ARM_TIMEOUT_MS;
	k_mutex_unlock(&txctl_mutex);
}

int txctl_set_freq(uint64_t hz)
{
	struct lmx2582_pll pll;

	if (hz < TXCTL_FREQ_MIN_HZ || hz > TXCTL_FREQ_MAX_HZ) {
		return -ERANGE;
	}
	if (lmx2582_calc(hz, &pll) != 0) {
		return -ERANGE;
	}
	k_mutex_lock(&txctl_mutex, K_FOREVER);
	freq_hz = hz;
	freq_dirty = true;
	k_mutex_unlock(&txctl_mutex);
	wake();
	return 0;
}

int txctl_set_outa_pow(uint8_t pow)
{
	if (pow > LMX2582_OUTA_POW_MAX || (pow > 31U && pow < 48U)) {
		return -EINVAL;
	}
	k_mutex_lock(&txctl_mutex, K_FOREVER);
	outa_pow = pow;
	pow_dirty = true;
	k_mutex_unlock(&txctl_mutex);
	wake();
	return 0;
}

void txctl_get_status(struct txctl_status *st)
{
	k_mutex_lock(&txctl_mutex, K_FOREVER);
	*st = status;
	k_mutex_unlock(&txctl_mutex);
}

const char *txctl_thermal_str(enum txctl_thermal t)
{
	switch (t) {
	case TXCTL_THERMAL_OK:   return "ok";
	case TXCTL_THERMAL_SOFT: return "soft";
	case TXCTL_THERMAL_HARD: return "hard";
	default:                 return "unknown";
	}
}

const char *txctl_fault_str(enum txctl_fault f)
{
	switch (f) {
	case TXCTL_FAULT_NONE:         return "none";
	case TXCTL_FAULT_NO_LOCK:      return "no_lock";
	case TXCTL_FAULT_OVERCURRENT:  return "overcurrent";
	case TXCTL_FAULT_UNDERVOLTAGE: return "undervoltage";
	case TXCTL_FAULT_POWER_GOOD:   return "power_good";
	case TXCTL_FAULT_MONITOR:      return "monitor";
	case TXCTL_FAULT_SYNTH:        return "synth";
	default:                       return "unknown";
	}
}

/* ---------------------------------------------------------------------
 * Thread
 * --------------------------------------------------------------------- */

static void set_fault(enum txctl_fault f)
{
	/* Keep the first cause; it stays latched until "tx on" or a demo start. */
	if (status.fault == TXCTL_FAULT_NONE) {
		LOG_ERR("TX fault: %s", txctl_fault_str(f));
		status.fault = f;
	}
	tx_shutdown();
}

static void txctl_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	int64_t next_temp = 0;
	int64_t i5v_over_since = -1;
	int64_t demo_until = 0;
	int64_t button_t = 0;
	bool button_pending = false;
	uint8_t temp_fails = 0;
	uint8_t mon_fails = 0;
	uint8_t lock_fails = 0;

	status.thermal = TXCTL_THERMAL_UNKNOWN;
	status.power_monitor = HAS_INA219;
	status.i5v_ma = -1;
	status.v3v3_mv = -1;

	for (;;) {
		int64_t now = k_uptime_get();

		/* ---- snapshot host requests ---- */
		k_mutex_lock(&txctl_mutex, K_FOREVER);
		bool usb_ok = usb_configured;
		bool clear_fault = clear_fault_req;
		bool do_freq = freq_dirty;
		bool do_pow = pow_dirty;
		uint64_t want_freq = freq_hz;
		uint8_t want_pow = outa_pow;

		clear_fault_req = false;
		freq_dirty = false;
		pow_dirty = false;
		if (host_on && now >= arm_deadline) {
			host_on = false;
			LOG_WRN("host did not re-arm within %d ms: TX off",
				TXCTL_ARM_TIMEOUT_MS);
		}
		bool host_req = host_on;
		int64_t arm_left = host_on ? arm_deadline - now : 0;

		k_mutex_unlock(&txctl_mutex);

		/* ---- button (demo TX toggle) ---- */
#if HAS_BUTTON
		if (atomic_clear(&button_edge) != 0) {
			button_pending = true;
			button_t = now;
		}
		if (button_pending && now - button_t >= BUTTON_DEBOUNCE_MS) {
			button_pending = false;
			if (gpio_pin_get_dt(&button) == 1) {
				if (demo_until > now) {
					demo_until = 0;
					LOG_INF("demo TX stopped");
				} else {
					demo_until = now + DEMO_DURATION_MS;
					clear_fault = true;
					LOG_INF("demo TX for %d s", DEMO_DURATION_MS / 1000);
				}
			}
		}
#else
		ARG_UNUSED(button_t);
#endif
		if (demo_until != 0 && now >= demo_until) {
			demo_until = 0;
		}
		if (clear_fault && status.fault != TXCTL_FAULT_NONE) {
			LOG_INF("fault %s cleared", txctl_fault_str(status.fault));
			status.fault = TXCTL_FAULT_NONE;
			lock_fails = 0;
		}

		/* ---- temperature (1 Hz) ---- */
		if (now >= next_temp) {
			int32_t t;

			next_temp = now + TEMP_PERIOD_MS;
			if (read_temp(&t) == 0) {
				enum txctl_thermal th = thermal_next(
					status.thermal == TXCTL_THERMAL_UNKNOWN ?
					TXCTL_THERMAL_OK : status.thermal, t);

				temp_fails = 0;
				status.temp_c_x100 = t;
				if (th != status.thermal) {
					LOG_INF("thermal %s -> %s (%d.%02d C)",
						txctl_thermal_str(status.thermal),
						txctl_thermal_str(th), t / 100, t % 100);
				}
				status.thermal = th;
			} else if (++temp_fails >= TEMP_FAIL_LIMIT) {
				status.thermal = TXCTL_THERMAL_UNKNOWN;
			}
		}

		/* ---- power monitors (10 Hz) ---- */
#if HAS_PG
		if (atomic_clear(&pg_lost) != 0 || gpio_pin_get_dt(&pg) == 0) {
			if (status.synth_on || host_req || demo_until != 0) {
				set_fault(TXCTL_FAULT_POWER_GOOD);
			}
		}
#endif
#if HAS_INA219
		{
			int32_t i5v;
			int32_t v3v3;
			int err = read_ina(ina_5v, SENSOR_CHAN_CURRENT, &i5v);

			if (err == 0) {
				err = read_ina(ina_3v3, SENSOR_CHAN_VOLTAGE, &v3v3);
			}
			if (err == 0) {
				mon_fails = 0;
				status.i5v_ma = i5v;
				status.v3v3_mv = v3v3;

				if (i5v > I5V_LIMIT_MA) {
					if (i5v_over_since < 0) {
						i5v_over_since = now;
					} else if (now - i5v_over_since >= I5V_LIMIT_HOLD_MS) {
						set_fault(TXCTL_FAULT_OVERCURRENT);
					}
				} else {
					i5v_over_since = -1;
				}
				if (v3v3 < V3V3_MIN_MV) {
					set_fault(TXCTL_FAULT_UNDERVOLTAGE);
				}
			} else {
				status.i5v_ma = -1;
				status.v3v3_mv = -1;
				if (++mon_fails == 1) {
					(void)i2c_recover_bus(ina_bus);
				}
				if (mon_fails >= MON_FAIL_LIMIT &&
				    (status.synth_on || host_req || demo_until != 0)) {
					set_fault(TXCTL_FAULT_MONITOR);
				}
			}
		}
#else
		ARG_UNUSED(i5v_over_since);
		ARG_UNUSED(mon_fails);
#endif

		/* ---- decide ---- */
		bool tx_req = host_req || demo_until != 0;
		bool thermal_ok = status.thermal == TXCTL_THERMAL_OK ||
				  status.thermal == TXCTL_THERMAL_SOFT;
		bool want_tx = usb_ok && tx_req && thermal_ok &&
			       status.fault == TXCTL_FAULT_NONE;

		if (!want_tx) {
			if (status.synth_on) {
				LOG_INF("TX off");
			}
			tx_shutdown();
			atomic_clear(&lock_lost);
			atomic_clear(&pg_lost);
		} else {
			if (!lmx2582_is_powered()) {
				atomic_clear(&lock_lost);
				int err = lmx2582_power_on(want_freq, want_pow);

				if (err == -ETIMEDOUT) {
					if (++lock_fails >= LOCK_RETRY_LIMIT) {
						set_fault(TXCTL_FAULT_NO_LOCK);
					}
				} else if (err != 0) {
					set_fault(TXCTL_FAULT_SYNTH);
				} else {
					lock_fails = 0;
					do_freq = false;
					do_pow = false;
				}
			}

			if (lmx2582_is_powered()) {
				int err = 0;

				if (do_freq) {
					pa_off();
					atomic_clear(&lock_lost);
					err = lmx2582_set_freq(want_freq);
				}
				if (err == 0 && do_pow) {
					err = lmx2582_set_outa_pow(want_pow);
				}
				if (err == 0 && atomic_get(&lock_lost) != 0) {
					LOG_WRN("lock lost during TX: recalibrating");
					pa_off();
					atomic_clear(&lock_lost);
					err = lmx2582_recalibrate();
				}
				if (err == -ETIMEDOUT) {
					tx_shutdown();   /* retried from cold next pass */
					if (++lock_fails >= LOCK_RETRY_LIMIT) {
						set_fault(TXCTL_FAULT_NO_LOCK);
					}
				} else if (err != 0) {
					set_fault(TXCTL_FAULT_SYNTH);
				}
			}

			/* Soft thermal limit: 50 % duty, fixed 1 s period. */
			bool duty_window = status.thermal == TXCTL_THERMAL_OK ||
					   (now % DUTY_PERIOD_MS) <
					   (DUTY_PERIOD_MS * DUTY_SOFT_PCT / 100);

			if (lmx2582_is_powered() && duty_window) {
				if (!pa_on_if_locked()) {
					pa_off();
				}
			} else {
				pa_off();
			}
		}

		/* ---- LNA: on for continuous RX unless USB is down or hot ---- */
		bool lna_on = usb_ok && status.thermal != TXCTL_THERMAL_HARD;

		lna_set(lna_on);

		/* ---- publish ---- */
		k_mutex_lock(&txctl_mutex, K_FOREVER);
		status.usb_configured = usb_ok;
		status.host_on = host_req;
		status.demo = demo_until != 0;
		status.synth_on = lmx2582_is_powered();
		status.locked = lmx2582_is_locked();
		status.pa_on = gpio_pin_get_dt(&pa_en) == 1;
		status.lna_on = lna_on;
		status.arm_left_ms = (uint32_t)MAX(arm_left, 0);
		status.duty_pct = !want_tx ? 0U :
				  (status.thermal == TXCTL_THERMAL_SOFT ? DUTY_SOFT_PCT : 100U);
		status.freq_hz = want_freq;
		status.outa_pow = want_pow;
		k_mutex_unlock(&txctl_mutex);

		/* Static level only (low-frequency ball near the radio). */
		led_set(status.pa_on || (status.synth_on && status.duty_pct != 0U));

		/* ---- sleep until the next tick or duty-window edge ---- */
		int64_t wait = TICK_MS - (k_uptime_get() % TICK_MS);

		if (want_tx && status.thermal == TXCTL_THERMAL_SOFT) {
			int64_t half = DUTY_PERIOD_MS * DUTY_SOFT_PCT / 100;
			int64_t phase = k_uptime_get() % DUTY_PERIOD_MS;
			int64_t edge = (phase < half) ? half - phase : DUTY_PERIOD_MS - phase;

			wait = MIN(wait, edge);
		}
		if (button_pending) {
			wait = MIN(wait, BUTTON_DEBOUNCE_MS);
		}
		(void)k_sem_take(&wake_sem, K_MSEC(MAX(wait, 1)));
	}
}

K_THREAD_STACK_DEFINE(txctl_stack, 1536);
static struct k_thread txctl_thread_data;

int txctl_init(void)
{
	int err;

	if (!gpio_is_ready_dt(&pa_en) || !gpio_is_ready_dt(&lna_pd)) {
		return -ENODEV;
	}
	err = gpio_pin_configure_dt(&pa_en, GPIO_OUTPUT_INACTIVE);
	if (err != 0) {
		return err;
	}
	err = gpio_pin_configure_dt(&lna_pd, GPIO_OUTPUT_ACTIVE);
	if (err != 0) {
		return err;
	}

	err = lmx2582_init(on_lock_lost);
	if (err != 0) {
		return err;
	}

	if (!device_is_ready(temp_dev)) {
		LOG_ERR("TEMP sensor not ready: TX stays off");
	}

#if HAS_PG
	err = gpio_pin_configure_dt(&pg, GPIO_INPUT);
	if (err != 0) {
		return err;
	}
	gpio_init_callback(&pg_cb_data, pg_isr, BIT(pg.pin));
	(void)gpio_add_callback_dt(&pg, &pg_cb_data);
	(void)gpio_pin_interrupt_configure_dt(&pg, GPIO_INT_EDGE_TO_INACTIVE);
	if (gpio_pin_get_dt(&pg) != 1) {
		LOG_WRN("3V3_PG low at boot");
	}
#endif

#if HAS_INA219
	if (!device_is_ready(ina_5v) || !device_is_ready(ina_3v3)) {
		LOG_ERR("INA219 not ready: TX will fault on request");
	}
#endif

#if HAS_LED
	if (gpio_is_ready_dt(&led)) {
		(void)gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);
	}
#endif

#if HAS_BUTTON
	if (gpio_is_ready_dt(&button)) {
		(void)gpio_pin_configure_dt(&button, GPIO_INPUT);
		gpio_init_callback(&button_cb_data, button_isr, BIT(button.pin));
		(void)gpio_add_callback_dt(&button, &button_cb_data);
		(void)gpio_pin_interrupt_configure_dt(&button, GPIO_INT_EDGE_TO_ACTIVE);
	}
#endif

	k_thread_create(&txctl_thread_data, txctl_stack,
			K_THREAD_STACK_SIZEOF(txctl_stack), txctl_thread,
			NULL, NULL, NULL, 5, 0, K_NO_WAIT);
	k_thread_name_set(&txctl_thread_data, "txctl");
	return 0;
}
