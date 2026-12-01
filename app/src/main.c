/*
 * nRF52840 DK: unmodulated continuous-wave carrier.
 *
 * On boot the RADIO is put in TX mode with no packet started, which makes
 * it emit a pure (unmodulated) carrier — the same technique Nordic's DTM
 * and radio_test use for "start TX carrier".
 *
 * Frequency: 2424 MHz. The RADIO tunes in 1 MHz steps (2400 + FREQUENCY),
 * so 2423.6 MHz is not reachable; 2424 MHz is the nearest channel.
 * Accuracy is set by the DK's 32 MHz crystal (HFXO, +/-40 ppm worst case
 * => about +/-97 kHz at 2.4 GHz).
 *
 * Power: +8 dBm (nRF52840 maximum).
 *
 * LED1 on = carrier is on.
 */

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <hal/nrf_clock.h>
#include <hal/nrf_radio.h>

#define CW_FREQ_MHZ 2424

static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

static void hfxo_start(void)
{
	nrf_clock_hfclk_t src;

	/* The radio must run from the crystal, not the internal RC. */
	z_nrf_clock_bt_ctlr_hf_request();
	while (!nrf_clock_is_running(NRF_CLOCK, NRF_CLOCK_DOMAIN_HFCLK, &src) ||
	       src != NRF_CLOCK_HFCLK_HIGH_ACCURACY) {
		k_busy_wait(100);
	}
}

static void radio_cw_start(void)
{
	nrf_radio_power_set(NRF_RADIO, false);
	nrf_radio_power_set(NRF_RADIO, true);

	nrf_radio_shorts_set(NRF_RADIO, 0);
	nrf_radio_int_disable(NRF_RADIO, 0xFFFFFFFF);

	nrf_radio_mode_set(NRF_RADIO, NRF_RADIO_MODE_BLE_1MBIT);
	/* Default ("RadioMode") TX ramp-up timing. */
	nrf_radio_modecnf0_set(NRF_RADIO, false, RADIO_MODECNF0_DTX_Center);
	nrf_radio_txpower_set(NRF_RADIO, NRF_RADIO_TXPOWER_POS8DBM);
	nrf_radio_frequency_set(NRF_RADIO, CW_FREQ_MHZ);

	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_READY);
	nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_TXEN);
	while (!nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_READY)) {
	}
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_READY);

	/* No TASKS_START: the radio now sits in TXIDLE emitting a carrier. */
}

int main(void)
{
	if (gpio_is_ready_dt(&led)) {
		gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);
	}

	hfxo_start();
	radio_cw_start();

	if (gpio_is_ready_dt(&led)) {
		gpio_pin_set_dt(&led, 1);
	}

	while (1) {
		k_sleep(K_FOREVER);
	}
	return 0;
}
