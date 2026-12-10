/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Texas Instruments
 * SPDX-License-Identifier: Apache-2.0
 *
 * Bring-up: run MCPWM4 PWM for 5 s with TZ armed but inactive, then drive
 * PA24 low (INPUTXBAR1 -> PWMXBAR TRIP1 -> OST TZ1) and check TZCBCOSTFLAG
 * before/after. Scope A/B on J4.40 / J4.39; trip on J2.17 (PA24).
 *
 * MSPM0 GPIO_OUTPUT does not set PINCM.INENA. INPUTXBAR needs that input
 * buffer (same as the SDK tripzone example), so re-apply pinctrl with
 * input-enable after driving PA24 high.
 */

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/mux.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/pwm/pwm_ti_am13e2_mcpwm.h>
#include <zephyr/dt-bindings/mux/ti_am13e2_xbar_in.h>
#include <zephyr/dt-bindings/mux/ti_am13e2_xbar_pwm.h>
#include <zephyr/dt-bindings/pinctrl/mspm0-pinctrl.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#include <pinctrl_soc.h>

#define PWM_NODE         DT_ALIAS(pwm_0)
#define ZEPHYR_USER_NODE DT_PATH(zephyr_user)

#if !DT_NODE_EXISTS(PWM_NODE)
#error "overlay must provide alias pwm-0"
#endif

#if !DT_NODE_EXISTS(ZEPHYR_USER_NODE) || !DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, trip_gpios)
#error "overlay must provide zephyr,user trip-gpios (PA24)"
#endif

#define TRIP_HOLD_MS      5000
#define TRIP_PROPAGATE_MS 10

/* PA24 GPIO function (PINCM25 / AF1) — keep DOE from gpio_pin_configure. */
static const pinctrl_soc_pin_t trip_pad_inena[] = {
	{
		.pinmux = MSP_PINMUX(25, 1),
		.iomux = BIT(MSP_GPIO_INPUT_ENABLE),
	},
};

static const struct device *const pwm = DEVICE_DT_GET(PWM_NODE);
static const struct device *const xbar_in = DEVICE_DT_GET(DT_NODELABEL(xbar1));
static const struct device *const xbar_pwm_dev = DEVICE_DT_GET(DT_NODELABEL(xbar_pwm));
static const struct gpio_dt_spec trip_gpio = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, trip_gpios);

/* INPUTXBAR channel 0 (INPUT1) <- GPIO 24 (PA24), post-GPIO path (SDK default) */
static const uint32_t in_cells[] = {0};
static const struct mux_control in_ctrl = {
	.cells = in_cells,
	.len = ARRAY_SIZE(in_cells),
};

/* PWMXBAR TRIP1 (idx 0) <- INPUTXBAR1 */
static const uint32_t pwm_cells[] = {AM13E2_XBAR_PWM_INPUTXBAR1(0)};
static const struct mux_control pwm_ctrl = {
	.cells = pwm_cells,
	.len = ARRAY_SIZE(pwm_cells),
};

int main(void)
{
	uint32_t flags_before;
	uint32_t flags_after;
	uint32_t state;
	int ret;
	int errors = 0;

	if (!device_is_ready(pwm) || !device_is_ready(xbar_in) ||
	    !device_is_ready(xbar_pwm_dev) || !gpio_is_ready_dt(&trip_gpio)) {
		printk("mcpwm_tripzone: FAIL device not ready\n");
		return 0;
	}

	/* Drive PA24 high first so OST does not latch before PWM is visible. */
	ret = gpio_pin_configure_dt(&trip_gpio, GPIO_OUTPUT_ACTIVE);
	if (ret < 0) {
		printk("mcpwm_tripzone: FAIL trip GPIO config (%d)\n", ret);
		return 0;
	}

	/* INPUTXBAR cannot sample the pad unless PINCM.INENA is set. */
	ret = pinctrl_configure_pins(trip_pad_inena, ARRAY_SIZE(trip_pad_inena),
				     PINCTRL_REG_NONE);
	if (ret < 0) {
		printk("mcpwm_tripzone: FAIL trip pad INENA (%d)\n", ret);
		return 0;
	}

	/* Park TZ while programming XBAR (active-low TZ1 would false-trip). */
	ret = ti_mcpwm_tz_sources_set(pwm, 0, 0);
	if (ret < 0) {
		printk("mcpwm_tripzone: FAIL park TZ (%d)\n", ret);
		errors++;
	}

	ret = mux_control_set(xbar_in, &in_ctrl, AM13E2_XBAR_IN_STATE(24, 0));
	if (ret < 0) {
		printk("mcpwm_tripzone: FAIL INPUTXBAR set (%d)\n", ret);
		errors++;
	}

	ret = mux_control_set(xbar_pwm_dev, &pwm_ctrl, 1);
	if (ret < 0) {
		printk("mcpwm_tripzone: FAIL PWMXBAR set (%d)\n", ret);
		errors++;
	}

	ret = mux_state_get(xbar_pwm_dev, &pwm_ctrl, &state);
	if (ret < 0 || state != 1U) {
		printk("mcpwm_tripzone: FAIL PWMXBAR readback (%d state=%u)\n", ret, state);
		errors++;
	}

	/* Arm OST TZ1 only after the trip path is inactive (PA24 high). */
	ret = ti_mcpwm_tz_sources_set(pwm, 0x1, 0);
	if (ret < 0) {
		printk("mcpwm_tripzone: FAIL enable OST TZ1 (%d)\n", ret);
		errors++;
	}

	/* Clear after arm: sticky OST from boot/init only stays clear if source is inactive. */
	(void)ti_mcpwm_tz_ost_clear(pwm);
	(void)ti_mcpwm_tz_flag_clear(pwm, TI_MCPWM_TZ_FLAG_ALL);

	ret = pwm_set_cycles(pwm, 0, 20000, 19500, PWM_POLARITY_NORMAL);
	if (ret < 0) {
		printk("mcpwm_tripzone: FAIL pwm_set_cycles A (%d)\n", ret);
		errors++;
	}
	ret = pwm_set_cycles(pwm, 1, 20000, 19500, PWM_POLARITY_NORMAL);
	if (ret < 0) {
		printk("mcpwm_tripzone: FAIL pwm_set_cycles B (%d)\n", ret);
		errors++;
	}

	flags_before = ti_mcpwm_tz_flag_get(pwm);
	if (flags_before != 0U) {
		printk("mcpwm_tripzone: FAIL unexpected TZ flags 0x%x before trip\n",
		       flags_before);
		errors++;
	} else {
		printk("mcpwm_tripzone: PWM running, flags_before=0x0; trip in %d ms\n",
		       TRIP_HOLD_MS);
	}

	k_msleep(TRIP_HOLD_MS);

	flags_before = ti_mcpwm_tz_flag_get(pwm);
	ret = gpio_pin_set_dt(&trip_gpio, 0);
	if (ret < 0) {
		printk("mcpwm_tripzone: FAIL assert trip GPIO (%d)\n", ret);
		errors++;
	}

	k_msleep(TRIP_PROPAGATE_MS);

	flags_after = ti_mcpwm_tz_flag_get(pwm);
	printk("mcpwm_tripzone: flags_before=0x%x flags_after=0x%x\n", flags_before,
	       flags_after);

	if (flags_before != 0U) {
		printk("mcpwm_tripzone: FAIL flags not clear before assert (0x%x)\n",
		       flags_before);
		errors++;
	}
	if ((flags_after & TI_MCPWM_TZ_FLAG_OST(0)) == 0U) {
		printk("mcpwm_tripzone: FAIL OST TZ1 flag not set after trip (0x%x)\n",
		       flags_after);
		errors++;
	}

	if (errors == 0) {
		printk("mcpwm_tripzone: PASS\n");
		printk("mcpwm_tripzone: OST TZ1 latched; A/B should be force-low on scope\n");
	} else {
		printk("mcpwm_tripzone: FAIL (%d errors)\n", errors);
	}

	return 0;
}
