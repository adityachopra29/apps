/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Texas Instruments
 * SPDX-License-Identifier: Apache-2.0
 *
 * Configure MCPWM4 trip-zone (OST on TZ1, force A/B low) and route
 * INPUTXBAR1 -> PWMXBAR TRIP1. Parks TZSEL while programming XBAR
 * (TRM), then restores OST1.
 */

#include <zephyr/device.h>
#include <zephyr/drivers/mux.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/pwm/pwm_ti_am13e2_mcpwm.h>
#include <zephyr/dt-bindings/mux/ti_am13e2_xbar_in.h>
#include <zephyr/dt-bindings/mux/ti_am13e2_xbar_pwm.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#define PWM_NODE DT_ALIAS(pwm_0)

#if !DT_NODE_EXISTS(PWM_NODE)
#error "overlay must provide alias pwm-0"
#endif

static const struct device *const pwm = DEVICE_DT_GET(PWM_NODE);
static const struct device *const xbar_in = DEVICE_DT_GET(DT_NODELABEL(xbar1));
static const struct device *const xbar_pwm_dev = DEVICE_DT_GET(DT_NODELABEL(xbar_pwm));

/* INPUTXBAR channel 0 (INPUT1) <- GPIO 24 (PA24), raw */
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
	uint32_t flags;
	uint32_t state;
	int ret;
	int errors = 0;

	if (!device_is_ready(pwm) || !device_is_ready(xbar_in) ||
	    !device_is_ready(xbar_pwm_dev)) {
		printk("mcpwm_tripzone: FAIL device not ready\n");
		return 0;
	}

	/* Park TZ while programming XBAR (active-low TZ1 would false-trip). */
	ret = ti_mcpwm_tz_sources_set(pwm, 0, 0);
	if (ret < 0) {
		printk("mcpwm_tripzone: FAIL park TZ (%d)\n", ret);
		errors++;
	}

	ret = mux_control_set(xbar_in, &in_ctrl, AM13E2_XBAR_IN_STATE(24, 1));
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

	/* Clear any sticky flags from the XBAR connect, then enable OST TZ1. */
	(void)ti_mcpwm_tz_ost_clear(pwm);
	(void)ti_mcpwm_tz_flag_clear(pwm, TI_MCPWM_TZ_FLAG_ALL);

	ret = ti_mcpwm_tz_sources_set(pwm, 0x1, 0);
	if (ret < 0) {
		printk("mcpwm_tripzone: FAIL enable OST TZ1 (%d)\n", ret);
		errors++;
	}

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

	flags = ti_mcpwm_tz_flag_get(pwm);
	/*
	 * If PA24 is already low (or floating into a low), OST may latch.
	 * That still proves TZ+XBAR; clear and continue.
	 */
	if (flags != 0U) {
		printk("mcpwm_tripzone: note TZ flags 0x%x after enable (clearing)\n", flags);
		(void)ti_mcpwm_tz_ost_clear(pwm);
		(void)ti_mcpwm_tz_flag_clear(pwm, TI_MCPWM_TZ_FLAG_ALL);
	}

	if (errors == 0) {
		printk("mcpwm_tripzone: PASS\n");
		printk("mcpwm_tripzone: TZ OST TZ1 force-low + INPUTXBAR1->TRIP1 ready\n");
		printk("mcpwm_tripzone: assert PA24 (PB2 jumper on B1LOOPBK) to latch trip\n");
	} else {
		printk("mcpwm_tripzone: FAIL (%d errors)\n", errors);
	}

	return 0;
}
