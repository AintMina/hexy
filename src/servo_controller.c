#include "servo_controller.h"
#include "mode_handler.h"
#include "zbus_message.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/zbus/zbus.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/pwm.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

LOG_MODULE_REGISTER(servo_controller, LOG_LEVEL_INF);

/* Thread stack and control block */
#define SERVO_CONTROLLER_THREAD_STACK_SIZE 2048
K_THREAD_STACK_DEFINE(servo_controller_thread_stack, SERVO_CONTROLLER_THREAD_STACK_SIZE);
static struct k_thread servo_controller_thread_data;

/* Thread ID - static to this module, registered with mode handler */
static k_tid_t servo_controller_thread_id = NULL;

/* Thread state */
static bool servo_controller_thread_enabled = false;
static struct k_mutex servo_controller_state_mutex;

/* Number of servo channels */
#define NUM_SERVO_CHANNELS 18

/* Servo configuration variables */
static uint32_t servo_min_pulse_us = 500;   /* Minimum pulse width in microseconds (0 degrees) */
static uint32_t servo_max_pulse_us = 2500;  /* Maximum pulse width in microseconds (270 degrees) */
static uint32_t servo_period_us = 20000;    /* PWM period in microseconds (20ms standard) */
static uint32_t servo_sweep_step_us = 10;   /* Step size for sweep in microseconds */
static uint32_t servo_sweep_delay_ms = 20;  /* Delay between sweep steps in milliseconds */

/* PWM device specifications for all 18 servos */
static const struct pwm_dt_spec servo_pwm_specs[NUM_SERVO_CHANNELS] = {
	PWM_DT_SPEC_GET(DT_ALIAS(servo1)),
	PWM_DT_SPEC_GET(DT_ALIAS(servo2)),
	PWM_DT_SPEC_GET(DT_ALIAS(servo3)),
	PWM_DT_SPEC_GET(DT_ALIAS(servo4)),
	PWM_DT_SPEC_GET(DT_ALIAS(servo5)),
	PWM_DT_SPEC_GET(DT_ALIAS(servo6)),
	PWM_DT_SPEC_GET(DT_ALIAS(servo7)),
	PWM_DT_SPEC_GET(DT_ALIAS(servo8)),
	PWM_DT_SPEC_GET(DT_ALIAS(servo9)),
	PWM_DT_SPEC_GET(DT_ALIAS(servo10)),
	PWM_DT_SPEC_GET(DT_ALIAS(servo11)),
	PWM_DT_SPEC_GET(DT_ALIAS(servo12)),
	PWM_DT_SPEC_GET(DT_ALIAS(servo13)),
	PWM_DT_SPEC_GET(DT_ALIAS(servo14)),
	PWM_DT_SPEC_GET(DT_ALIAS(servo15)),
	PWM_DT_SPEC_GET(DT_ALIAS(servo16)),
	PWM_DT_SPEC_GET(DT_ALIAS(servo17)),
	PWM_DT_SPEC_GET(DT_ALIAS(servo18)),
};

/**
 * @brief Servo controller thread entry point
 * 
 * This thread controls servo motors when enabled.
 */
static void servo_controller_thread_entry(void *p1, void *p2, void *p3) {
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (1) {
		/* Check if enabled - exit if disabled */
		k_mutex_lock(&servo_controller_state_mutex, K_FOREVER);
		bool enabled = servo_controller_thread_enabled;
		k_mutex_unlock(&servo_controller_state_mutex);

		if (!enabled) {
			/* Thread disabled, exit loop to terminate thread */
			break;
		}

		/* Sweep all servo channels from min to max pulse width */
		for (uint32_t pulse_us = servo_min_pulse_us; pulse_us <= servo_max_pulse_us; pulse_us += servo_sweep_step_us) {
			/* Check if still enabled */
			k_mutex_lock(&servo_controller_state_mutex, K_FOREVER);
			bool still_enabled = servo_controller_thread_enabled;
			k_mutex_unlock(&servo_controller_state_mutex);
			
			if (!still_enabled) {
				break;
			}

			/* Set pulse width for all servos */
			for (uint8_t ch = 0; ch < NUM_SERVO_CHANNELS; ch++) {
				int ret = pwm_set_pulse_dt(&servo_pwm_specs[ch], PWM_USEC(pulse_us));
				if (ret != 0) {
					LOG_ERR("Failed to set PWM pulse for servo %d: %d", ch + 1, ret);
				}
			}

			/* Delay between sweep steps */
			k_msleep(servo_sweep_delay_ms);
		}

		/* Sweep back from max to min */
		for (uint32_t pulse_us = servo_max_pulse_us; pulse_us >= servo_min_pulse_us; pulse_us -= servo_sweep_step_us) {
			/* Check if still enabled */
			k_mutex_lock(&servo_controller_state_mutex, K_FOREVER);
			bool still_enabled = servo_controller_thread_enabled;
			k_mutex_unlock(&servo_controller_state_mutex);
			
			if (!still_enabled) {
				break;
			}

			/* Set pulse width for all servos */
			for (uint8_t ch = 0; ch < NUM_SERVO_CHANNELS; ch++) {
				int ret = pwm_set_pulse_dt(&servo_pwm_specs[ch], PWM_USEC(pulse_us));
				if (ret != 0) {
					LOG_ERR("Failed to set PWM pulse for servo %d: %d", ch + 1, ret);
				}
			}

			/* Delay between sweep steps */
			k_msleep(servo_sweep_delay_ms);
		}
	}
}

/**
 * @brief Create and start the servo controller thread
 * 
 * This function creates the thread and registers it with the mode handler.
 */
static int servo_controller_thread_create(void) {
	if (servo_controller_thread_id != NULL) {
		return 0;
	}

	/* Enable thread before creating it so it doesn't exit immediately */
	k_mutex_lock(&servo_controller_state_mutex, K_FOREVER);
	servo_controller_thread_enabled = true;
	k_mutex_unlock(&servo_controller_state_mutex);

	/* Create the thread */
	servo_controller_thread_id = k_thread_create(
		&servo_controller_thread_data,
		servo_controller_thread_stack,
		K_THREAD_STACK_SIZEOF(servo_controller_thread_stack),
		servo_controller_thread_entry,
		NULL, NULL, NULL,
		6,  /* Priority 6 */
		0,
		K_NO_WAIT
	);

	if (servo_controller_thread_id == NULL) {
		LOG_ERR("Failed to create servo controller thread");
		return -ENOMEM;
	}

	/* Register thread with mode handler */
	int ret = mode_register_thread("servo_controller", servo_controller_thread_id);
	if (ret != 0) {
		LOG_ERR("Failed to register servo controller thread: %d", ret);
		k_thread_abort(servo_controller_thread_id);
		servo_controller_thread_id = NULL;
		return ret;
	}

	return 0;
}

/**
 * @brief ZBUS listener for mode changes
 * 
 * When mode changes, recreate the thread if needed.
 */
static void mode_change_handler(const struct zbus_channel *chan) {
	const struct set_mode_message *msg;

	msg = zbus_chan_const_msg(chan);
	if (msg == NULL) {
		return;
	}

	enum mode_e new_mode = (enum mode_e)msg->mode;

	/* For active modes, ensure thread exists (recreate if it was aborted) */
	if (new_mode != MODE_SLEEP) {
		if (servo_controller_thread_id == NULL) {
			servo_controller_thread_create();
		} else if (!servo_controller_is_enabled()) {
			servo_controller_enable();
		}
	} else if (servo_controller_thread_id != NULL) {
		servo_controller_disable();
	}
}

/**
 * @brief ZBUS listener for set servo controller messages
 */
static void ENABLE_SERVO_CONTROLLER_handler(const struct zbus_channel *chan) {
	const struct ENABLE_SERVO_CONTROLLER_message *msg;

	msg = zbus_chan_const_msg(chan);
	if (msg == NULL) {
		return;
	}

	int ret;
	if (msg->enable) {
		ret = servo_controller_enable();
		if (ret != 0) {
			LOG_ERR("Failed to enable servo controller: %d", ret);
		}
	} else {
		ret = servo_controller_disable();
		if (ret != 0) {
			LOG_ERR("Failed to disable servo controller: %d", ret);
		}
	}
}

/* ZBUS listener for mode changes */
ZBUS_LISTENER_DEFINE(servo_controller_mode_change_listener, mode_change_handler);

/* ZBUS listener for set servo controller command */
ZBUS_LISTENER_DEFINE(ENABLE_SERVO_CONTROLLER_listener, ENABLE_SERVO_CONTROLLER_handler);

int servo_controller_init(void) {
	int ret;

	/* Initialize mutex */
	k_mutex_init(&servo_controller_state_mutex);

	/* Check if all PWM devices are ready */
	for (uint8_t ch = 0; ch < NUM_SERVO_CHANNELS; ch++) {
		if (!pwm_is_ready_dt(&servo_pwm_specs[ch])) {
			LOG_ERR("PWM device for servo %d is not ready", ch + 1);
			return -ENODEV;
		}
	}

	/* Set initial PWM period and disable all servos (0 pulse width) */
	for (uint8_t ch = 0; ch < NUM_SERVO_CHANNELS; ch++) {
		ret = pwm_set_pulse_dt(&servo_pwm_specs[ch], PWM_USEC(0));
		if (ret != 0) {
			LOG_ERR("Failed to initialize PWM for servo %d: %d", ch + 1, ret);
			return ret;
		}
	}

	LOG_INF("Servo controller initialized: %d channels, %u-%uus pulse width, %uus period",
		NUM_SERVO_CHANNELS, servo_min_pulse_us, servo_max_pulse_us, servo_period_us);

	/* Add listener to mode change channel */
	ret = zbus_chan_add_obs(&set_mode_chan, &servo_controller_mode_change_listener, K_MSEC(200));
	if (ret != 0) {
		LOG_ERR("Failed to add mode change listener: %d", ret);
		return ret;
	}

	/* Add listener to set servo controller channel */
	ret = zbus_chan_add_obs(&ENABLE_SERVO_CONTROLLER_chan, &ENABLE_SERVO_CONTROLLER_listener, K_MSEC(200));
	if (ret != 0) {
		LOG_ERR("Failed to add set servo controller listener: %d", ret);
		return ret;
	}

	/* Check initial mode and create thread if needed */
	enum mode_e initial_mode = get_mode();
	if (initial_mode != MODE_SLEEP && initial_mode != MODE_IDLE) {
		ret = servo_controller_thread_create();
		if (ret != 0) {
			LOG_ERR("Failed to create servo controller thread: %d", ret);
			return ret;
		}
		/* Thread is already enabled in servo_controller_thread_create() */
	}

	return 0;
}

int servo_controller_enable(void) {
	k_mutex_lock(&servo_controller_state_mutex, K_FOREVER);
	servo_controller_thread_enabled = true;
	k_mutex_unlock(&servo_controller_state_mutex);
	
	/* Create thread if it doesn't exist */
	if (servo_controller_thread_id == NULL) {
		return servo_controller_thread_create();
	}
	
	return 0;
}

int servo_controller_disable(void) {
	k_mutex_lock(&servo_controller_state_mutex, K_FOREVER);
	servo_controller_thread_enabled = false;
	k_mutex_unlock(&servo_controller_state_mutex);
	
	/* Wait for thread to exit (it checks enabled flag and breaks from loop) */
	/* Thread checks flag at start of each loop iteration, so wait up to 200ms */
	if (servo_controller_thread_id != NULL) {
		k_msleep(200);
		/* Clear thread ID after waiting - thread should have exited by now */
		servo_controller_thread_id = NULL;
	}

	/* Disable all servos (set pulse width to 0) */
	for (uint8_t ch = 0; ch < NUM_SERVO_CHANNELS; ch++) {
		int ret = pwm_set_pulse_dt(&servo_pwm_specs[ch], PWM_USEC(0));
		if (ret != 0) {
			LOG_ERR("Failed to disable PWM for servo %d: %d", ch + 1, ret);
		}
	}
	
	return 0;
}

bool servo_controller_is_enabled(void) {
	bool enabled;
	k_mutex_lock(&servo_controller_state_mutex, K_FOREVER);
	enabled = servo_controller_thread_enabled;
	k_mutex_unlock(&servo_controller_state_mutex);
	return enabled;
}

