#include "servo_controller.h"
#include "mode_handler.h"
#include "zbus_message.h"
#include "shared_data.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/zbus/zbus.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/pwm.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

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

/* Servo update tracking - bitmask of which servos need updating */
static uint32_t servo_update_mask = 0;
static struct k_mutex servo_update_mask_mutex;

/* Cached servo configuration values (fetched from shared_data on init) */
static uint32_t cached_servo_center_pulse_us = 1500;
static uint32_t cached_servo_min_pulse_us = 500;
static uint32_t cached_servo_max_pulse_us = 2500;
static float cached_servo_max_angle_rad = 2.356f;
static float cached_servo_min_angle_rad = -2.356f;
static struct k_mutex servo_config_cache_mutex;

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
 * @brief Fetch and cache servo configuration values from shared_data
 * 
 * This function reads the servo configuration from shared_data and caches
 * the values locally for efficient access during servo operations.
 * 
 * @return 0 on success, negative error code on failure
 */
static int servo_controller_fetch_config(void) {
	int ret;
	uint32_t center_pulse, min_pulse, max_pulse;
	float max_angle, min_angle;

	/* Fetch all servo configuration values from shared_data */
	ret = shared_data_get_servo_center_pulse(&center_pulse);
	if (ret != 0) {
		LOG_ERR("Failed to get servo center pulse: %d", ret);
		return ret;
	}

	ret = shared_data_get_servo_max_angle(&max_angle);
	if (ret != 0) {
		LOG_ERR("Failed to get servo max angle: %d", ret);
		return ret;
	}

	ret = shared_data_get_servo_min_angle(&min_angle);
	if (ret != 0) {
		LOG_ERR("Failed to get servo min angle: %d", ret);
		return ret;
	}

	ret = shared_data_get_servo_min_pulse(&min_pulse);
	if (ret != 0) {
		LOG_ERR("Failed to get servo min pulse: %d", ret);
		return ret;
	}

	ret = shared_data_get_servo_max_pulse(&max_pulse);
	if (ret != 0) {
		LOG_ERR("Failed to get servo max pulse: %d", ret);
		return ret;
	}

	/* Update cached values */
	k_mutex_lock(&servo_config_cache_mutex, K_FOREVER);
	cached_servo_center_pulse_us = center_pulse;
	cached_servo_max_angle_rad = max_angle;
	cached_servo_min_angle_rad = min_angle;
	cached_servo_min_pulse_us = min_pulse;
	cached_servo_max_pulse_us = max_pulse;
	k_mutex_unlock(&servo_config_cache_mutex);

	LOG_INF("Servo config cached: center=%u, min=%u, max=%u, angles=[%.3f, %.3f]",
		center_pulse, min_pulse, max_pulse, min_angle, max_angle);

	return 0;
}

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

		/* Get servo update mask - which servos need updating */
		uint32_t update_mask = 0;
		k_mutex_lock(&servo_update_mask_mutex, K_FOREVER);
		update_mask = servo_update_mask;
		servo_update_mask = 0;  /* Clear mask after reading */
		k_mutex_unlock(&servo_update_mask_mutex);

		/* If no servos need updating, skip this cycle */
		if (update_mask == 0) {
			k_msleep(10);
			continue;
		}

		/* Read target angles from shared data structure */
		float angles[NUM_SERVO_CHANNELS];
		int ret = shared_data_get_servo_angles(angles);
		if (ret != 0) {
			LOG_ERR("Failed to get servo angles: %d", ret);
			k_msleep(10);
			continue;
		}

		/* Apply angles only to servos that need updating */
		for (uint8_t ch = 0; ch < NUM_SERVO_CHANNELS; ch++) {
			if (update_mask & (1U << ch)) {
				int ret = servo_set_angle(ch, angles[ch]);
				if (ret != 0) {
					LOG_ERR("Failed to set angle for servo %d: %d", ch + 1, ret);
				}
			}
		}

		/* Small delay to prevent excessive CPU usage */
		k_msleep(10);  /* 100Hz update rate */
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

/**
 * @brief ZBUS listener for servo update messages
 * 
 * Receives servo update notifications indicating which servos need updating.
 * Sets the update mask so the thread knows which servos to update.
 */
static void servo_update_handler(const struct zbus_channel *chan) {
	const struct servo_update_message *msg;

	msg = zbus_chan_const_msg(chan);
	if (msg == NULL) {
		return;
	}

	/* Update the servo update mask */
	k_mutex_lock(&servo_update_mask_mutex, K_FOREVER);
	servo_update_mask |= msg->servo_mask;  /* OR mask to accumulate updates */
	k_mutex_unlock(&servo_update_mask_mutex);
}

/* ZBUS listener for set servo controller command */
ZBUS_LISTENER_DEFINE(ENABLE_SERVO_CONTROLLER_listener, ENABLE_SERVO_CONTROLLER_handler);

/* ZBUS listener for servo update notifications */
ZBUS_LISTENER_DEFINE(servo_update_listener, servo_update_handler);

int servo_controller_init(void) {
	int ret;

	/* Initialize mutexes */
	k_mutex_init(&servo_controller_state_mutex);
	k_mutex_init(&servo_update_mask_mutex);
	k_mutex_init(&servo_config_cache_mutex);

	/* Shared data module is automatically initialized early via SYS_INIT */

	/* Fetch and cache servo configuration values from shared_data */
	ret = servo_controller_fetch_config();
	if (ret != 0) {
		LOG_ERR("Failed to fetch servo configuration: %d", ret);
		/* Continue with default values */
	}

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

	/* Add listener to servo update channel */
	ret = zbus_chan_add_obs(&servo_update_chan, &servo_update_listener, K_MSEC(200));
	if (ret != 0) {
		LOG_ERR("Failed to add servo update listener: %d", ret);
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

uint32_t servo_angle_to_pulse_us(float angle_rad) {
	float max_angle_rad, min_angle_rad;
	uint32_t center_pulse_us, min_pulse_us, max_pulse_us;

	/* Get cached servo configuration values */
	k_mutex_lock(&servo_config_cache_mutex, K_FOREVER);
	max_angle_rad = cached_servo_max_angle_rad;
	min_angle_rad = cached_servo_min_angle_rad;
	center_pulse_us = cached_servo_center_pulse_us;
	min_pulse_us = cached_servo_min_pulse_us;
	max_pulse_us = cached_servo_max_pulse_us;
	k_mutex_unlock(&servo_config_cache_mutex);

	/* Clamp angle to valid range */
	if (angle_rad > max_angle_rad) {
		angle_rad = max_angle_rad;
	} else if (angle_rad < min_angle_rad) {
		angle_rad = min_angle_rad;
	}

	/* Convert angle to pulse width: 0 radians = center, ±max_angle = ±half_pulse_range from center */
	/* Calculate half pulse range from the difference between max and min pulse */
	float half_pulse_range = ((float)(max_pulse_us - min_pulse_us)) / 2.0f;
	float pulse_offset_us = (angle_rad / max_angle_rad) * half_pulse_range;
	uint32_t pulse_us = (uint32_t)(center_pulse_us + pulse_offset_us);

	/* Clamp to valid pulse width range */
	if (pulse_us < min_pulse_us) {
		pulse_us = min_pulse_us;
	} else if (pulse_us > max_pulse_us) {
		pulse_us = max_pulse_us;
	}

	return pulse_us;
}

int servo_set_angle(uint8_t channel, float angle_rad) {
	if (channel >= NUM_SERVO_CHANNELS) {
		LOG_ERR("Invalid servo channel: %d (max: %d)", channel, NUM_SERVO_CHANNELS - 1);
		return -EINVAL;
	}

	uint32_t pulse_us = servo_angle_to_pulse_us(angle_rad);
	
	int ret = pwm_set_pulse_dt(&servo_pwm_specs[channel], PWM_USEC(pulse_us));
	if (ret != 0) {
		LOG_ERR("Failed to set PWM pulse for servo %d: %d", channel + 1, ret);
		return ret;
	}

	return 0;
}

int servo_set_all_angles(const float angles[NUM_SERVO_CHANNELS]) {
	/* Delegate to shared_data module */
	return shared_data_set_servo_angles(angles);
}

int servo_set_leg_angles(uint8_t leg_num, const float angles[3]) {
	/* Delegate to shared_data module */
	return shared_data_set_leg_angles(leg_num, angles);
}

int servo_controller_refresh_config(void) {
	return servo_controller_fetch_config();
}

