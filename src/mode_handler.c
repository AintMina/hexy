#include "mode_handler.h"
#include "zbus_message.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/zbus/zbus.h>
#include <errno.h>
#include <string.h>

LOG_MODULE_REGISTER(mode_handler, LOG_LEVEL_INF);

/* Current mode state */
static enum mode_e current_mode = MODE_IDLE;

/* Mutex for thread-safe mode access */
static struct k_mutex mode_mutex;

/* Thread handles for lifecycle management */
/* These will be populated when threads are created */
static k_tid_t robot_controller_thread = NULL;
static k_tid_t calibration_thread = NULL;
static k_tid_t sensor_thread = NULL;
static k_tid_t test_led_blink_thread = NULL;
static k_tid_t adc_thread = NULL;
static k_tid_t servo_controller_thread = NULL;
/* Add more thread handles as needed */

/**
 * @brief Internal function to change mode and manage thread lifecycle
 * 
 * This function handles the actual mode change and manages thread
 * suspend/resume based on the new mode.
 * 
 * @param new_mode The mode to switch to
 * @return 0 on success, negative error code on failure
 */
static int set_mode(enum mode_e new_mode)
{
	if (new_mode >= MODE_NR_MODES) {
		LOG_ERR("Invalid mode: %d", new_mode);
		return -EINVAL;
	}

	if (k_mutex_lock(&mode_mutex, K_FOREVER) != 0) {
		LOG_ERR("Failed to acquire mode mutex");
		return -EAGAIN;
	}

	enum mode_e old_mode = current_mode;
	
	/* If mode hasn't changed, skip thread management */
	if (old_mode == new_mode) {
		LOG_DBG("Mode unchanged: %d (skipping thread management)", new_mode);
		k_mutex_unlock(&mode_mutex);
		return 0;
	}
	
	current_mode = new_mode;

	LOG_INF("Mode change: %d -> %d", old_mode, new_mode);

	/* Manage thread lifecycle based on mode */
	switch (new_mode) {
	case MODE_SLEEP:
		/* Abort all active threads */
		if (robot_controller_thread != NULL) {
			k_thread_abort(robot_controller_thread);
			robot_controller_thread = NULL;
		}
		if (calibration_thread != NULL) {
			k_thread_abort(calibration_thread);
			calibration_thread = NULL;
		}
		if (sensor_thread != NULL) {
			k_thread_abort(sensor_thread);
			sensor_thread = NULL;
		}
		if (test_led_blink_thread != NULL) {
			k_thread_abort(test_led_blink_thread);
			test_led_blink_thread = NULL;
		}
		if (adc_thread != NULL) {
			k_thread_abort(adc_thread);
			adc_thread = NULL;
		}
		if (servo_controller_thread != NULL) {
			k_thread_abort(servo_controller_thread);
			servo_controller_thread = NULL;
		}
		LOG_INF("Entered SLEEP mode - all threads aborted");
		break;

	case MODE_IDLE:
		/* Abort control threads, keep communication threads */
		if (robot_controller_thread != NULL) {
			k_thread_abort(robot_controller_thread);
			robot_controller_thread = NULL;
		}
		if (calibration_thread != NULL) {
			k_thread_abort(calibration_thread);
			calibration_thread = NULL;
		}
		if (sensor_thread != NULL) {
			k_thread_abort(sensor_thread);
			sensor_thread = NULL;
		}
		if (test_led_blink_thread != NULL) {
			k_thread_abort(test_led_blink_thread);
			test_led_blink_thread = NULL;
		}
		if (adc_thread != NULL) {
			k_thread_abort(adc_thread);
			adc_thread = NULL;
		}
		if (servo_controller_thread != NULL) {
			k_thread_abort(servo_controller_thread);
			servo_controller_thread = NULL;
		}
		LOG_INF("Entered IDLE mode - control threads aborted");
		break;

	case MODE_DELTA_POSITION:
	case MODE_LEG_POSITION:
	case MODE_JOINT_POSITION:
		/* Abort threads - modules will recreate them when they detect mode change */
		if (robot_controller_thread != NULL) {
			k_thread_abort(robot_controller_thread);
			robot_controller_thread = NULL;
		}
		if (calibration_thread != NULL) {
			k_thread_abort(calibration_thread);
			calibration_thread = NULL;
		}
		if (sensor_thread != NULL) {
			k_thread_abort(sensor_thread);
			sensor_thread = NULL;
		}
		if (test_led_blink_thread != NULL) {
			k_thread_abort(test_led_blink_thread);
			test_led_blink_thread = NULL;
		}
		if (servo_controller_thread != NULL) {
			k_thread_abort(servo_controller_thread);
			servo_controller_thread = NULL;
		}
		/* Publish mode change - modules listening to mode changes will recreate their threads */
		LOG_INF("Entered active mode %d - threads aborted, modules should recreate them", new_mode);
		break;

	case MODE_CALIBRATION:
		/* Abort threads - calibration module will recreate its thread */
		if (calibration_thread != NULL) {
			k_thread_abort(calibration_thread);
			calibration_thread = NULL;
		}
		if (robot_controller_thread != NULL) {
			k_thread_abort(robot_controller_thread);
			robot_controller_thread = NULL;
		}
		if (sensor_thread != NULL) {
			k_thread_abort(sensor_thread);
			sensor_thread = NULL;
		}
		if (test_led_blink_thread != NULL) {
			k_thread_abort(test_led_blink_thread);
			test_led_blink_thread = NULL;
		}
		if (servo_controller_thread != NULL) {
			k_thread_abort(servo_controller_thread);
			servo_controller_thread = NULL;
		}
		/* Publish mode change - calibration module will recreate its thread */
		LOG_INF("Entered CALIBRATION mode - threads aborted, calibration module should recreate thread");
		break;

	default:
		LOG_ERR("Unhandled mode: %d", new_mode);
		break;
	}

	k_mutex_unlock(&mode_mutex);
	return 0;
}

/**
 * @brief ZBUS listener callback for mode change messages
 */
static void set_mode_zbus_handler(const struct zbus_channel *chan)
{
	const struct set_mode_message *msg;
	int ret;

	/* Get message directly from channel */
	msg = zbus_chan_const_msg(chan);
	if (msg == NULL) {
		LOG_ERR("Failed to get mode message from channel");
		return;
	}

	/* Validate mode value */
	if (msg->mode >= MODE_NR_MODES) {
		LOG_ERR("Invalid mode received via ZBUS: %d", msg->mode);
		return;
	}

	/* Change mode */
	ret = set_mode((enum mode_e)msg->mode);
	if (ret != 0) {
		LOG_ERR("Failed to set mode: %d", ret);
	}
}

/* Forward declaration for ZBUS listener */
ZBUS_LISTENER_DEFINE(set_mode_listener, set_mode_zbus_handler);

int mode_init(void)
{
	int ret;

	/* Initialize mutex */
	k_mutex_init(&mode_mutex);

	/* Set initial mode to IDLE */
	current_mode = MODE_IDLE;

	/* Add listener as observer to set_mode_chan at runtime */
	ret = zbus_chan_add_obs(&set_mode_chan, &set_mode_listener, K_MSEC(200));
	if (ret != 0) {
		LOG_ERR("Failed to add mode listener as observer: %d", ret);
		return ret;
	}

	/* Apply initial mode (will suspend/resume threads if they exist) */
	ret = set_mode(MODE_IDLE);
	if (ret != 0) {
		LOG_ERR("Failed to set initial mode: %d", ret);
		return ret;
	}

	LOG_INF("Mode handler initialized (initial mode: IDLE)");
	return 0;
}

int mode_deinit(void)
{
	int ret;

	if (k_mutex_lock(&mode_mutex, K_FOREVER) != 0) {
		LOG_ERR("Failed to acquire mode mutex for deinit");
		return -EAGAIN;
	}

	/* Abort all threads */
	if (robot_controller_thread != NULL) {
		k_thread_abort(robot_controller_thread);
	}
	if (calibration_thread != NULL) {
		k_thread_abort(calibration_thread);
	}
	if (sensor_thread != NULL) {
		k_thread_abort(sensor_thread);
	}
	if (test_led_blink_thread != NULL) {
		k_thread_abort(test_led_blink_thread);
	}
	if (adc_thread != NULL) {
		k_thread_abort(adc_thread);
	}
	if (servo_controller_thread != NULL) {
		k_thread_abort(servo_controller_thread);
	}

	/* Remove listener from ZBUS channel */
	ret = zbus_chan_remove_obs(&set_mode_chan, &set_mode_listener, K_MSEC(200));
	if (ret != 0) {
		LOG_WRN("Failed to remove mode listener: %d", ret);
	}

	k_mutex_unlock(&mode_mutex);

	LOG_INF("Mode handler deinitialized");
	return 0;
}

int mode_register_thread(const char *thread_type, k_tid_t thread_id)
{
	if (thread_type == NULL || thread_id == NULL) {
		LOG_ERR("Invalid parameters for thread registration");
		return -EINVAL;
	}

	if (k_mutex_lock(&mode_mutex, K_FOREVER) != 0) {
		LOG_ERR("Failed to acquire mode mutex for thread registration");
		return -EAGAIN;
	}

	/* Register thread based on type */
	if (strcmp(thread_type, "robot_controller") == 0) {
		robot_controller_thread = thread_id;
		LOG_INF("Registered robot_controller thread");
	} else if (strcmp(thread_type, "calibration") == 0) {
		calibration_thread = thread_id;
		LOG_INF("Registered calibration thread");
	} else if (strcmp(thread_type, "sensor") == 0) {
		sensor_thread = thread_id;
		LOG_INF("Registered sensor thread");
	} else if (strcmp(thread_type, "test_led_blink") == 0) {
		test_led_blink_thread = thread_id;
		LOG_INF("Registered test_led_blink thread");
	} else if (strcmp(thread_type, "adc_thread") == 0) {
		adc_thread = thread_id;
		LOG_INF("Registered adc_thread");
	} else if (strcmp(thread_type, "servo_controller") == 0) {
		servo_controller_thread = thread_id;
		LOG_INF("Registered servo_controller thread");
	} else {
		LOG_WRN("Unknown thread type: %s", thread_type);
		k_mutex_unlock(&mode_mutex);
		return -EINVAL;
	}

	k_mutex_unlock(&mode_mutex);
	return 0;
}

enum mode_e get_mode(void)
{
	enum mode_e mode;

	if (k_mutex_lock(&mode_mutex, K_FOREVER) != 0) {
		LOG_ERR("Failed to acquire mode mutex for get_mode");
		return MODE_IDLE; /* Return safe default on error */
	}

	mode = current_mode;
	k_mutex_unlock(&mode_mutex);

	return mode;
}

