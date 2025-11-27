#include "adc_thread.h"
#include "mode_handler.h"
#include "zbus_message.h"
#include "command_message.h"
#include "mux.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/zbus/zbus.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/pm/device.h>
#include <errno.h>
#include <stdbool.h>
#include <string.h>

LOG_MODULE_REGISTER(adc_thread, LOG_LEVEL_INF);

/* Device tree path for zephyr,user node */
#define ZEPHYR_USER_NODE DT_PATH(zephyr_user)

/* Thread stack and control block */
#define ADC_THREAD_STACK_SIZE 2048
K_THREAD_STACK_DEFINE(adc_thread_stack, ADC_THREAD_STACK_SIZE);
static struct k_thread adc_thread_data;

/* Thread ID - static to this module, registered with mode handler */
static k_tid_t adc_thread_id = NULL;

/* Thread state */
static bool adc_thread_enabled = false;
static uint32_t adc_interval_ms = 1000; /* Default 1000ms interval */
static uint8_t adc_average_count = 1; /* Default 1 sample (no averaging) */
static bool adc_usb_log_enabled = false; /* Default: USB logging disabled to prevent spam */
static struct k_mutex adc_state_mutex;

/* Number of mux channels (channels 0-15 use mux, channels 16-17 are direct) */
#define NUM_MUX_CHANNELS 16

static const struct adc_dt_spec adc2_spec = ADC_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, 0);
static const struct adc_dt_spec adc1_spec = ADC_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, 1);
static const struct adc_dt_spec adc3_spec = ADC_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, 2);

/**
 * @brief ADC thread entry point
 * 
 * This thread reads ADC2 periodically when enabled.
 */
static void adc_thread_entry(void *p1, void *p2, void *p3) {
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	/* ADC buffer */
	int16_t adc_buffer;
	struct adc_sequence sequence = {
		.buffer = &adc_buffer,
		.buffer_size = sizeof(adc_buffer),
	};

	/* Array to store all ADC readings (18 channels) */
	int16_t adc_values[NUM_ADC_CHANNELS];

	while (1) {
		/* Get all state variables in a single mutex lock for efficiency */
		bool enabled = false;
		uint32_t interval = 100;
		uint8_t average_count = 1;
		bool usb_log_enabled = false;
		k_mutex_lock(&adc_state_mutex, K_FOREVER);
		enabled = adc_thread_enabled;
		interval = adc_interval_ms;
		average_count = adc_average_count;
		usb_log_enabled = adc_usb_log_enabled;
		k_mutex_unlock(&adc_state_mutex);

		if (!enabled) {
			/* Thread disabled, exit loop to terminate thread */
			break;
		}

		/* Get timestamp at the START of the reading cycle for accurate interval measurement */
		uint32_t timestamp = k_uptime_get_32();
		uint32_t work_start_time = timestamp;

		/* Read all 18 channels */
		for (uint8_t ch = 0; ch < NUM_ADC_CHANNELS; ch++) {
			int ret;
			const struct adc_dt_spec *adc_spec = NULL;

			if (ch < NUM_MUX_CHANNELS) {
				/* Channels 0-15: Use mux to select channel, read from adc2 */
				ret = mux_select_channel(ch);
				if (ret != 0) {
					LOG_ERR("Failed to select mux channel %d: %d", ch, ret);
					adc_values[ch] = 0;
					continue;
				}
				/* Small delay for mux to settle */
				k_usleep(100);
				adc_spec = &adc2_spec;
			} else if (ch == 16) {
				/* Channel 16: Read directly from adc1 */
				adc_spec = &adc1_spec;
			} else if (ch == 17) {
				/* Channel 17: Read directly from adc3 */
				adc_spec = &adc3_spec;
			}

			/* Initialize sequence for this channel */
			(void)adc_sequence_init_dt(adc_spec, &sequence);

			/* Read ADC with averaging */
			int32_t sum = 0;
			uint8_t valid_samples = 0;
			for (uint8_t sample = 0; sample < average_count; sample++) {
				ret = adc_read_dt(adc_spec, &sequence);
				if (ret == 0) {
					sum += (int32_t)adc_buffer;
					valid_samples++;
				} else {
					LOG_ERR("Failed to read ADC channel %d (sample %d): %d", ch, sample, ret);
				}
			}

			if (valid_samples > 0) {
				/* Calculate average and store as 16-bit value */
				adc_values[ch] = (int16_t)(sum / valid_samples);
			} else {
				LOG_ERR("No valid samples for ADC channel %d", ch);
				adc_values[ch] = 0;
			}
		}

		/* Create and publish zbus message directly (no memcpy needed) */
		struct adc_data_message adc_msg = {
			.timestamp_ms = timestamp,
		};
		/* Copy values directly into message structure */
		for (uint8_t i = 0; i < NUM_ADC_CHANNELS; i++) {
			adc_msg.values[i] = adc_values[i];
		}
		
		/* Always publish to adc_data_chan for internal use */
		(void)zbus_chan_pub(&adc_data_chan, &adc_msg, K_NO_WAIT);

		/* Conditionally publish to USB output channel if USB logging is enabled */
		if (usb_log_enabled) {
			/* Prepare USB output message - only allocate when needed */
			struct usb_output_message usb_output_msg;
			uint8_t data[40];
			
			/* Pack data: timestamp (4 bytes) + 18 values (2 bytes each) = 40 bytes total */
			memcpy(&data[0], &timestamp, sizeof(uint32_t));
			for (uint8_t i = 0; i < NUM_ADC_CHANNELS; i++) {
				memcpy(&data[4 + i * 2], &adc_values[i], sizeof(int16_t));
			}
			
			/* Create command message: 4 bytes timestamp + 36 bytes (18 values * 2) = 40 bytes */
			command_create_message(&usb_output_msg.cmd_msg, 4 + (NUM_ADC_CHANNELS * 2), LEGS_ADC, data);
			
			/* Publish to USB output channel - command_create_message ensures valid message */
			(void)zbus_chan_pub(&usb_output_chan, &usb_output_msg, K_NO_WAIT);
		}

		/* Calculate how long the work took and adjust sleep to maintain exact interval */
		uint32_t work_end_time = k_uptime_get_32();
		uint32_t work_time_ms = work_end_time - work_start_time;
		
		/* Sleep for (interval - work_time) to maintain exact interval between timestamps */
		if (work_time_ms < interval) {
			k_msleep(interval - work_time_ms);
		} else {
			k_msleep(1);
		}
	}
}

/**
 * @brief Create and start the ADC thread
 * 
 * This function creates the thread and registers it with the mode handler.
 */
static int adc_thread_create(void) {
	if (adc_thread_id != NULL) {
		return 0;
	}

	/* Enable thread before creating it so it doesn't exit immediately */
	k_mutex_lock(&adc_state_mutex, K_FOREVER);
	adc_thread_enabled = true;
	k_mutex_unlock(&adc_state_mutex);

	/* Create the thread */
	adc_thread_id = k_thread_create(
		&adc_thread_data,
		adc_thread_stack,
		K_THREAD_STACK_SIZEOF(adc_thread_stack),
		adc_thread_entry,
		NULL, NULL, NULL,
		6,  /* Priority 6 */
		0,
		K_NO_WAIT
	);

	if (adc_thread_id == NULL) {
		LOG_ERR("Failed to create ADC thread");
		return -ENOMEM;
	}

	/* Register thread with mode handler */
	int ret = mode_register_thread("adc_thread", adc_thread_id);
	if (ret != 0) {
		LOG_ERR("Failed to register ADC thread: %d", ret);
		k_thread_abort(adc_thread_id);
		adc_thread_id = NULL;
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
		if (adc_thread_id == NULL) {
			adc_thread_create();
		} else if (!adc_thread_is_enabled()) {
			adc_thread_enable();
		}
	} else if (adc_thread_id != NULL) {
		adc_thread_disable();
	}
}

/**
 * @brief ZBUS listener for ADC interval changes
 * 
 * Updates the ADC reading interval when a SET_ADC_INTERVAL message is received.
 */
static void adc_interval_change_handler(const struct zbus_channel *chan) {
	const struct set_adc_interval_message *msg;

	msg = zbus_chan_const_msg(chan);
	if (msg == NULL) {
		return;
	}

	int ret = adc_thread_set_interval(msg->interval_ms);
	if (ret != 0) {
		LOG_ERR("Failed to set ADC interval to %u ms: %d", msg->interval_ms, ret);
	}
}

/**
 * @brief ZBUS listener for ADC average count changes
 * 
 * Updates the ADC averaging count when a SET_ADC_AVERAGE_COUNT message is received.
 */
static void adc_average_count_change_handler(const struct zbus_channel *chan) {
	const struct set_adc_average_count_message *msg;

	msg = zbus_chan_const_msg(chan);
	if (msg == NULL) {
		return;
	}

	int ret = adc_thread_set_average_count(msg->count);
	if (ret != 0) {
		LOG_ERR("Failed to set ADC average count to %u: %d", msg->count, ret);
	}
}

/**
 * @brief ZBUS listener for ADC USB log changes
 * 
 * Updates the ADC USB logging setting when a SET_ADC_USB_LOG message is received.
 */
static void adc_usb_log_change_handler(const struct zbus_channel *chan) {
	const struct set_adc_usb_log_message *msg;

	msg = zbus_chan_const_msg(chan);
	if (msg == NULL) {
		return;
	}

	int ret = adc_thread_set_usb_log(msg->enable);
	if (ret != 0) {
		LOG_ERR("Failed to set ADC USB log to %d: %d", msg->enable, ret);
	}
}

/* ZBUS listener for mode changes */
ZBUS_LISTENER_DEFINE(adc_mode_change_listener, mode_change_handler);

/* ZBUS listener for ADC interval changes */
ZBUS_LISTENER_DEFINE(adc_interval_change_listener, adc_interval_change_handler);

/* ZBUS listener for ADC average count changes */
ZBUS_LISTENER_DEFINE(adc_average_count_change_listener, adc_average_count_change_handler);

/* ZBUS listener for ADC USB log changes */
ZBUS_LISTENER_DEFINE(adc_usb_log_change_listener, adc_usb_log_change_handler);

int adc_thread_init(void) {
	int ret;

	/* Initialize mutex */
	k_mutex_init(&adc_state_mutex);

	/* Check if zephyr,user node exists and has io-channels */
	if (!DT_NODE_EXISTS(ZEPHYR_USER_NODE) ||
	    !DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, io_channels)) {
		LOG_ERR("zephyr,user node with io-channels is missing in devicetree");
		return -ENODEV;
	}

	/* Initialize multiplexer */
	ret = mux_init();
	if (ret != 0) {
		LOG_ERR("Failed to initialize multiplexer: %d", ret);
		return ret;
	}

	/* Check if all ADC channels are ready */
	if (!adc_is_ready_dt(&adc2_spec)) {
		LOG_ERR("ADC2 channel is not ready");
		return -ENODEV;
	}
	if (!adc_is_ready_dt(&adc1_spec)) {
		LOG_ERR("ADC1 channel is not ready");
		return -ENODEV;
	}
	if (!adc_is_ready_dt(&adc3_spec)) {
		LOG_ERR("ADC3 channel is not ready");
		return -ENODEV;
	}

	/* Setup all ADC channels */
	ret = adc_channel_setup_dt(&adc2_spec);
	if (ret != 0) {
		LOG_ERR("Failed to setup ADC2 channel: %d", ret);
		return ret;
	}
	ret = adc_channel_setup_dt(&adc1_spec);
	if (ret != 0) {
		LOG_ERR("Failed to setup ADC1 channel: %d", ret);
		return ret;
	}
	ret = adc_channel_setup_dt(&adc3_spec);
	if (ret != 0) {
		LOG_ERR("Failed to setup ADC3 channel: %d", ret);
		return ret;
	}

	/* Add listener to mode change channel */
	ret = zbus_chan_add_obs(&set_mode_chan, &adc_mode_change_listener, K_MSEC(200));
	if (ret != 0) {
		LOG_ERR("Failed to add mode change listener: %d", ret);
		return ret;
	}

	/* Add listener to ADC interval change channel */
	ret = zbus_chan_add_obs(&set_adc_interval_chan, &adc_interval_change_listener, K_MSEC(200));
	if (ret != 0) {
		LOG_ERR("Failed to add ADC interval change listener: %d", ret);
		return ret;
	}

	/* Add listener to ADC average count change channel */
	ret = zbus_chan_add_obs(&set_adc_average_count_chan, &adc_average_count_change_listener, K_MSEC(200));
	if (ret != 0) {
		LOG_ERR("Failed to add ADC average count change listener: %d", ret);
		return ret;
	}

	/* Add listener to ADC USB log change channel */
	ret = zbus_chan_add_obs(&set_adc_usb_log_chan, &adc_usb_log_change_listener, K_MSEC(200));
	if (ret != 0) {
		LOG_ERR("Failed to add ADC USB log change listener: %d", ret);
		return ret;
	}

	/* Check initial mode and create thread if needed */
	enum mode_e initial_mode = get_mode();
	if (initial_mode != MODE_SLEEP && initial_mode != MODE_IDLE) {
		ret = adc_thread_create();
		if (ret != 0) {
			LOG_ERR("Failed to create ADC thread: %d", ret);
			return ret;
		}
		/* Thread is already enabled in adc_thread_create() */
	}

	return 0;
}

int adc_thread_enable(void) {
	/* Resume ADC devices for power management (if PM is enabled) */
	// TODO: This probably needs to be in more places
#if defined(CONFIG_PM_DEVICE) || defined(CONFIG_PM_DEVICE_RUNTIME)
	pm_device_action_run(adc2_spec.dev, PM_DEVICE_ACTION_RESUME);
	pm_device_action_run(adc1_spec.dev, PM_DEVICE_ACTION_RESUME);
	pm_device_action_run(adc3_spec.dev, PM_DEVICE_ACTION_RESUME);
#endif
	
	k_mutex_lock(&adc_state_mutex, K_FOREVER);
	adc_thread_enabled = true;
	k_mutex_unlock(&adc_state_mutex);
	
	/* Create thread if it doesn't exist */
	if (adc_thread_id == NULL) {
		return adc_thread_create();
	}
	
	return 0;
}

int adc_thread_disable(void) {
	k_mutex_lock(&adc_state_mutex, K_FOREVER);
	adc_thread_enabled = false;
	uint32_t interval = adc_interval_ms;
	k_mutex_unlock(&adc_state_mutex);
	
	/* Wait for thread to exit (it checks enabled flag and breaks from loop) */
	/* Thread checks flag at start of each loop iteration, so wait up to 2x interval */
	if (adc_thread_id != NULL) {
		/* Wait up to 2x the current interval (with minimum 100ms, maximum 1 second) */
		uint32_t wait_time_ms = (interval * 2);
		if (wait_time_ms < 100) {
			wait_time_ms = 100;
		}
		if (wait_time_ms > 1000) {
			wait_time_ms = 1000;
		}
		k_msleep(wait_time_ms);
		/* Clear thread ID after waiting - thread should have exited by now */
		adc_thread_id = NULL;
	}
	
	/* Suspend ADC devices to save power (if PM is enabled) */
#if defined(CONFIG_PM_DEVICE) || defined(CONFIG_PM_DEVICE_RUNTIME)
	pm_device_action_run(adc2_spec.dev, PM_DEVICE_ACTION_SUSPEND);
	pm_device_action_run(adc1_spec.dev, PM_DEVICE_ACTION_SUSPEND);
	pm_device_action_run(adc3_spec.dev, PM_DEVICE_ACTION_SUSPEND);
#endif
	
	return 0;
}

bool adc_thread_is_enabled(void) {
	bool enabled;
	k_mutex_lock(&adc_state_mutex, K_FOREVER);
	enabled = adc_thread_enabled;
	k_mutex_unlock(&adc_state_mutex);
	return enabled;
}

int adc_thread_set_interval(uint32_t interval_ms) {
	if (interval_ms < 1) {
		LOG_ERR("Interval too small: %u ms (minimum 1ms)", interval_ms);
		return -EINVAL;
	}

	k_mutex_lock(&adc_state_mutex, K_FOREVER);
	adc_interval_ms = interval_ms;
	k_mutex_unlock(&adc_state_mutex);
	return 0;
}

uint32_t adc_thread_get_interval(void) {
	uint32_t interval;
	k_mutex_lock(&adc_state_mutex, K_FOREVER);
	interval = adc_interval_ms;
	k_mutex_unlock(&adc_state_mutex);
	return interval;
}

int adc_thread_set_average_count(uint8_t count) {
	if (count < 1) {
		LOG_ERR("Average count too small: %u (minimum 1)", count);
		return -EINVAL;
	}
	if (count > 255) {
		LOG_ERR("Average count too large: %u (maximum 255)", count);
		return -EINVAL;
	}

	k_mutex_lock(&adc_state_mutex, K_FOREVER);
	adc_average_count = count;
	k_mutex_unlock(&adc_state_mutex);
	return 0;
}

uint8_t adc_thread_get_average_count(void) {
	uint8_t count;
	k_mutex_lock(&adc_state_mutex, K_FOREVER);
	count = adc_average_count;
	k_mutex_unlock(&adc_state_mutex);
	return count;
}

int adc_thread_set_usb_log(bool enable) {
	k_mutex_lock(&adc_state_mutex, K_FOREVER);
	adc_usb_log_enabled = enable;
	k_mutex_unlock(&adc_state_mutex);
	return 0;
}

bool adc_thread_get_usb_log(void) {
	bool enabled;
	k_mutex_lock(&adc_state_mutex, K_FOREVER);
	enabled = adc_usb_log_enabled;
	k_mutex_unlock(&adc_state_mutex);
	return enabled;
}

