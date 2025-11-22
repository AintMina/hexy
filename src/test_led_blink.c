#include "test_led_blink.h"
#include "mode_handler.h"
#include "zbus_message.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/zbus/zbus.h>

LOG_MODULE_REGISTER(test_led_blink, LOG_LEVEL_INF);

/* Thread stack and control block */
#define TEST_LED_BLINK_STACK_SIZE 1024
K_THREAD_STACK_DEFINE(test_led_blink_stack, TEST_LED_BLINK_STACK_SIZE);
static struct k_thread test_led_blink_thread_data;

/* Thread ID - static to this module, registered with mode handler */
static k_tid_t test_led_blink_thread_id = NULL;

/**
 * @brief Test LED blink thread entry point
 * 
 * This thread blinks LED0 via ZBUS when the mode allows it.
 * The thread checks the mode and only runs in active modes.
 */
static void test_led_blink_thread_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	LOG_INF("Test LED blink thread started");

	while (1) {
		/* Check current mode */
		enum mode_e mode = get_mode();

		/* Only blink LED in active modes (not SLEEP or IDLE) */
		if (mode != MODE_SLEEP && mode != MODE_IDLE) {
			/* Toggle LED0 via ZBUS */
			static bool led_state = false;
			led_state = !led_state;

			struct leds_message leds_msg = {
				.led_id = 0,        /* LED0 */
				.led_value = led_state
			};

			int ret = zbus_chan_pub(&leds_chan, &leds_msg, K_MSEC(100));
			if (ret != 0) {
				LOG_ERR("Failed to publish LED message: %d", ret);
			} else {
				LOG_DBG("LED0 toggled: %s", led_state ? "ON" : "OFF");
			}
		}

		/* Sleep for 500ms */
		k_msleep(500);
	}
}

/**
 * @brief Create and start the test LED blink thread
 * 
 * This function creates the thread and registers it with the mode handler.
 * Should be called when entering a mode that needs this thread.
 */
static int test_led_blink_thread_create(void)
{
	if (test_led_blink_thread_id != NULL) {
		LOG_WRN("Test LED blink thread already exists");
		return 0;
	}

	/* Create the thread */
	test_led_blink_thread_id = k_thread_create(
		&test_led_blink_thread_data,
		test_led_blink_stack,
		K_THREAD_STACK_SIZEOF(test_led_blink_stack),
		test_led_blink_thread_entry,
		NULL, NULL, NULL,
		7,  /* Priority 7 */
		0,
		K_NO_WAIT
	);

	if (test_led_blink_thread_id == NULL) {
		LOG_ERR("Failed to create test LED blink thread");
		return -ENOMEM;
	}

	/* Register thread with mode handler */
	int ret = mode_register_thread("test_led_blink", test_led_blink_thread_id);
	if (ret != 0) {
		LOG_ERR("Failed to register test LED blink thread: %d", ret);
		k_thread_abort(test_led_blink_thread_id);
		test_led_blink_thread_id = NULL;
		return ret;
	}

	LOG_INF("Test LED blink thread created and registered");
	return 0;
}

/**
 * @brief ZBUS listener for mode changes
 * 
 * When mode changes, recreate the thread if needed.
 * Note: When mode handler aborts a thread, it sets its internal pointer to NULL,
 * but our local thread_id may still point to the invalid thread. We clear our
 * reference when entering SLEEP/IDLE, and recreate when entering active modes.
 */
static void mode_change_handler(const struct zbus_channel *chan)
{
	const struct set_mode_message *msg;

	msg = zbus_chan_const_msg(chan);
	if (msg == NULL) {
		return;
	}

	enum mode_e new_mode = (enum mode_e)msg->mode;

	/* For active modes, ensure thread exists (recreate if it was aborted) */
	if (new_mode != MODE_SLEEP && new_mode != MODE_IDLE) {
		/* Always try to create thread - function will check if it already exists */
		/* If mode handler aborted it, our thread_id may be invalid, so recreate */
		if (test_led_blink_thread_id == NULL) {
			LOG_INF("Mode changed to %d, creating test LED blink thread", new_mode);
			test_led_blink_thread_create();
		} else {
			/* Thread exists - it will check mode internally and adapt */
			LOG_DBG("Mode changed to %d, thread will adapt", new_mode);
		}
	} else {
		/* For SLEEP/IDLE modes, clear our thread reference */
		/* The mode handler will abort the thread, so clear our reference */
		if (test_led_blink_thread_id != NULL) {
			test_led_blink_thread_id = NULL;
			LOG_DBG("Mode changed to %d, thread reference cleared (will be aborted)", new_mode);
		}
	}
}

/* ZBUS listener for mode changes */
ZBUS_LISTENER_DEFINE(mode_change_listener, mode_change_handler);

int test_led_blink_init(void)
{
	int ret;

	/* Add listener to mode change channel */
	ret = zbus_chan_add_obs(&set_mode_chan, &mode_change_listener, K_MSEC(200));
	if (ret != 0) {
		LOG_ERR("Failed to add mode change listener: %d", ret);
		return ret;
	}

	/* Check initial mode and create thread if needed */
	enum mode_e initial_mode = get_mode();
	if (initial_mode != MODE_SLEEP && initial_mode != MODE_IDLE) {
		ret = test_led_blink_thread_create();
		if (ret != 0) {
			LOG_ERR("Failed to create test LED blink thread: %d", ret);
			return ret;
		}
	}

	LOG_INF("Test LED blink module initialized");
	return 0;
}

