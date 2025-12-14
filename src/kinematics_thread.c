#include "kinematics_thread.h"
#include "kinematics.h"
#include "zbus_message.h"
#include "robot_data.h"
#include "leg_config.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/zbus/zbus.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

LOG_MODULE_REGISTER(kinematics_thread, LOG_LEVEL_INF);

/* Thread stack and control block */
#define KINEMATICS_THREAD_STACK_SIZE 1024
K_THREAD_STACK_DEFINE(kinematics_thread_stack, KINEMATICS_THREAD_STACK_SIZE);
static struct k_thread kinematics_thread_data;

/* Thread ID - static to this module */
static k_tid_t kinematics_thread_id = NULL;

/* Thread state */
static bool kinematics_thread_enabled = false;
static struct k_mutex kinematics_thread_state_mutex;

/* Kinematics update tracking - bitmask of which legs need IK calculation */
static uint32_t kinematics_update_mask = 0;
static struct k_mutex kinematics_update_mask_mutex;
/* Semaphore to wake kinematics thread immediately when updates are needed */
static struct k_sem kinematics_update_sem;

/**
 * @brief Kinematics thread entry point
 * 
 * This thread calculates servo angles from leg positions using inverse kinematics.
 */
static void kinematics_thread_entry(void *p1, void *p2, void *p3) {
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (1) {
		/* Check if enabled - exit if disabled */
		k_mutex_lock(&kinematics_thread_state_mutex, K_FOREVER);
		bool enabled = kinematics_thread_enabled;
		k_mutex_unlock(&kinematics_thread_state_mutex);

		if (!enabled) {
			/* Thread disabled, exit loop to terminate thread */
			break;
		}

		/* Wait for kinematics update notification (wakes immediately when updates arrive) */
		k_sem_take(&kinematics_update_sem, K_FOREVER);

		/* Get kinematics update mask - which legs need IK calculation */
		uint32_t update_mask = 0;
		k_mutex_lock(&kinematics_update_mask_mutex, K_FOREVER);
		update_mask = kinematics_update_mask;
		kinematics_update_mask = 0;  /* Clear mask after reading */
		k_mutex_unlock(&kinematics_update_mask_mutex);

		/* If no legs need updating, skip this cycle (shouldn't happen, but be safe) */
		if (update_mask == 0) {
			continue;
		}

		/* Process each leg that needs IK calculation */
		uint32_t servo_update_mask = 0;  /* Accumulate servo updates to send to servo_controller */

		for (uint8_t leg_num = 0; leg_num < NUM_LEGS; leg_num++) {
			/* Check if this leg needs updating */
			if (!(update_mask & (1U << leg_num))) {
				continue;
			}

			/* Get leg position from robot_data */
			float leg_position[3];
			int ret = robot_data_get_leg_position(leg_num, leg_position);
			if (ret != 0) {
				LOG_ERR("Failed to get leg position for leg %d: %d", leg_num, ret);
				continue;
			}

			/* Calculate servo angles using inverse kinematics */
			float angles[3];  /* [coxa, femur, tibia] */
			ret = kinematics_calculate_leg_angles(leg_num, angles);
			if (ret != 0) {
				LOG_ERR("Failed to calculate IK for leg %d: %d", leg_num, ret);
				continue;
			}

			/* Set servo angles in robot_data */
			ret = robot_data_set_leg_servo_angles(leg_num, angles);
			if (ret != 0) {
				LOG_ERR("Failed to set servo angles for leg %d: %d", leg_num, ret);
				continue;
			}

			/* Mark the 3 servos for this leg as needing update */
			/* Each leg has 3 servos: leg 0 = servos 0-2, leg 1 = servos 3-5, etc. */
			uint8_t base_channel = leg_num * 3;
			servo_update_mask |= (1U << (base_channel + 0));  /* coxa */
			servo_update_mask |= (1U << (base_channel + 1));  /* femur */
			servo_update_mask |= (1U << (base_channel + 2));  /* tibia */
		}

		/* Publish servo update notification to servo_controller */
		if (servo_update_mask != 0) {
			struct servo_update_message msg = {
				.servo_mask = servo_update_mask
			};

			int ret = zbus_chan_pub(&servo_update_chan, &msg, K_MSEC(100));
			if (ret != 0) {
				LOG_ERR("Failed to publish servo update message: %d", ret);
			}
		}
	}
}

/**
 * @brief Create and start the kinematics thread
 * 
 * This function creates the thread.
 */
static int kinematics_thread_create(void) {
	if (kinematics_thread_id != NULL) {
		return 0;
	}

	/* Enable thread before creating it so it doesn't exit immediately */
	k_mutex_lock(&kinematics_thread_state_mutex, K_FOREVER);
	kinematics_thread_enabled = true;
	k_mutex_unlock(&kinematics_thread_state_mutex);

	/* Create the thread */
	kinematics_thread_id = k_thread_create(
		&kinematics_thread_data,
		kinematics_thread_stack,
		K_THREAD_STACK_SIZEOF(kinematics_thread_stack),
		kinematics_thread_entry,
		NULL, NULL, NULL,
		6,  /* Priority 6 (higher than servo_controller priority 5) */
		0,
		K_NO_WAIT
	);

	if (kinematics_thread_id == NULL) {
		LOG_ERR("Failed to create kinematics thread");
		return -ENOMEM;
	}

	return 0;
}

/**
 * @brief ZBUS listener for kinematics update messages
 * 
 * Receives kinematics update notifications indicating which legs need IK calculation.
 * Sets the update mask so the thread knows which legs to process.
 */
static void kinematics_update_handler(const struct zbus_channel *chan) {
	const struct kinematics_update_message *msg;

	msg = zbus_chan_const_msg(chan);
	if (msg == NULL) {
		return;
	}

	/* Update the kinematics update mask */
	k_mutex_lock(&kinematics_update_mask_mutex, K_FOREVER);
	kinematics_update_mask |= msg->leg_mask;  /* OR mask to accumulate updates */
	k_mutex_unlock(&kinematics_update_mask_mutex);
	
	/* Wake the kinematics thread immediately */
	k_sem_give(&kinematics_update_sem);
}

/* ZBUS listener for kinematics update notifications */
ZBUS_LISTENER_DEFINE(kinematics_update_listener, kinematics_update_handler);

int kinematics_thread_init(void) {
	int ret;

	/* Initialize mutexes */
	k_mutex_init(&kinematics_thread_state_mutex);
	k_mutex_init(&kinematics_update_mask_mutex);
	
	/* Initialize semaphore for immediate kinematics updates */
	k_sem_init(&kinematics_update_sem, 0, 1);

	/* Add listener to kinematics update channel */
	ret = zbus_chan_add_obs(&kinematics_update_chan, &kinematics_update_listener, K_MSEC(200));
	if (ret != 0) {
		LOG_ERR("Failed to add kinematics update listener: %d", ret);
		return ret;
	}

	LOG_INF("Kinematics thread module initialized");

	return 0;
}

int kinematics_thread_enable(void) {
	k_mutex_lock(&kinematics_thread_state_mutex, K_FOREVER);
	kinematics_thread_enabled = true;
	k_mutex_unlock(&kinematics_thread_state_mutex);
	
	/* Create thread if it doesn't exist */
	if (kinematics_thread_id == NULL) {
		return kinematics_thread_create();
	}
	
	return 0;
}

int kinematics_thread_disable(void) {
	k_mutex_lock(&kinematics_thread_state_mutex, K_FOREVER);
	kinematics_thread_enabled = false;
	k_mutex_unlock(&kinematics_thread_state_mutex);
	
	/* Wait for thread to exit (it checks enabled flag and breaks from loop) */
	/* Thread checks flag at start of each loop iteration, so wait up to 200ms */
	if (kinematics_thread_id != NULL) {
		k_msleep(200);
		/* Clear thread ID after waiting - thread should have exited by now */
		kinematics_thread_id = NULL;
	}
	
	return 0;
}

bool kinematics_thread_is_enabled(void) {
	bool enabled;
	k_mutex_lock(&kinematics_thread_state_mutex, K_FOREVER);
	enabled = kinematics_thread_enabled;
	k_mutex_unlock(&kinematics_thread_state_mutex);
	return enabled;
}

