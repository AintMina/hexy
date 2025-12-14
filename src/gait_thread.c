#include "gait_thread.h"
#include "gait.h"
#include "zbus_message.h"
#include "robot_data.h"
#include "leg_config.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/zbus/zbus.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

LOG_MODULE_REGISTER(gait_thread, LOG_LEVEL_INF);

/* Thread stack and control block */
#define GAIT_THREAD_STACK_SIZE 2048
K_THREAD_STACK_DEFINE(gait_thread_stack, GAIT_THREAD_STACK_SIZE);
static struct k_thread gait_thread_data;

/* Thread ID - static to this module */
static k_tid_t gait_thread_id = NULL;

/* Thread state */
static bool gait_thread_enabled = false;
static struct k_mutex gait_thread_state_mutex;

/* Default max step size (in mm) - can be made configurable later */
#define DEFAULT_MAX_STEP_SIZE 50.0f

/* Gait time step scaling factor - reduces how fast gait cycle advances */
/* Lower values = slower gait cycle progression */
#define GAIT_TIME_SCALE 0.1f  /* Scale down velocity contribution to time step */

/**
 * @brief Gait thread entry point
 * 
 * This thread periodically calculates leg positions based on gait patterns,
 * velocity, and acceleration. It runs at the gait_timestep interval.
 */
static void gait_thread_entry(void *p1, void *p2, void *p3) {
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	float gait_time = 0.0f;  /* Current time in gait cycle (0.0 to 1.0) */
	int64_t last_update_time = k_uptime_get();  /* Last update time in milliseconds */
	const float max_time_step = 1.0f;  /* Maximum time step increment per second */

	/* Get initial gait timestep */
	uint32_t timestep_ms = 50;  /* Default */
	robot_data_get_gait_timestep(&timestep_ms);

	while (1) {
		/* Check if enabled - exit if disabled */
		k_mutex_lock(&gait_thread_state_mutex, K_FOREVER);
		bool enabled = gait_thread_enabled;
		k_mutex_unlock(&gait_thread_state_mutex);

		if (!enabled) {
			/* Thread disabled, exit loop to terminate thread */
			break;
		}

		/* Calculate actual delta time since last update - BEFORE sleeping */
		/* This matches the old code which calculates delta time after work */
		int64_t current_time = k_uptime_get();
		int64_t delta_time_ms = current_time - last_update_time;
		last_update_time = current_time;
		
		/* Convert to seconds and clamp to reasonable range */
		float delta_time_seconds = (float)delta_time_ms / 1000.0f;
		if (delta_time_seconds > 0.1f) {
			delta_time_seconds = 0.0f;  /* Skip if too large (system was sleeping) */
		}

		/* Get gait timestep from robot_data (may have changed) */
		uint32_t new_timestep_ms;
		int ret = robot_data_get_gait_timestep(&new_timestep_ms);
		if (ret == 0) {
			timestep_ms = new_timestep_ms;
		}

		/* Get current gait selection */
		enum gait_type_e gait;
		ret = robot_data_get_gait_selection(&gait);
		if (ret != 0) {
			LOG_ERR("Failed to get gait selection: %d", ret);
			continue;
		}

		/* Get velocity */
		struct velocity_t vel;
		ret = robot_data_get_velocity(&vel);
		if (ret != 0) {
			LOG_ERR("Failed to get velocity: %d", ret);
			vel.X = 0.0f;
			vel.Y = 0.0f;
		}

		/* Get acceleration and update velocity */
		float acceleration[2];
		ret = robot_data_get_acceleration(acceleration);
		if (ret != 0) {
			LOG_ERR("Failed to get acceleration: %d", ret);
			acceleration[0] = 0.0f;
			acceleration[1] = 0.0f;
		}

		/* Get friction and max velocity */
		float friction;
		ret = robot_data_get_friction(&friction);
		if (ret != 0) {
			friction = 2.0f;  /* Default friction (200% per second) */
		}

		float max_velocity;
		ret = robot_data_get_max_velocity(&max_velocity);
		if (ret != 0) {
			max_velocity = 2.0f;  /* Default max velocity */
		}

		/* Update velocity based on acceleration and delta time */
		/* This integrates acceleration into velocity: v = v + a * dt */
		vel.X += acceleration[0] * delta_time_seconds;
		vel.Y += acceleration[1] * delta_time_seconds;

		/* Apply friction - reduce velocity over time */
		/* Friction is applied as exponential decay: v = v * (1 - friction * dt) */
		if (friction > 0.0f && delta_time_seconds > 0.0f) {
			float friction_factor = 1.0f - (friction * delta_time_seconds);
			if (friction_factor < 0.0f) {
				friction_factor = 0.0f;  /* Clamp to prevent negative */
			}
			vel.X *= friction_factor;
			vel.Y *= friction_factor;
		}

		/* Clamp velocity to max_velocity */
		float velocity_magnitude = sqrtf(vel.X * vel.X + vel.Y * vel.Y);
		if (velocity_magnitude > max_velocity) {
			float scale = max_velocity / velocity_magnitude;
			vel.X *= scale;
			vel.Y *= scale;
		}

		/* Save updated velocity */
		robot_data_set_velocity(&vel);

		/* Reset acceleration to zero after integrating it into velocity */
		/* This prevents unbounded accumulation - acceleration is a "force" that's applied once */
		/* MOVE commands will add new acceleration values for the next cycle */
		acceleration[0] = 0.0f;
		acceleration[1] = 0.0f;
		robot_data_set_acceleration(acceleration);

		/* Update gait cycle time - matches old code behavior exactly */
		/* time_step += vel_scalar * max_time_step * fDeltaTimeSeconds */
		/* Use already calculated velocity_magnitude from above */
		/* Scale down time step increment - velocity values might be too high */
		/* Old code: max_time_step = 1.0, so we keep that but scale velocity if needed */
		gait_time += velocity_magnitude * max_time_step * delta_time_seconds * GAIT_TIME_SCALE;
		
		/* Wrap time to [0.0, 1.0) range - matches old code exactly */
		if (gait_time >= 1.0f) {
			gait_time = 0.0f;
		} else if (gait_time < 0.0f) {
			gait_time = 1.0f;
		}

		/* Save gait time */
		robot_data_set_gait_time(gait_time);

		/* Get gait offsets (home/rest positions for each leg) */
		/* These are the end-effector positions when legs are in their "home" position */
		float gait_offsets[6][3];
		ret = robot_data_get_all_gait_offsets(gait_offsets);
		if (ret != 0) {
			LOG_ERR("Failed to get gait offsets: %d", ret);
			/* Use zeros as fallback */
			for (int i = 0; i < NUM_LEGS; i++) {
				gait_offsets[i][0] = 0.0f;
				gait_offsets[i][1] = 0.0f;
				gait_offsets[i][2] = 0.0f;
			}
		}

		/* Get step height (how high legs lift during swing) and walk height (base Z offset) */
		float step_height = robot_data_get_step_height();
		float walk_height = robot_data_get_walk_height();
		
		/* Calculate leg positions using gait pattern */
		float leg_positions[6][3];
		gait_get_points(leg_positions, gait, gait_time, vel, DEFAULT_MAX_STEP_SIZE, gait_offsets, step_height, walk_height);

		/* Write leg positions to robot_data */
		ret = robot_data_set_all_leg_positions(leg_positions);
		if (ret != 0) {
			LOG_ERR("Failed to set leg positions: %d", ret);
			continue;
		}

		/* Publish kinematics update notification for all legs */
		struct kinematics_update_message kinematics_msg = {
			.leg_mask = (1U << NUM_LEGS) - 1  /* All 6 legs */
		};
		ret = zbus_chan_pub(&kinematics_update_chan, &kinematics_msg, K_NO_WAIT);
		if (ret != 0) {
			LOG_ERR("Failed to publish kinematics update message: %d", ret);
		}

		/* Sleep for the gait timestep - AFTER all work is done */
		/* This matches the old code structure where sleep happens at the end */
		k_msleep(timestep_ms);
	}
}

/**
 * @brief Create and start the gait thread
 * 
 * This function creates the thread.
 */
static int gait_thread_create(void) {
	if (gait_thread_id != NULL) {
		return 0;
	}

	/* Enable thread before creating it so it doesn't exit immediately */
	k_mutex_lock(&gait_thread_state_mutex, K_FOREVER);
	gait_thread_enabled = true;
	k_mutex_unlock(&gait_thread_state_mutex);

	/* Create the thread */
	gait_thread_id = k_thread_create(
		&gait_thread_data,
		gait_thread_stack,
		K_THREAD_STACK_SIZEOF(gait_thread_stack),
		gait_thread_entry,
		NULL, NULL, NULL,
		7,  /* Priority 7 (higher than kinematics thread priority 6) */
		0,
		K_NO_WAIT
	);

	if (gait_thread_id == NULL) {
		LOG_ERR("Failed to create gait thread");
		return -ENOMEM;
	}

	return 0;
}

int gait_thread_init(void) {
	int ret;

	/* Initialize mutexes */
	k_mutex_init(&gait_thread_state_mutex);

	LOG_INF("Gait thread module initialized");

	return 0;
}

int gait_thread_enable(void) {
	k_mutex_lock(&gait_thread_state_mutex, K_FOREVER);
	gait_thread_enabled = true;
	k_mutex_unlock(&gait_thread_state_mutex);
	
	/* Create thread if it doesn't exist */
	if (gait_thread_id == NULL) {
		return gait_thread_create();
	}
	
	return 0;
}

int gait_thread_disable(void) {
	k_mutex_lock(&gait_thread_state_mutex, K_FOREVER);
	gait_thread_enabled = false;
	k_mutex_unlock(&gait_thread_state_mutex);
	
	/* Wait for thread to exit (it checks enabled flag and breaks from loop) */
	/* Thread checks flag at start of each loop iteration, so wait up to 200ms */
	if (gait_thread_id != NULL) {
		k_msleep(200);
		/* Clear thread ID after waiting - thread should have exited by now */
		gait_thread_id = NULL;
	}
	
	return 0;
}

bool gait_thread_is_enabled(void) {
	bool enabled;
	k_mutex_lock(&gait_thread_state_mutex, K_FOREVER);
	enabled = gait_thread_enabled;
	k_mutex_unlock(&gait_thread_state_mutex);
	return enabled;
}

