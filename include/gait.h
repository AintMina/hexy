#ifndef GAIT_H
#define GAIT_H

#include <stdint.h>

/**
 * @file gait.h
 * @brief Gait pattern definitions and calculation functions
 * 
 * This module provides gait pattern definitions (tripod, wave, ripple) and
 * functions to calculate leg positions based on gait patterns, time, and velocity.
 */

/* Number of legs */
#define NUM_LEGS 6

/* Gait type enumeration */
enum gait_type_e {
	GAIT_TRIPOD = 0,
	GAIT_WAVE = 1,
	GAIT_RIPPLE = 2,
	NUM_GAITS = 3
};

/* Velocity structure */
struct velocity_t {
	float X;
	float Y;
};

/* Gait structure - defines phase offsets and swing durations for each leg */
struct gait_t {
	float t_offsets[NUM_LEGS];  /* Phase offset for each leg (0.0 to 1.0) */
	float t_in_air[NUM_LEGS];   /* Duration of swing phase for each leg (0.0 to 1.0) */
};

/**
 * @brief Calculate leg positions based on gait pattern
 * 
 * Calculates the position for each leg based on the selected gait pattern,
 * current time in the gait cycle, velocity, and gait offsets.
 * 
 * @param return_points Output array to store positions for all 6 legs [leg][X/Y/Z]
 * @param gait Gait type (GAIT_TRIPOD, GAIT_WAVE, or GAIT_RIPPLE)
 * @param time Current time in gait cycle (0.0 to 1.0, wraps around)
 * @param vel Velocity vector (X, Y)
 * @param max_step_size Maximum step size (half the total step distance)
 * @param gait_offsets Base offsets for each leg [leg][X/Y/Z]
 * @param step_height Step height in mm - controls how high legs lift during swing phase (Bezier arc height)
 * @param walk_height Walk height in mm - controls how low the Bezier curve base is (base Z offset)
 */
void gait_get_points(float return_points[6][3], enum gait_type_e gait, float time, 
                     struct velocity_t vel, float max_step_size, float gait_offsets[6][3],
                     float step_height, float walk_height);

/**
 * @brief Change the current gait type
 * 
 * Validates and updates the gait selection. May reset the gait cycle time
 * if needed for smooth transitions.
 * 
 * @param new_gait New gait type to use
 * @return 0 on success, negative error code on failure
 */
int gait_change(enum gait_type_e new_gait);

#endif /* GAIT_H */

