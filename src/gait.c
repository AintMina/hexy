#include "gait.h"
#include "bezier.h"
#include "robot_data.h"
#include <zephyr/logging/log.h>
#include <errno.h>
#include <math.h>

LOG_MODULE_REGISTER(gait, LOG_LEVEL_INF);

/* Predefined gait patterns */
static const struct gait_t trigait = {
	.t_offsets = {0.0f, 0.5f, 0.0f, 0.5f, 0.0f, 0.5f},
	.t_in_air = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f}
};

static const struct gait_t wavegait = {
	.t_offsets = {0.0f, (1.0f/6.0f), (2.0f/6.0f), (3.0f/6.0f), (4.0f/6.0f), (5.0f/6.0f)},
	.t_in_air = {1.0f/6.0f, 1.0f/6.0f, 1.0f/6.0f, 1.0f/6.0f, 1.0f/6.0f, 1.0f/6.0f}
};

static const struct gait_t ripplegait = {
	.t_offsets = {0.0f, 1.0f/3.0f, 2.0f/3.0f, 1.0f/6.0f, 3.0f/6.0f, 5.0f/6.0f},
	.t_in_air = {1.0f/3.0f, 1.0f/3.0f, 1.0f/3.0f, 1.0f/3.0f, 1.0f/3.0f, 1.0f/3.0f}
};

/* Array of all gaits */
static const struct gait_t gaits[NUM_GAITS] = {
	trigait,
	wavegait,
	ripplegait
};

void gait_get_points(float return_points[6][3], enum gait_type_e gait, float time, 
                     struct velocity_t vel, float max_step_size, float gait_offsets[6][3],
                     float step_height, float walk_height) {
	if (return_points == NULL || gait_offsets == NULL) {
		LOG_ERR("Null pointer in gait_get_points");
		return;
	}

	if (gait >= NUM_GAITS) {
		LOG_ERR("Invalid gait type: %d", gait);
		return;
	}

	/* Normalize time to [0.0, 1.0) range */
	while (time < 0.0f) {
		time += 1.0f;
	}
	while (time >= 1.0f) {
		time -= 1.0f;
	}

	const struct gait_t *gait_data = &gaits[gait];

	for (int i = 0; i < 6; i++) {
		float t_in_air_end = gait_data->t_offsets[i] + gait_data->t_in_air[i];
		uint8_t status = 0;

		/* Determine leg phase status */
		if (gait_data->t_offsets[i] <= time && time <= t_in_air_end) {
			status = 1;  /* In air - normal case */
		} else if (t_in_air_end > 1.0f && time <= t_in_air_end - 1.0f) {
			status = 2;  /* In air - wraparound case */
		} else if (t_in_air_end < 1.0f && time > t_in_air_end) {
			status = 3;  /* On ground - normal case */
		} else {
			status = 4;  /* On ground - wraparound case */
		}

		int32_t point[2];
		int32_t point2[2];
		float step_size = max_step_size / 2.0f;

		/* Calculate step endpoints based on velocity */
		/* Y direction (forward/backward) */
		int32_t start_point[2] = {(int32_t)(-step_size * vel.Y), 0};
		int32_t end_point[2] = {(int32_t)(step_size * vel.Y), 0};

		/* X direction (left/right) */
		int32_t start_point2[2] = {(int32_t)(-step_size * vel.X), 0};
		int32_t end_point2[2] = {(int32_t)(step_size * vel.X), 0};

		switch (status) {
			case 1: {
				/* In air - normal case */
				float t = (time - gait_data->t_offsets[i]) / gait_data->t_in_air[i];
				if (t > 1.0f) {
					t = 1.0f;
				}
				get_bezier_point(point, start_point, end_point, t);
				get_bezier_point(point2, start_point2, end_point2, t);
				break;
			}
			case 2: {
				/* In air - wraparound case */
				float t = ((time + 1.0f) - gait_data->t_offsets[i]) / gait_data->t_in_air[i];
				if (t > 1.0f) {
					t = 1.0f;
				}
				get_bezier_point(point, start_point, end_point, t);
				get_bezier_point(point2, start_point2, end_point2, t);
				break;
			}
			case 3: {
				/* On ground - normal case */
				float t = (time - gait_data->t_offsets[i] - gait_data->t_in_air[i]) / 
				           (1.0f - gait_data->t_in_air[i]);
				if (t > 1.0f) {
					t = 1.0f;
				}
				get_bezier_line_point(point, end_point, start_point, t);
				get_bezier_line_point(point2, end_point2, start_point2, t);
				break;
			}
			case 4: {
				/* On ground - wraparound case */
				float t = ((time + 1.0f) - gait_data->t_offsets[i] - gait_data->t_in_air[i]) / 
				           (1.0f - gait_data->t_in_air[i]);
				if (t > 1.0f) {
					t = 1.0f;
				}
				get_bezier_line_point(point, end_point, start_point, t);
				get_bezier_line_point(point2, end_point2, start_point2, t);
				break;
			}
		}

		/* Apply gait offsets to final positions */
		/* The Bezier curve's point[1] is the height component of the arc */
		/* We scale it by step_height to control the maximum lift height */
		/* IMPORTANT: The Bezier curve's control point is positioned perpendicular to the line */
		/* When velocity direction changes, the perpendicular can flip, causing negative height */
		/* We need to ensure the height is always positive (always lifting up) */
		/* Use absolute value on each component before averaging to ensure consistent upward arc */
		float bezier_height = (fabsf((float)point[1]) + fabsf((float)point2[1])) / 2.0f;
		
		/* Scale the Bezier height by step_height */
		/* The Bezier curve's natural height depends on the step size and control point offset */
		/* We need to normalize it and scale by step_height */
		/* Typical max Bezier height is approximately step_size / 3.0 (from control point calculation) */
		float typical_max_bezier_height = step_size / 3.0f;
		float scaled_height = 0.0f;
		
		if (typical_max_bezier_height > 0.001f && step_height > 0.001f) {
			/* Scale so that typical_max_bezier_height maps to step_height */
			scaled_height = (bezier_height / typical_max_bezier_height) * step_height;
		}
		
		return_points[i][0] = (float)point2[0] + gait_offsets[i][0];
		return_points[i][1] = (float)point[0] + gait_offsets[i][1];
		/* Apply walk_height to base Z position (how low the Bezier curve base is) */
		return_points[i][2] = scaled_height + gait_offsets[i][2] - walk_height;
	}
}

int gait_change(enum gait_type_e new_gait) {
	if (new_gait >= NUM_GAITS) {
		LOG_ERR("Invalid gait type: %d (max: %d)", new_gait, NUM_GAITS - 1);
		return -EINVAL;
	}

	/* Update gait selection in robot_data */
	int ret = robot_data_set_gait_selection(new_gait);
	if (ret != 0) {
		LOG_ERR("Failed to set gait selection: %d", ret);
		return ret;
	}

	LOG_INF("Gait changed to: %d", new_gait);
	return 0;
}

