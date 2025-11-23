/**
 * @file bezier.c
 * @brief Implementation of Bezier curve calculation functions
 */

#include "bezier.h"
#include <math.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#ifndef M_PI_2
#define M_PI_2 1.57079632679489661923
#endif

/* Control point offset factor - determines how far the control point extends
 * from the midpoint. A value of 1.5 means the control point is at 1.5x the
 * distance from the midpoint as half the line length. */
#define CONTROL_POINT_OFFSET_FACTOR 1.5f

/**
 * @brief Calculate a control point for a quadratic Bezier curve
 * 
 * The control point is calculated by:
 * 1. Finding the midpoint between start and end points
 * 2. Calculating the angle perpendicular to the line segment
 * 3. Positioning the control point at a distance proportional to the line length
 */
void get_bezier_middle_point(int32_t return_point[2], int32_t start_point[2], int32_t end_point[2]) {
    if (return_point == NULL || start_point == NULL || end_point == NULL) {
        return;
    }

    /* Calculate the midpoint */
    int32_t mid_x = (start_point[0] + end_point[0]) / 2;
    int32_t mid_y = (start_point[1] + end_point[1]) / 2;

    /* Calculate the line segment vector */
    int32_t dx = end_point[0] - start_point[0];
    int32_t dy = end_point[1] - start_point[1];

    /* Calculate the distance between start and end points */
    float line_length = sqrtf((float)(dx * dx + dy * dy));

    /* Handle the case where start and end points are the same */
    if (line_length < 0.0001f) {
        return_point[0] = mid_x;
        return_point[1] = mid_y;
        return;
    }

    /* Calculate the angle of the line segment, then add 90 degrees (PI/2)
     * to get the perpendicular direction */
    float theta = atan2f((float)dy, (float)dx) + M_PI_2;

    /* Calculate the control point offset distance */
    float offset_distance = line_length / CONTROL_POINT_OFFSET_FACTOR;

    /* Calculate the control point position */
    return_point[0] = mid_x + (int32_t)(offset_distance * cosf(theta));
    return_point[1] = mid_y + (int32_t)(offset_distance * sinf(theta));
}

/**
 * @brief Calculate a point on a quadratic Bezier curve (auto-generated control point)
 * 
 * Uses the quadratic Bezier formula: B(t) = (1-t)²P₀ + 2(1-t)tP₁ + t²P₂
 * where P₀ is start, P₁ is control, and P₂ is end.
 */
void get_bezier_point(int32_t return_point[2], int32_t start_point[2], int32_t end_point[2], float time) {
    if (return_point == NULL || start_point == NULL || end_point == NULL) {
        return;
    }

    /* Clamp time to valid range [0.0, 1.0] */
    if (time < 0.0f) {
        time = 0.0f;
    } else if (time > 1.0f) {
        time = 1.0f;
    }

    /* Generate the control point automatically */
    int32_t middle_point[2];
    get_bezier_middle_point(middle_point, start_point, end_point);

    /* Calculate the point using quadratic Bezier formula */
    float t_squared = time * time;
    float one_minus_t = 1.0f - time;
    float one_minus_t_squared = one_minus_t * one_minus_t;
    float two_t_one_minus_t = 2.0f * time * one_minus_t;

    return_point[0] = (int32_t)(one_minus_t_squared * start_point[0] + 
                                 two_t_one_minus_t * middle_point[0] + 
                                 t_squared * end_point[0]);
    return_point[1] = (int32_t)(one_minus_t_squared * start_point[1] + 
                                 two_t_one_minus_t * middle_point[1] + 
                                 t_squared * end_point[1]);
}

/**
 * @brief Calculate a point on a quadratic Bezier curve (with explicit control point)
 * 
 * Uses the quadratic Bezier formula: B(t) = (1-t)²P₀ + 2(1-t)tP₁ + t²P₂
 * where P₀ is start, P₁ is control, and P₂ is end.
 */
void get_bezier_point_with_control(int32_t return_point[2], int32_t start_point[2], 
                                    int32_t middle_point[2], int32_t end_point[2], float time) {
    if (return_point == NULL || start_point == NULL || 
        middle_point == NULL || end_point == NULL) {
        return;
    }

    /* Clamp time to valid range [0.0, 1.0] */
    if (time < 0.0f) {
        time = 0.0f;
    } else if (time > 1.0f) {
        time = 1.0f;
    }

    /* Calculate the point using quadratic Bezier formula */
    float t_squared = time * time;
    float one_minus_t = 1.0f - time;
    float one_minus_t_squared = one_minus_t * one_minus_t;
    float two_t_one_minus_t = 2.0f * time * one_minus_t;

    return_point[0] = (int32_t)(one_minus_t_squared * start_point[0] + 
                                 two_t_one_minus_t * middle_point[0] + 
                                 t_squared * end_point[0]);
    return_point[1] = (int32_t)(one_minus_t_squared * start_point[1] + 
                                 two_t_one_minus_t * middle_point[1] + 
                                 t_squared * end_point[1]);
}

/**
 * @brief Calculate a point on a linear interpolation between two points
 * 
 * Uses linear interpolation formula: L(t) = (1-t)P₀ + tP₁
 * This creates a straight line segment between start and end points.
 */
void get_bezier_line_point(int32_t return_point[2], int32_t start_point[2], int32_t end_point[2], float time) {
    if (return_point == NULL || start_point == NULL || end_point == NULL) {
        return;
    }

    /* Clamp time to valid range [0.0, 1.0] */
    if (time < 0.0f) {
        time = 0.0f;
    } else if (time > 1.0f) {
        time = 1.0f;
    }

    /* Linear interpolation: (1-t) * start + t * end */
    float one_minus_t = 1.0f - time;
    return_point[0] = (int32_t)(one_minus_t * start_point[0] + time * end_point[0]);
    return_point[1] = (int32_t)(one_minus_t * start_point[1] + time * end_point[1]);
}