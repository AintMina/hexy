/**
 * @file bezier.h
 * @brief Bezier curve calculation functions for 2D point interpolation
 */

#ifndef BEZIER_H
#define BEZIER_H

#include <stdint.h>

/**
 * @brief Calculate a control point for a quadratic Bezier curve
 * 
 * Computes a middle control point that creates a smooth curve between
 * start and end points. The control point is positioned perpendicular to
 * the line segment at its midpoint.
 * 
 * @param return_point Output array [x, y] for the calculated control point
 * @param start_point Input array [x, y] for the start point
 * @param end_point Input array [x, y] for the end point
 */
void get_bezier_middle_point(int32_t return_point[2], int32_t start_point[2], int32_t end_point[2]);

/**
 * @brief Calculate a point on a quadratic Bezier curve (auto-generated control point)
 * 
 * Calculates a point on a quadratic Bezier curve at the given time parameter.
 * The control point is automatically generated using get_bezier_middle_point().
 * 
 * @param return_point Output array [x, y] for the calculated point
 * @param start_point Input array [x, y] for the start point
 * @param end_point Input array [x, y] for the end point
 * @param time Interpolation parameter in range [0.0, 1.0]
 *             - 0.0 returns the start point
 *             - 1.0 returns the end point
 *             - 0.5 returns a point near the middle of the curve
 */
void get_bezier_point(int32_t return_point[2], int32_t start_point[2], int32_t end_point[2], float time);

/**
 * @brief Calculate a point on a quadratic Bezier curve (with explicit control point)
 * 
 * Calculates a point on a quadratic Bezier curve at the given time parameter
 * using an explicitly provided control point.
 * 
 * @param return_point Output array [x, y] for the calculated point
 * @param start_point Input array [x, y] for the start point
 * @param middle_point Input array [x, y] for the control point
 * @param end_point Input array [x, y] for the end point
 * @param time Interpolation parameter in range [0.0, 1.0]
 *             - 0.0 returns the start point
 *             - 1.0 returns the end point
 */
void get_bezier_point_with_control(int32_t return_point[2], int32_t start_point[2], 
                                    int32_t middle_point[2], int32_t end_point[2], float time);

/**
 * @brief Calculate a point on a linear interpolation between two points
 * 
 * Performs simple linear interpolation (LERP) between start and end points.
 * This is equivalent to a straight line segment.
 * 
 * @param return_point Output array [x, y] for the calculated point
 * @param start_point Input array [x, y] for the start point
 * @param end_point Input array [x, y] for the end point
 * @param time Interpolation parameter in range [0.0, 1.0]
 *             - 0.0 returns the start point
 *             - 1.0 returns the end point
 */
void get_bezier_line_point(int32_t return_point[2], int32_t start_point[2], int32_t end_point[2], float time);

#endif // BEZIER_H