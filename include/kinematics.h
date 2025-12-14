#ifndef KINEMATICS_H
#define KINEMATICS_H

#include <stdint.h>

/**
 * @file kinematics.h
 * @brief Forward and inverse kinematics module for leg calculations
 * 
 * This module provides functions for both forward and inverse kinematics:
 * - Inverse kinematics: Calculate servo angles (coxa, femur, tibia) from 
 *   leg end-effector positions (X, Y, Z)
 * - Forward kinematics: Calculate leg end-effector positions (X, Y, Z) from 
 *   servo angles (coxa, femur, tibia)
 */

/* Inverse Kinematics Functions */

/**
 * @brief Calculate all three servo angles for a leg from its position
 * 
 * Calculates coxa, femur, and tibia angles for a leg based on its end-effector
 * position (X, Y, Z). The calculation order is: tibia first, then femur (which
 * depends on tibia), then coxa.
 * 
 * @param leg_num Leg number (0-5)
 * @param angles Output array to store 3 angles in radians [coxa, femur, tibia]
 * @return 0 on success, negative error code on failure
 */
int kinematics_calculate_leg_angles(uint8_t leg_num, float angles[3]);

/**
 * @brief Calculate coxa angle from leg position
 * 
 * Calculates the coxa (hip) angle using atan2 of Y and X coordinates.
 * 
 * @param leg_num Leg number (0-5)
 * @param angle Output pointer to store coxa angle in radians
 * @return 0 on success, negative error code on failure
 */
int kinematics_calculate_coxa_angle(uint8_t leg_num, float *angle);

/**
 * @brief Calculate femur angle from leg position
 * 
 * Calculates the femur (thigh) angle. This depends on the tibia angle,
 * so kinematics_calculate_tibia_angle() should be called first.
 * 
 * @param leg_num Leg number (0-5)
 * @param tibia_angle Tibia angle in radians (must be calculated first)
 * @param angle Output pointer to store femur angle in radians
 * @return 0 on success, negative error code on failure
 */
int kinematics_calculate_femur_angle(uint8_t leg_num, float tibia_angle, float *angle);

/**
 * @brief Calculate tibia angle from leg position
 * 
 * Calculates the tibia (shin) angle using the law of cosines.
 * This is independent and should be calculated first.
 * 
 * @param leg_num Leg number (0-5)
 * @param angle Output pointer to store tibia angle in radians
 * @return 0 on success, negative error code on failure
 */
int kinematics_calculate_tibia_angle(uint8_t leg_num, float *angle);

/* Forward Kinematics Functions */

/**
 * @brief Calculate leg end-effector position from servo angles
 * 
 * Calculates the end-effector position (X, Y, Z) for a leg based on its
 * servo angles (coxa, femur, tibia) and leg configuration.
 * 
 * @param leg_num Leg number (0-5)
 * @param angles Input array of 3 angles in radians [coxa, femur, tibia]
 * @param position Output array to store 3D position [X, Y, Z] in mm
 * @return 0 on success, negative error code on failure
 */
int kinematics_calculate_leg_position(uint8_t leg_num, const float angles[3], float position[3]);

/**
 * @brief Calculate leg end-effector position from individual servo angles
 * 
 * Calculates the end-effector position (X, Y, Z) for a leg based on individual
 * servo angles and leg configuration.
 * 
 * @param leg_num Leg number (0-5)
 * @param coxa_angle Coxa angle in radians
 * @param femur_angle Femur angle in radians
 * @param tibia_angle Tibia angle in radians
 * @param position Output array to store 3D position [X, Y, Z] in mm
 * @return 0 on success, negative error code on failure
 */
int kinematics_calculate_leg_position_from_angles(uint8_t leg_num, 
                                                   float coxa_angle, 
                                                   float femur_angle, 
                                                   float tibia_angle, 
                                                   float position[3]);

#endif /* KINEMATICS_H */

