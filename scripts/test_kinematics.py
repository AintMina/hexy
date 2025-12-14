#!/usr/bin/env python3
"""
Kinematics Test Script
Tests leg kinematics by sending a square path and visualizing the leg using forward kinematics

Usage:
    python test_kinematics.py [options]
    
    Options:
        --leg N          Leg number (0-5, default: 0)
        --port PATH      Serial port (default: /dev/ttyACM0)
        --size SIZE      Square size in mm (default: 50)
        --delay DELAY    Movement delay in seconds (default: 2.0)
        --save FILE      Save animation frames instead of displaying
        --verbose        Show detailed command/response info
        --points-per-edge N   Number of points per square edge (default: 5, including corners)
        --square-offset OFFSET Fraction of leg reach (0.0-1.0) to center square, where 0.0 is at base and 1.0 is at max reach (default: 0.5)
        --adc-interval MS   ADC reading interval in milliseconds (default: use device default)
        --adc-average COUNT ADC averaging count (1-255, default: use device default)
        --adc-usb-log BOOL  Enable ADC USB logging (true/false/1/0, default: use device default)
        --adc-angle-conversion BOOL Enable/disable ADC angle conversion (true/false/1/0, default: use device default)
"""

import serial
import struct
import sys
import time
import argparse
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from mpl_toolkits.mplot3d import Axes3D
from pathlib import Path
from parse_header import get_message_constants

# Set dark theme style
plt.style.use('dark_background')

# Get constants from header file
_constants = get_message_constants()
PREFIX = _constants['PREFIX']
ID = _constants['ID']
COMMANDS = _constants['commands']

NUM_LEGS = 6
NUM_SERVO_CHANNELS = 18

# Leg configurations (from leg_config.c)
# Format: (x, y, z, rotation, coxa_length, femur_length, tibia_length, servo_coxa, servo_femur, servo_tibia)
LEG_CONFIGS = [
    (-74.0, 128.17, 0.0, 2.0 * np.pi / 3.0, 65, 120, 200, 0, 1, 2),
    (-115.0, 0.0, 0.0, np.pi, 65, 120, 200, 3, 4, 5),
    (-74.0, -128.17, 0.0, 4.0 * np.pi / 3.0, 65, 120, 200, 6, 7, 8),
    (74.0, -128.17, 0.0, 5.0 * np.pi / 3.0, 65, 120, 200, 9, 10, 11),
    (115.0, 0.0, 0.0, 0.0, 65, 120, 200, 12, 13, 14),
    (74.0, 128.17, 0.0, np.pi / 3.0, 65, 120, 200, 15, 16, 17),
]

def calculate_crc(prefix, length, id_val, command, data_bytes):
    """Calculate CRC for command message - matches C implementation exactly"""
    sum_bytes = prefix + length + id_val + command
    for byte in data_bytes[:length]:
        sum_bytes += byte
    crc = (0x100 - (sum_bytes & 0xFF)) & 0xFF
    return crc

def create_leg_xyz_message(leg_num, x, y, z):
    """
    Create a LEG_X_XYZ command message
    
    Args:
        leg_num: Leg number (0-5)
        x, y, z: Position coordinates in mm (floats)
    
    Returns:
        bytes: Packed message ready to send
    """
    if leg_num < 0 or leg_num >= NUM_LEGS:
        raise ValueError(f"Invalid leg number: {leg_num}")
    
    # Command: LEG_1_XYZ = 35, LEG_2_XYZ = 36, etc.
    command = COMMANDS.get('LEG_1_XYZ', 35) + leg_num
    
    # Pack data: 3 floats (12 bytes)
    data_bytes = []
    data_bytes.extend(struct.pack('<f', float(x)))
    data_bytes.extend(struct.pack('<f', float(y)))
    data_bytes.extend(struct.pack('<f', float(z)))
    
    length = len(data_bytes)
    
    # Calculate CRC
    crc = calculate_crc(PREFIX, length, ID, command, data_bytes)
    
    # Build message: prefix + length + id + command + data + crc
    message = struct.pack('B B B B', PREFIX, length, ID, command)
    message += bytes(data_bytes)
    message += struct.pack('B', crc)
    
    return message

def create_get_servo_angles_message():
    """
    Create a GET_SERVO_ANGLES command message
    
    Returns:
        bytes: Packed message ready to send
    """
    command = COMMANDS.get('GET_SERVO_ANGLES', 60)
    length = 0
    data_bytes = []
    
    # Calculate CRC
    crc = calculate_crc(PREFIX, length, ID, command, data_bytes)
    
    # Build message: prefix + length + id + command + crc
    message = struct.pack('B B B B B', PREFIX, length, ID, command, crc)
    
    return message

def create_legs_adc_message(enable):
    """
    Create a LEGS_ADC command message to enable/disable ADC thread
    
    Args:
        enable: True to enable, False to disable
    
    Returns:
        bytes: Packed message ready to send
    """
    command = COMMANDS.get('LEGS_ADC', 20)
    length = 1
    data_bytes = [1 if enable else 0]
    
    # Calculate CRC
    crc = calculate_crc(PREFIX, length, ID, command, data_bytes)
    
    # Build message: prefix + length + id + command + data + crc
    message = struct.pack('B B B B B B', PREFIX, length, ID, command, data_bytes[0], crc)
    
    return message

def create_set_adc_interval_message(interval_ms):
    """
    Create a SET_ADC_INTERVAL command message
    
    Args:
        interval_ms: uint32_t interval in milliseconds
    
    Returns:
        bytes: Packed message ready to send
    """
    command = COMMANDS.get('SET_ADC_INTERVAL', 62)
    length = 4  # Four bytes of data (uint32_t)
    data_bytes = list(struct.pack('<I', interval_ms))
    
    # Calculate CRC
    crc = calculate_crc(PREFIX, length, ID, command, data_bytes)
    
    # Build message: prefix + length + id + command + data + crc
    message = struct.pack('B B B B', PREFIX, length, ID, command)
    message += bytes(data_bytes)
    message += struct.pack('B', crc)
    
    return message

def create_set_adc_average_count_message(count):
    """
    Create a SET_ADC_AVERAGE_COUNT command message
    
    Args:
        count: uint8_t number of samples to average (1-255)
    
    Returns:
        bytes: Packed message ready to send
    """
    command = COMMANDS.get('SET_ADC_AVERAGE_COUNT', 63)
    length = 1  # One byte of data
    data_bytes = [count]
    
    # Calculate CRC
    crc = calculate_crc(PREFIX, length, ID, command, data_bytes)
    
    # Build message: prefix + length + id + command + data + crc
    message = struct.pack('B B B B B B', PREFIX, length, ID, command, data_bytes[0], crc)
    
    return message

def create_set_adc_usb_log_message(enable):
    """
    Create a SET_ADC_USB_LOG command message
    
    Args:
        enable: True to enable, False to disable
    
    Returns:
        bytes: Packed message ready to send
    """
    command = COMMANDS.get('SET_ADC_USB_LOG', 64)
    length = 1
    data_bytes = [1 if enable else 0]
    
    # Calculate CRC
    crc = calculate_crc(PREFIX, length, ID, command, data_bytes)
    
    # Build message: prefix + length + id + command + data + crc
    message = struct.pack('B B B B B B', PREFIX, length, ID, command, data_bytes[0], crc)
    
    return message

def create_set_adc_angle_conversion_message(enable):
    """
    Create a SET_ADC_ANGLE_CONVERSION command message
    
    Args:
        enable: True to enable, False to disable
    
    Returns:
        bytes: Packed message ready to send
    """
    command = COMMANDS.get('SET_ADC_ANGLE_CONVERSION', 65)
    length = 1
    data_bytes = [1 if enable else 0]
    
    # Calculate CRC
    crc = calculate_crc(PREFIX, length, ID, command, data_bytes)
    
    # Build message: prefix + length + id + command + data + crc
    message = struct.pack('B B B B B B', PREFIX, length, ID, command, data_bytes[0], crc)
    
    return message

def create_get_adc_values_message():
    """
    Create a GET_ADC_VALUES command message
    
    Returns:
        bytes: Packed message ready to send
    """
    command = COMMANDS.get('GET_ADC_VALUES', 78)
    length = 0
    data_bytes = []
    
    # Calculate CRC
    crc = calculate_crc(PREFIX, length, ID, command, data_bytes)
    
    # Build message: prefix + length + id + command + crc
    message = struct.pack('B B B B B', PREFIX, length, ID, command, crc)
    
    return message

def parse_adc_values_response(data_bytes):
    """
    Parse GET_ADC_VALUES response
    Format: 18 floats (72 bytes)
    
    Returns:
        list: 18 ADC values in radians, or None if invalid
    """
    if len(data_bytes) < 72:
        return None
    
    adc_values = []
    for i in range(NUM_SERVO_CHANNELS):
        offset = i * 4
        value_bytes = bytes(data_bytes[offset:offset+4])
        value = struct.unpack('<f', value_bytes)[0]
        adc_values.append(value)
    
    return adc_values

def parse_message(data):
    """
    Parse a command message from received data
    
    Returns:
        tuple: (prefix, length, id_val, command, data_bytes, crc) or None if invalid
    """
    if len(data) < 5:  # Minimum: prefix + length + id + command + crc
        return None
    
    prefix = data[0]
    length = data[1]
    id_val = data[2]
    command = data[3]
    
    # Check prefix
    if prefix != PREFIX:
        return None
    
    # Check message length
    expected_length = 4 + length + 1  # prefix + length + id + command + data + crc
    if len(data) < expected_length:
        return None
    
    # Extract data and CRC
    data_bytes = list(data[4:4+length])
    crc = data[expected_length - 1]
    
    # Verify CRC
    calculated_crc = calculate_crc(prefix, length, id_val, command, data_bytes)
    if calculated_crc != crc:
        return None
    
    # Verify ID
    if id_val != ID:
        return None
    
    return (prefix, length, id_val, command, data_bytes, crc)

def read_response(ser, timeout=3.0, expected_command=None):
    """
    Read and parse a response message from serial port
    
    Args:
        ser: Serial port object
        timeout: Timeout in seconds
        expected_command: Optional command number to wait for (filters out other commands)
    
    Returns:
        tuple: (command, data_bytes) or (None, None) if no valid message found
    """
    start_time = time.time()
    rx_buffer = bytearray()
    
    while (time.time() - start_time) < timeout:
        # Read available data with error handling
        try:
            if ser.in_waiting > 0:
                new_data = ser.read(ser.in_waiting)
                rx_buffer.extend(new_data)
        except (OSError, serial.SerialException) as e:
            # Serial port error - return None
            return (None, None)
        
        # Try to parse messages from buffer
        while len(rx_buffer) >= 4:
            # Look for PREFIX
            if rx_buffer[0] != PREFIX:
                # Skip until we find PREFIX
                try:
                    prefix_idx = rx_buffer.index(PREFIX, 1)
                    rx_buffer = rx_buffer[prefix_idx:]
                except ValueError:
                    # No PREFIX found, clear buffer and wait for more
                    try:
                        if ser.in_waiting == 0 and (time.time() - start_time) > 0.5:
                            # No more data coming, give up
                            return (None, None)
                    except (OSError, serial.SerialException):
                        # Serial port error - return None
                        return (None, None)
                    break
            
            # Check if we have enough data for at least the header
            if len(rx_buffer) < 4:
                break
            
            length = rx_buffer[1]
            total_size = 4 + length + 1  # prefix + length + id + command + data + crc
            
            # Check if we have a complete message
            if len(rx_buffer) < total_size:
                # Not enough data yet, wait for more
                try:
                    if ser.in_waiting == 0 and (time.time() - start_time) > 0.5:
                        # No more data coming, give up
                        return (None, None)
                except (OSError, serial.SerialException):
                    # Serial port error - return None
                    return (None, None)
                break
            
            # We have a complete message, try to parse it
            message_data = bytes(rx_buffer[:total_size])
            parsed = parse_message(message_data)
            
            if parsed:
                command = parsed[3]
                data_bytes = parsed[4]
                
                # If we're expecting a specific command, filter out others
                if expected_command is not None:
                    if command == expected_command:
                        # This is the command we're waiting for!
                        rx_buffer = rx_buffer[total_size:]
                        return (command, data_bytes)
                    else:
                        # Not the command we want, skip it and continue
                        rx_buffer = rx_buffer[total_size:]
                        continue
                else:
                    # Return any valid message
                    rx_buffer = rx_buffer[total_size:]
                    return (command, data_bytes)
            else:
                # Invalid message, skip the prefix and try again
                rx_buffer = rx_buffer[1:]
        
        time.sleep(0.01)
    
    return (None, None)

def parse_servo_angles_response(data_bytes):
    """
    Parse GET_SERVO_ANGLES response
    Format: 18 floats (72 bytes)
    
    Returns:
        list: 18 servo angles in radians, or None if invalid
    """
    if len(data_bytes) < 72:
        return None
    
    angles = []
    for i in range(NUM_SERVO_CHANNELS):
        offset = i * 4
        angle_bytes = bytes(data_bytes[offset:offset+4])
        angle = struct.unpack('<f', angle_bytes)[0]
        angles.append(angle)
    
    return angles

def forward_kinematics(leg_num, coxa_angle, femur_angle, tibia_angle):
    """
    Calculate forward kinematics for a leg
    
    Args:
        leg_num: Leg number (0-5)
        coxa_angle: Coxa angle in radians (relative to leg rotation offset)
        femur_angle: Femur angle in radians
        tibia_angle: Tibia angle in radians
    
    Returns:
        tuple: (end_effector_pos, joint_positions)
            end_effector_pos: [x, y, z] end-effector position
            joint_positions: dict with 'coxa', 'femur', 'tibia', 'end_effector' positions
    """
    if leg_num < 0 or leg_num >= NUM_LEGS:
        raise ValueError(f"Invalid leg number: {leg_num}")
    
    config = LEG_CONFIGS[leg_num]
    base_x, base_y, base_z = config[0], config[1], config[2]
    rotation = config[3]  # Leg rotation offset
    coxa_length, femur_length, tibia_length = config[4], config[5], config[6]
    
    # Coxa joint is at base position
    coxa_pos = np.array([base_x, base_y, base_z])
    
    # Note: coxa_angle is relative to leg rotation, so add leg rotation for global coordinates
    coxa_angle_global = coxa_angle + rotation
    
    # Calculate position after coxa joint (in XY plane)
    coxa_x = coxa_length * np.cos(coxa_angle_global)
    coxa_y = coxa_length * np.sin(coxa_angle_global)
    coxa_end = coxa_pos + np.array([coxa_x, coxa_y, 0.0])
    
    # Calculate position after femur joint (relative to coxa end)
    femur_x = femur_length * np.cos(femur_angle) * np.cos(coxa_angle_global)
    femur_y = femur_length * np.cos(femur_angle) * np.sin(coxa_angle_global)
    femur_z = femur_length * np.sin(femur_angle)
    femur_end = coxa_end + np.array([femur_x, femur_y, femur_z])
    
    # Calculate position after tibia joint (relative to femur end)
    tibia_x = tibia_length * np.cos(femur_angle + tibia_angle) * np.cos(coxa_angle_global)
    tibia_y = tibia_length * np.cos(femur_angle + tibia_angle) * np.sin(coxa_angle_global)
    tibia_z = tibia_length * np.sin(femur_angle + tibia_angle)
    end_effector_pos = femur_end + np.array([tibia_x, tibia_y, tibia_z])
    
    joint_positions = {
        'coxa': coxa_pos,
        'femur': coxa_end,
        'tibia': femur_end,
        'end_effector': end_effector_pos
    }
    
    return end_effector_pos, joint_positions

def generate_square_path(leg_num, size, reach_fraction=0.5, points_per_edge=5):
    """
    Generate a square path in a plane perpendicular to the leg's extension direction,
    rotated to match the leg's rotation angle
    
    Args:
        leg_num: Leg number (0-5)
        size: Square size in mm
        reach_fraction: Fraction of leg reach (0.0 to 1.0) where 0.0 is at base, 1.0 is at max reach
        points_per_edge: Number of points per edge (default: 5, including corners)
    
    Returns:
        list: List of points [x, y, z] forming a square path rotated to match leg orientation
    """
    config = LEG_CONFIGS[leg_num]
    base_x, base_y, base_z = config[0], config[1], config[2]
    rotation = config[3]
    coxa_length, femur_length, tibia_length = config[4], config[5], config[6]
    
    # Calculate leg's extension direction (radial from center)
    # The leg extends outward from the center in the direction of its rotation
    radial_dir = np.array([np.cos(rotation), np.sin(rotation), 0.0])
    
    # Calculate total leg reach (coxa + femur + tibia)
    total_reach = coxa_length + femur_length + tibia_length
    
    # Calculate reach distance based on fraction (0.0 = at base, 1.0 = at max reach)
    # When the leg forms a square perpendicular to its extension direction, it's not
    # fully extended, so we need to account for the actual reachable distance.
    # The actual distance from base to end-effector when forming a square is less
    # than the theoretical maximum. We approximate this by using the reach fraction
    # directly on the total reach, but the actual working distance accounts for
    # the leg's configuration when forming the square.
    # 
    # The square center should be at a distance that the leg can actually reach
    # when forming that square shape. Since the square is perpendicular to the
    # leg's extension, the actual distance is approximately:
    # reach_distance = coxa_length + reach_fraction * (femur_length + tibia_length)
    # This accounts for the coxa always being extended, and the femur+tibia
    # being at the specified fraction of their combined reach.
    reach_distance = coxa_length + reach_fraction * (femur_length + tibia_length)
    
    # Center of square is along the leg's extension direction from the base
    # This accounts for the leg's base offset
    center = np.array([base_x, base_y, base_z]) + radial_dir * reach_distance
    
    # Generate square in a plane perpendicular to the leg's extension direction
    # The square is vertical (Z varies) and rotated to match the leg's rotation
    half_size = size / 2.0
    
    # Define 4 corners in local coordinate system (before rotation)
    # In local coords: X_local varies along leg's extension, Y_local varies perpendicular, Z varies vertically
    # We want the square to be perpendicular to the leg, so Y_local and Z vary
    local_corners = [
        np.array([0, -half_size, -half_size]),  # Bottom-left (in local YZ plane)
        np.array([0, +half_size, -half_size]),  # Bottom-right
        np.array([0, +half_size, +half_size]),  # Top-right
        np.array([0, -half_size, +half_size]),  # Top-left
    ]
    
    # Rotate the square to match the leg's rotation
    # Rotation matrix around Z-axis by the leg's rotation angle
    cos_r = np.cos(rotation)
    sin_r = np.sin(rotation)
    rotation_matrix = np.array([
        [cos_r, -sin_r, 0],
        [sin_r,  cos_r, 0],
        [0,      0,     1]
    ])
    
    # Transform corners to world coordinates
    # First rotate, then translate to center
    corner_bottom_left = center + rotation_matrix @ local_corners[0]
    corner_bottom_right = center + rotation_matrix @ local_corners[1]
    corner_top_right = center + rotation_matrix @ local_corners[2]
    corner_top_left = center + rotation_matrix @ local_corners[3]
    
    # Generate points along each edge with interpolation
    points = []
    
    # Edge 1: bottom-left to bottom-right
    for i in range(points_per_edge):
        t = i / (points_per_edge - 1) if points_per_edge > 1 else 0
        point = corner_bottom_left + t * (corner_bottom_right - corner_bottom_left)
        points.append(point)
    
    # Edge 2: bottom-right to top-right (skip first point to avoid duplicate)
    for i in range(1, points_per_edge):
        t = i / (points_per_edge - 1) if points_per_edge > 1 else 0
        point = corner_bottom_right + t * (corner_top_right - corner_bottom_right)
        points.append(point)
    
    # Edge 3: top-right to top-left (skip first point to avoid duplicate)
    for i in range(1, points_per_edge):
        t = i / (points_per_edge - 1) if points_per_edge > 1 else 0
        point = corner_top_right + t * (corner_top_left - corner_top_right)
        points.append(point)
    
    # Edge 4: top-left to bottom-left (skip first point to avoid duplicate, and last to close loop)
    for i in range(1, points_per_edge - 1):
        t = i / (points_per_edge - 1) if points_per_edge > 1 else 0
        point = corner_top_left + t * (corner_bottom_left - corner_top_left)
        points.append(point)
    
    # Add return to start (first point again) to close the loop
    points.append(points[0])
    
    return points

def collect_leg_data(leg_num, square_points, ser, delay=2.0, verbose=False):
    """
    Collect leg data by sending commands and reading servo angles
    
    Args:
        leg_num: Leg number (0-5)
        square_points: List of [x, y, z] points to visit
        ser: Serial port object
        delay: Delay between movements in seconds
        verbose: Show detailed info
    
    Returns:
        list: List of joint_positions dictionaries for each point
    """
    config = LEG_CONFIGS[leg_num]
    all_joint_positions = []
    
    # Process each square point
    for i, target_point in enumerate(square_points):
        if verbose:
            print(f"\nPoint {i+1}/{len(square_points)}: [{target_point[0]:.2f}, {target_point[1]:.2f}, {target_point[2]:.2f}]")
        
        # Send leg position command
        try:
            message = create_leg_xyz_message(leg_num, target_point[0], target_point[1], target_point[2])
            ser.write(message)
            ser.flush()
        except (OSError, serial.SerialException) as e:
            print(f"  Error sending LEG_{leg_num+1}_XYZ command: {e}")
            continue
        
        if verbose:
            print(f"  Sent LEG_{leg_num+1}_XYZ command")
        
        # Wait for movement
        time.sleep(delay)
        
        # Clear input buffer to avoid reading old messages
        try:
            ser.reset_input_buffer()
            time.sleep(0.1)  # Small delay after clearing
        except (OSError, serial.SerialException) as e:
            print(f"  Warning: Could not clear input buffer: {e}")
            time.sleep(0.1)
        
        # Request servo angles
        try:
            get_angles_msg = create_get_servo_angles_message()
            ser.write(get_angles_msg)
            ser.flush()
        except (OSError, serial.SerialException) as e:
            print(f"  Error requesting servo angles: {e}")
            continue
        
        if verbose:
            print(f"  Requested servo angles")
        
        # Read response - filter for GET_SERVO_ANGLES command
        expected_cmd = COMMANDS.get('GET_SERVO_ANGLES', 60)
        command, data_bytes = read_response(ser, timeout=3.0, expected_command=expected_cmd)
        
        if command is None or data_bytes is None:
            print(f"  Warning: No GET_SERVO_ANGLES response received, skipping point {i+1}")
            continue
        
        # Parse servo angles
        all_angles = parse_servo_angles_response(data_bytes)
        if all_angles is None:
            print(f"  Warning: Failed to parse servo angles (got {len(data_bytes)} bytes)")
            continue
        
        # Get angles for this leg
        servo_coxa, servo_femur, servo_tibia = config[7], config[8], config[9]
        coxa_angle = all_angles[servo_coxa]
        femur_angle = all_angles[servo_femur]
        tibia_angle = all_angles[servo_tibia]
        
        if verbose:
            print(f"  Angles: coxa={coxa_angle:.3f}, femur={femur_angle:.3f}, tibia={tibia_angle:.3f}")
            # Debug coxa angle calculation
            rel_x = target_point[0] - config[0]
            rel_y = target_point[1] - config[1]
            atan2_result = np.arctan2(rel_y, rel_x)
            expected_coxa = atan2_result - config[3]
            print(f"  Target position: [{target_point[0]:.2f}, {target_point[1]:.2f}, {target_point[2]:.2f}]")
            print(f"  Leg base: [{config[0]:.2f}, {config[1]:.2f}, {config[2]:.2f}]")
            print(f"  Relative position: [{rel_x:.2f}, {rel_y:.2f}]")
            print(f"  atan2(rel_y, rel_x) = {atan2_result:.3f} rad ({np.degrees(atan2_result):.1f}°)")
            print(f"  Leg rotation offset: {config[3]:.3f} rad ({np.degrees(config[3]):.1f}°)")
            print(f"  Expected coxa angle: {expected_coxa:.3f} rad ({np.degrees(expected_coxa):.1f}°)")
            print(f"  Actual coxa angle: {coxa_angle:.3f} rad ({np.degrees(coxa_angle):.1f}°)")
            print(f"  Difference: {coxa_angle - expected_coxa:.3f} rad ({np.degrees(coxa_angle - expected_coxa):.1f}°)")
        
        # Calculate forward kinematics
        end_effector_pos, joint_positions = forward_kinematics(leg_num, coxa_angle, femur_angle, tibia_angle)
        
        if verbose:
            # Verify segment lengths
            coxa_pos = joint_positions['coxa']
            femur_pos = joint_positions['femur']
            tibia_pos = joint_positions['tibia']
            coxa_len = np.linalg.norm(femur_pos - coxa_pos)
            femur_len = np.linalg.norm(tibia_pos - femur_pos)
            tibia_len = np.linalg.norm(end_effector_pos - tibia_pos)
            print(f"  Segment lengths: coxa={coxa_len:.2f}, femur={femur_len:.2f}, tibia={tibia_len:.2f}")
            print(f"  Expected: coxa=65.00, femur=120.00, tibia=200.00")
            print(f"  End-effector: [{end_effector_pos[0]:.2f}, {end_effector_pos[1]:.2f}, {end_effector_pos[2]:.2f}]")
        
        # Request ADC values for ghost leg (same pattern as servo angles)
        ghost_joint_positions = None
        
        # Request ADC values
        get_adc_msg = create_get_adc_values_message()
        ser.write(get_adc_msg)
        ser.flush()
        
        if get_adc_msg is not None:
            if verbose:
                print(f"  Requested ADC values")
            
            # Read ADC response - filter for GET_ADC_VALUES command
            expected_adc_cmd = COMMANDS.get('GET_ADC_VALUES', 78)
            adc_command, adc_data_bytes = read_response(ser, timeout=3.0, expected_command=expected_adc_cmd)
        else:
            adc_command, adc_data_bytes = None, None
        
        if adc_command is not None and adc_data_bytes is not None:
            # Parse ADC values
            if verbose:
                print(f"  Received ADC response: {len(adc_data_bytes)} bytes")
            adc_values = parse_adc_values_response(adc_data_bytes)
            if adc_values is not None:
                if verbose:
                    print(f"  Parsed {len(adc_values)} ADC values")
                    print(f"  First few ADC values: {[f'{v:.3f}' for v in adc_values[:6]]}")
                # Get ADC angles for this leg
                adc_coxa_angle = adc_values[servo_coxa]
                adc_femur_angle = adc_values[servo_femur]
                adc_tibia_angle = adc_values[servo_tibia]
                
                if verbose:
                    print(f"  ADC angles for leg {leg_num}: coxa={adc_coxa_angle:.3f}, femur={adc_femur_angle:.3f}, tibia={adc_tibia_angle:.3f}")
                
                # Calculate forward kinematics for ghost leg
                ghost_end_effector, ghost_joint_positions = forward_kinematics(
                    leg_num, adc_coxa_angle, adc_femur_angle, adc_tibia_angle)
                
                if verbose:
                    print(f"  Ghost end-effector: [{ghost_end_effector[0]:.2f}, {ghost_end_effector[1]:.2f}, {ghost_end_effector[2]:.2f}]")
        # If ADC request fails, ghost_joint_positions remains None and we continue
        
        # Store for animation (include ghost leg data)
        all_joint_positions.append({
            'actual': joint_positions,
            'ghost': ghost_joint_positions
        })
    
    return all_joint_positions

def move_to_starting_position(leg_num, starting_point, ser, delay=3.0, verbose=False):
    """
    Move leg to starting position before beginning data collection
    
    Args:
        leg_num: Leg number (0-5)
        starting_point: [x, y, z] starting position
        ser: Serial port object
        delay: Delay to wait for movement to complete in seconds
        verbose: Show detailed info
    """
    if verbose:
        print(f"\nMoving leg {leg_num + 1} to starting position: [{starting_point[0]:.2f}, {starting_point[1]:.2f}, {starting_point[2]:.2f}]")
    else:
        print(f"\nMoving leg {leg_num + 1} to starting position...")
    
    # Send leg position command
    try:
        message = create_leg_xyz_message(leg_num, starting_point[0], starting_point[1], starting_point[2])
        ser.write(message)
        ser.flush()
    except (OSError, serial.SerialException) as e:
        print(f"Error sending LEG_{leg_num+1}_XYZ command to starting position: {e}")
        return False
    
    if verbose:
        print(f"  Sent LEG_{leg_num+1}_XYZ command to starting position")
    
    # Wait for movement to complete
    if verbose:
        print(f"  Waiting {delay} seconds for movement to complete...")
    time.sleep(delay)
    
    if verbose:
        print("  Starting position reached")
    
    return True

def animate_leg(leg_num, square_points, ser, delay=2.0, verbose=False, save_path=None, playback_speed=0.1, gif_path=None):
    """
    Animate leg movement through square path
    
    Args:
        leg_num: Leg number (0-5)
        square_points: List of [x, y, z] points to visit
        ser: Serial port object
        delay: Delay between movements in seconds (for data collection)
        verbose: Show detailed info
        save_path: Optional path to save frames
        playback_speed: Delay between animation frames in seconds (default: 0.1)
        gif_path: Optional path to save GIF animation
    """
    config = LEG_CONFIGS[leg_num]
    
    # Move to starting position (first point of square path) before data collection
    if len(square_points) > 0:
        starting_point = square_points[0]
        if not move_to_starting_position(leg_num, starting_point, ser, delay=max(delay * 1.5, 3.0), verbose=verbose):
            print("Warning: Failed to move to starting position, continuing anyway...")
    
    print("\nCollecting data from robot...")
    # First, collect all data
    all_joint_positions = collect_leg_data(leg_num, square_points, ser, delay, verbose)
    
    if len(all_joint_positions) == 0:
        print("Error: No data collected!")
        return
    
    print(f"\nCollected {len(all_joint_positions)} data points. Starting animation playback...")
    
    # Create 3D plot
    fig = plt.figure(figsize=(14, 10), facecolor='#1e1e1e')
    ax = fig.add_subplot(111, projection='3d')
    ax.set_facecolor('#1e1e1e')
    
    # Set axis labels
    ax.set_xlabel('X (mm)', color='#ffffff', fontsize=12, fontweight='bold')
    ax.set_ylabel('Y (mm)', color='#ffffff', fontsize=12, fontweight='bold')
    ax.set_zlabel('Z (mm)', color='#ffffff', fontsize=12, fontweight='bold')
    
    # Set title
    ax.set_title(f'Leg {leg_num + 1} Kinematics Test - Animation Playback', 
                 color='#ffffff', fontsize=14, fontweight='bold', pad=20)
    
    # Customize grid and spines
    ax.grid(True, color='#666666', linestyle='--', linewidth=0.5, alpha=0.25)
    # Set grid color for each axis in 3D plot
    ax.xaxis._axinfo['grid']['color'] = '#666666'
    ax.xaxis._axinfo['grid']['alpha'] = 0.25
    ax.yaxis._axinfo['grid']['color'] = '#666666'
    ax.yaxis._axinfo['grid']['alpha'] = 0.25
    ax.zaxis._axinfo['grid']['color'] = '#666666'
    ax.zaxis._axinfo['grid']['alpha'] = 0.25
    ax.xaxis.pane.fill = False
    ax.yaxis.pane.fill = False
    ax.zaxis.pane.fill = False
    ax.xaxis.pane.set_edgecolor('#555555')
    ax.yaxis.pane.set_edgecolor('#555555')
    ax.zaxis.pane.set_edgecolor('#555555')
    
    # Customize ticks
    ax.tick_params(colors='#cccccc', labelsize=10)
    
    # Draw robot base - all 6 leg base positions from LEG_CONFIGS
    base_positions = []
    for leg_cfg in LEG_CONFIGS:
        base_positions.append([leg_cfg[0], leg_cfg[1], leg_cfg[2]])  # x, y, z
    
    base_array = np.array(base_positions)
    
    # Draw base positions as markers
    ax.scatter(base_array[:, 0], base_array[:, 1], base_array[:, 2], 
               color='#666666', s=80, marker='o', alpha=0.6, label='Leg Bases', edgecolors='none')
    
    # Connect base positions with lines to show robot body structure
    # Connect in order: 0->1->2->3->4->5->0 (hexagon pattern)
    base_connection_order = [0, 1, 2, 3, 4, 5, 0]  # Close the loop
    for i in range(len(base_connection_order) - 1):
        idx1 = base_connection_order[i]
        idx2 = base_connection_order[i + 1]
        ax.plot([base_array[idx1, 0], base_array[idx2, 0]], 
                [base_array[idx1, 1], base_array[idx2, 1]], 
                [base_array[idx1, 2], base_array[idx2, 2]],
                color='#888888', linewidth=2.0, alpha=0.6, linestyle='-')
    
    # Highlight the current leg's base position
    current_base = np.array([config[0], config[1], config[2]])
    ax.scatter([current_base[0]], [current_base[1]], [current_base[2]], 
               color='#888888', s=90, marker='o', alpha=0.7, label='Current Leg Base', 
               edgecolors='none')
    
    # Draw square path (persistent)
    square_array = np.array(square_points)
    path_line, = ax.plot(square_array[:, 0], square_array[:, 1], square_array[:, 2], 
                         color='#00ff00', linewidth=2.0, alpha=0.5, linestyle='--', label='Target Path')
    
    # Calculate axis limits based on all data (end-effector, joints, and base)
    # Handle new data structure with 'actual' and 'ghost' keys
    all_x = []
    all_y = []
    all_z = []
    
    for jp_data in all_joint_positions:
        if isinstance(jp_data, dict) and 'actual' in jp_data:
            # New structure with actual and ghost
            jp = jp_data['actual']
            all_x.append(jp['end_effector'][0])
            all_y.append(jp['end_effector'][1])
            all_z.append(jp['end_effector'][2])
            all_x.extend([jp['coxa'][0], jp['femur'][0], jp['tibia'][0]])
            all_y.extend([jp['coxa'][1], jp['femur'][1], jp['tibia'][1]])
            all_z.extend([jp['coxa'][2], jp['femur'][2], jp['tibia'][2]])
            
            # Include ghost leg if available
            if jp_data.get('ghost') is not None:
                ghost_jp = jp_data['ghost']
                all_x.append(ghost_jp['end_effector'][0])
                all_y.append(ghost_jp['end_effector'][1])
                all_z.append(ghost_jp['end_effector'][2])
                all_x.extend([ghost_jp['coxa'][0], ghost_jp['femur'][0], ghost_jp['tibia'][0]])
                all_y.extend([ghost_jp['coxa'][1], ghost_jp['femur'][1], ghost_jp['tibia'][1]])
                all_z.extend([ghost_jp['coxa'][2], ghost_jp['femur'][2], ghost_jp['tibia'][2]])
        else:
            # Old structure (backward compatibility)
            all_x.append(jp_data['end_effector'][0])
            all_y.append(jp_data['end_effector'][1])
            all_z.append(jp_data['end_effector'][2])
            all_x.extend([jp_data['coxa'][0], jp_data['femur'][0], jp_data['tibia'][0]])
            all_y.extend([jp_data['coxa'][1], jp_data['femur'][1], jp_data['tibia'][1]])
            all_z.extend([jp_data['coxa'][2], jp_data['femur'][2], jp_data['tibia'][2]])
    
    # Include all base positions
    all_x.extend(base_array[:, 0].tolist())
    all_y.extend(base_array[:, 1].tolist())
    all_z.extend(base_array[:, 2].tolist())
    
    # Calculate centers and ranges for each axis
    center_x = (min(all_x) + max(all_x)) / 2.0
    center_y = (min(all_y) + max(all_y)) / 2.0
    center_z = (min(all_z) + max(all_z)) / 2.0
    
    range_x = max(all_x) - min(all_x)
    range_y = max(all_y) - min(all_y)
    range_z = max(all_z) - min(all_z)
    
    # Use the maximum range for all axes to ensure equal proportions
    max_range = max(range_x, range_y, range_z)
    margin = max_range * 0.1  # 10% margin
    
    # Set equal limits for all axes (same scale in all dimensions)
    half_range = max_range / 2.0 + margin
    ax.set_xlim([center_x - half_range, center_x + half_range])
    ax.set_ylim([center_y - half_range, center_y + half_range])
    ax.set_zlim([center_z - half_range, center_z + half_range])
    
    # Set equal aspect ratio to maintain proportions
    ax.set_box_aspect([1, 1, 1])
    
    # Draw complete actual path once (all end-effector positions)
    all_end_effector_positions = []
    all_ghost_end_effector_positions = []
    for jp_data in all_joint_positions:
        if isinstance(jp_data, dict) and 'actual' in jp_data:
            all_end_effector_positions.append(jp_data['actual']['end_effector'])
            if jp_data.get('ghost') is not None:
                all_ghost_end_effector_positions.append(jp_data['ghost']['end_effector'])
        else:
            all_end_effector_positions.append(jp_data['end_effector'])
    
    if len(all_end_effector_positions) > 0:
        path_array = np.array(all_end_effector_positions)
        ax.plot(path_array[:, 0], path_array[:, 1], path_array[:, 2],
                color='#ff8800', linewidth=2.5, alpha=0.8, linestyle='-', label='Actual Path')
    
    if len(all_ghost_end_effector_positions) > 0:
        ghost_path_array = np.array(all_ghost_end_effector_positions)
        ax.plot(ghost_path_array[:, 0], ghost_path_array[:, 1], ghost_path_array[:, 2],
                color='#8888ff', linewidth=2.0, alpha=0.6, linestyle=':', label='Ghost Path')
    
    # Initialize plot objects for animation (reused, not recreated each frame)
    leg_line1, = ax.plot([], [], [], color='#00aaff', linewidth=3.5, alpha=0.9)
    leg_line2, = ax.plot([], [], [], color='#ffaa00', linewidth=3.5, alpha=0.9)
    leg_line3, = ax.plot([], [], [], color='#ff00aa', linewidth=3.5, alpha=0.9)
    
    # Initialize ghost leg plot objects (semi-transparent)
    ghost_leg_line1, = ax.plot([], [], [], color='#8888ff', linewidth=6.0, alpha=0.4, linestyle='--')
    ghost_leg_line2, = ax.plot([], [], [], color='#8888ff', linewidth=6.0, alpha=0.4, linestyle='--')
    ghost_leg_line3, = ax.plot([], [], [], color='#8888ff', linewidth=6.0, alpha=0.4, linestyle='--')
    
    # Initialize joint markers (empty initially)
    femur_scatter = ax.scatter([], [], [], color='#ffffff', s=60, marker='o', 
                               edgecolors='none', zorder=10)
    tibia_scatter = ax.scatter([], [], [], color='#ffffff', s=60, marker='o',
                               edgecolors='none', zorder=10)
    end_scatter = ax.scatter([], [], [], color='#ffffff', s=70, marker='o', 
                            edgecolors='none', zorder=10, label='End-effector')
    
    # Store data for animation function
    animation_data = {
        'joint_positions': all_joint_positions,
        'leg_line1': leg_line1,
        'leg_line2': leg_line2,
        'leg_line3': leg_line3,
        'ghost_leg_line1': ghost_leg_line1,
        'ghost_leg_line2': ghost_leg_line2,
        'ghost_leg_line3': ghost_leg_line3,
        'femur_scatter': femur_scatter,
        'tibia_scatter': tibia_scatter,
        'end_scatter': end_scatter,
        'save_path': save_path,
        'frame_count': 0
    }
    
    def animate_frame(frame):
        """Animation function called for each frame - smoother using FuncAnimation"""
        # Get current index (loop through data)
        i = frame % len(all_joint_positions)
        jp_data = all_joint_positions[i]
        
        # Handle new data structure
        if isinstance(jp_data, dict) and 'actual' in jp_data:
            joint_positions = jp_data['actual']
            ghost_joint_positions = jp_data.get('ghost')
        else:
            # Backward compatibility with old structure
            joint_positions = jp_data
            ghost_joint_positions = None
        
        # Get actual leg positions
        coxa_pos = joint_positions['coxa']
        femur_pos = joint_positions['femur']
        tibia_pos = joint_positions['tibia']
        end_pos = joint_positions['end_effector']
        
        # Update actual leg segments
        animation_data['leg_line1'].set_data([coxa_pos[0], femur_pos[0]], [coxa_pos[1], femur_pos[1]])
        animation_data['leg_line1'].set_3d_properties([coxa_pos[2], femur_pos[2]])
        
        animation_data['leg_line2'].set_data([femur_pos[0], tibia_pos[0]], [femur_pos[1], tibia_pos[1]])
        animation_data['leg_line2'].set_3d_properties([femur_pos[2], tibia_pos[2]])
        
        animation_data['leg_line3'].set_data([tibia_pos[0], end_pos[0]], [tibia_pos[1], end_pos[1]])
        animation_data['leg_line3'].set_3d_properties([tibia_pos[2], end_pos[2]])
        
        # Update ghost leg if available
        if ghost_joint_positions is not None:
            ghost_coxa = ghost_joint_positions['coxa']
            ghost_femur = ghost_joint_positions['femur']
            ghost_tibia = ghost_joint_positions['tibia']
            ghost_end = ghost_joint_positions['end_effector']
            
            animation_data['ghost_leg_line1'].set_data([ghost_coxa[0], ghost_femur[0]], [ghost_coxa[1], ghost_femur[1]])
            animation_data['ghost_leg_line1'].set_3d_properties([ghost_coxa[2], ghost_femur[2]])
            
            animation_data['ghost_leg_line2'].set_data([ghost_femur[0], ghost_tibia[0]], [ghost_femur[1], ghost_tibia[1]])
            animation_data['ghost_leg_line2'].set_3d_properties([ghost_femur[2], ghost_tibia[2]])
            
            animation_data['ghost_leg_line3'].set_data([ghost_tibia[0], ghost_end[0]], [ghost_tibia[1], ghost_end[1]])
            animation_data['ghost_leg_line3'].set_3d_properties([ghost_tibia[2], ghost_end[2]])
        else:
            # Hide ghost leg if not available
            animation_data['ghost_leg_line1'].set_data([], [])
            animation_data['ghost_leg_line1'].set_3d_properties([])
            animation_data['ghost_leg_line2'].set_data([], [])
            animation_data['ghost_leg_line2'].set_3d_properties([])
            animation_data['ghost_leg_line3'].set_data([], [])
            animation_data['ghost_leg_line3'].set_3d_properties([])
        
        # Update joint markers
        animation_data['femur_scatter']._offsets3d = ([femur_pos[0]], [femur_pos[1]], [femur_pos[2]])
        animation_data['tibia_scatter']._offsets3d = ([tibia_pos[0]], [tibia_pos[1]], [tibia_pos[2]])
        animation_data['end_scatter']._offsets3d = ([end_pos[0]], [end_pos[1]], [end_pos[2]])
        
        # Save frame if requested (only first loop)
        if save_path and animation_data['frame_count'] < len(all_joint_positions):
            frame_path = f"{save_path}_frame_{i:03d}.png"
            plt.savefig(frame_path, facecolor='#1e1e1e', dpi=150, bbox_inches='tight')
            animation_data['frame_count'] += 1
        
        return (leg_line1, leg_line2, leg_line3, ghost_leg_line1, ghost_leg_line2, ghost_leg_line3,
                femur_scatter, tibia_scatter, end_scatter)
    
    # Add legend before showing
    ax.legend(loc='upper right', facecolor='#2d2d2d', 
             edgecolor='#555555', labelcolor='#ffffff', framealpha=0.8,
             fontsize=9, handlelength=1.5)
    
    plt.tight_layout()
    
    # Save GIF if requested
    if gif_path:
        print(f"\nSaving GIF animation to: {gif_path}")
        print("This may take a moment...")
        try:
            # Reset frame counter for GIF
            animation_data['frame_count'] = 0
            # Create animation for GIF (one loop only for manageable file size)
            interval_ms = int(playback_speed * 1000)  # Convert to milliseconds
            anim_gif = FuncAnimation(fig, animate_frame, frames=len(all_joint_positions),
                                     interval=interval_ms, blit=False, repeat=False, cache_frame_data=False)
            fps = int(1000 / interval_ms) if interval_ms > 0 else 10
            anim_gif.save(gif_path, writer='pillow', fps=fps)
            print(f"GIF saved successfully to: {gif_path}")
            plt.close()
        except Exception as e:
            print(f"Error saving GIF: {e}")
            print("Make sure pillow is installed: pip install pillow")
            plt.close()
    else:
        # Create smooth continuous animation using matplotlib's FuncAnimation
        interval_ms = int(playback_speed * 1000)  # Convert to milliseconds
        anim = FuncAnimation(fig, animate_frame, frames=len(all_joint_positions) * 100,  # Loop many times
                             interval=interval_ms, blit=False, repeat=True, cache_frame_data=False)
        print("\nAnimation started. Close the window to exit.")
        # Show the animation (this will block until window is closed)
        plt.show()
    
    if save_path:
        final_path = f"{save_path}_final.png"
        plt.savefig(final_path, facecolor='#1e1e1e', dpi=150, bbox_inches='tight')
        print(f"\nSaved final plot to: {final_path}")

def main():
    parser = argparse.ArgumentParser(
        description='Test leg kinematics with square path',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument('--leg', type=int, default=0, choices=range(6),
                       help='Leg number (0-5, default: 0)')
    parser.add_argument('--port', type=str, default='/dev/ttyACM0',
                       help='Serial port path (default: /dev/ttyACM0)')
    parser.add_argument('--size', type=float, default=50.0,
                       help='Square size in mm (default: 50)')
    parser.add_argument('--delay', type=float, default=2.0,
                       help='Movement delay in seconds (default: 2.0)')
    parser.add_argument('--save', type=str, default=None,
                       help='Save animation frames (prefix, e.g., "kinematics_test")')
    parser.add_argument('--verbose', action='store_true',
                       help='Show detailed command/response info')
    parser.add_argument('--playback-speed', type=float, default=0.1,
                       help='Animation playback speed in seconds per frame (default: 0.1)')
    parser.add_argument('--points-per-edge', type=int, default=5,
                       help='Number of points per square edge (default: 5, including corners)')
    parser.add_argument('--square-offset', type=float, default=0.5, metavar='FRACTION',
                       help='Fraction of leg reach (0.0-1.0) to center square, where 0.0 is at base and 1.0 is at max reach (default: 0.5)')
    parser.add_argument('--adc-interval', type=int, default=None, metavar='MS',
                       help='ADC reading interval in milliseconds (default: use device default)')
    parser.add_argument('--adc-average', type=int, default=None, metavar='COUNT',
                       help='ADC averaging count (1-255, default: use device default)')
    parser.add_argument('--adc-usb-log', type=str, default=None, metavar='BOOL',
                       help='Enable ADC USB logging (true/false/1/0, default: use device default)')
    parser.add_argument('--adc-angle-conversion', type=str, default=None, metavar='BOOL',
                       help='Enable/disable ADC angle conversion (true/false/1/0, default: use device default)')
    parser.add_argument('--gif', type=str, default=None, metavar='PATH',
                       help='Save animation as GIF file (e.g., "animation.gif")')
    
    args = parser.parse_args()
    
    # Validate square offset
    if not 0.0 <= args.square_offset <= 1.0:
        print(f"Error: --square-offset must be between 0.0 and 1.0, got {args.square_offset}")
        sys.exit(1)
    
    # Validate serial port
    if not Path(args.port).exists():
        print(f"Error: Serial port not found: {args.port}")
        sys.exit(1)
    
    # Generate square path
    config = LEG_CONFIGS[args.leg]
    total_reach = config[4] + config[5] + config[6]  # coxa + femur + tibia
    actual_offset = args.square_offset * total_reach
    print(f"Generating square path for leg {args.leg + 1}...")
    square_points = generate_square_path(args.leg, args.size, reach_fraction=args.square_offset, points_per_edge=args.points_per_edge)
    print(f"Square path: {len(square_points)} points ({args.points_per_edge} points per edge, reach fraction: {args.square_offset:.2f}, actual offset: {actual_offset:.1f}mm)")
    if args.verbose:
        for i, pt in enumerate(square_points):
            print(f"  Point {i+1}: [{pt[0]:.2f}, {pt[1]:.2f}, {pt[2]:.2f}]")
    
    # Open serial port
    try:
        with serial.Serial(args.port, 115200, timeout=3) as ser:
            ser.reset_input_buffer()
            print(f"\nConnected to {args.port}")
            
            # Enable ADC thread so we can read ADC values
            print("Enabling ADC thread...")
            adc_enable_msg = create_legs_adc_message(True)
            ser.write(adc_enable_msg)
            ser.flush()
            time.sleep(0.1)
            
            # Disable ADC USB logging - we use GET_ADC_VALUES command instead
            print("Disabling ADC USB logging (using GET_ADC_VALUES command)...")
            usb_log_msg = create_set_adc_usb_log_message(False)
            ser.write(usb_log_msg)
            ser.flush()
            time.sleep(0.1)
            
            # Configure ADC settings if specified
            if args.adc_interval is not None:
                if args.adc_interval < 1:
                    print(f"Warning: ADC interval must be at least 1ms, ignoring value {args.adc_interval}")
                else:
                    print(f"Setting ADC interval to {args.adc_interval}ms...")
                    interval_msg = create_set_adc_interval_message(args.adc_interval)
                    ser.write(interval_msg)
                    ser.flush()
                    time.sleep(0.1)
            
            if args.adc_average is not None:
                if args.adc_average < 1 or args.adc_average > 255:
                    print(f"Warning: ADC average count must be 1-255, ignoring value {args.adc_average}")
                else:
                    print(f"Setting ADC average count to {args.adc_average}...")
                    average_msg = create_set_adc_average_count_message(args.adc_average)
                    ser.write(average_msg)
                    ser.flush()
                    time.sleep(0.1)
            
            if args.adc_usb_log is not None:
                # Parse boolean string
                enable_usb_log = args.adc_usb_log.lower() in ['true', '1', 'yes', 'on']
                print(f"Setting ADC USB log: {'enabled' if enable_usb_log else 'disabled'}...")
                usb_log_msg = create_set_adc_usb_log_message(enable_usb_log)
                ser.write(usb_log_msg)
                ser.flush()
                time.sleep(0.1)
            # Note: If not specified, USB logging is already disabled above
            
            if args.adc_angle_conversion is not None:
                # Parse boolean string
                enable_angle_conv = args.adc_angle_conversion.lower() in ['true', '1', 'yes', 'on']
                print(f"Setting ADC angle conversion: {'enabled' if enable_angle_conv else 'disabled'}...")
                angle_conv_msg = create_set_adc_angle_conversion_message(enable_angle_conv)
                ser.write(angle_conv_msg)
                ser.flush()
                time.sleep(0.1)
            else:
                # Default: enable angle conversion so we get angles in radians
                print("Enabling ADC angle conversion (default)...")
                angle_conv_msg = create_set_adc_angle_conversion_message(True)
                ser.write(angle_conv_msg)
                ser.flush()
                time.sleep(0.1)
            
            time.sleep(0.3)  # Give ADC thread time to start with new settings
            
            print("Starting kinematics test...\n")
            
            # Animate leg
            animate_leg(args.leg, square_points, ser, args.delay, args.verbose, args.save, args.playback_speed, args.gif)
            
    except serial.SerialException as e:
        print(f"Serial port error: {e}")
        print(f"Make sure {args.port} exists and is not in use by another program")
        sys.exit(1)
    except KeyboardInterrupt:
        print("\nInterrupted")
        sys.exit(1)

if __name__ == "__main__":
    main()

