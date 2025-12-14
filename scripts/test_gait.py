#!/usr/bin/env python3
"""
Gait Test Script
Tests gait system by sending acceleration commands and monitoring servo angles

Usage:
    python test_gait.py [options]
    
    Options:
        --legs N1,N2,...  Leg numbers to monitor (0-5, comma-separated, default: 0)
        --port PATH       Serial port (default: /dev/ttyACM0)
        --radius R        Acceleration magnitude/radius (default: 0.5)
        --period P        Circle period in seconds (default: 10.0, only used in circular mode)
        --duration D      Test duration in seconds (default: 30.0)
        --gait G          Gait type (0=TRIPOD, 1=WAVE, 2=RIPPLE, default: 0)
        --timestep MS     Gait timestep in milliseconds (default: 50)
        --sample-rate HZ  Servo angle sampling rate in Hz (default: 10)
        --forward-only    Use forward-only mode (constant forward acceleration)
        --verbose         Show detailed command/response info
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

def create_move_message(accel_x, accel_y, accel_z=0.0, rot_x=0.0, rot_y=0.0, rot_z=0.0):
    """
    Create a MOVE command message
    
    Args:
        accel_x, accel_y, accel_z: Acceleration components (floats)
        rot_x, rot_y, rot_z: Rotation components (floats)
    
    Returns:
        bytes: Packed message ready to send
    """
    command = COMMANDS.get('MOVE', 41)
    
    # Pack data: 6 floats (24 bytes)
    data_bytes = []
    data_bytes.extend(struct.pack('<f', float(accel_x)))
    data_bytes.extend(struct.pack('<f', float(accel_y)))
    data_bytes.extend(struct.pack('<f', float(accel_z)))
    data_bytes.extend(struct.pack('<f', float(rot_x)))
    data_bytes.extend(struct.pack('<f', float(rot_y)))
    data_bytes.extend(struct.pack('<f', float(rot_z)))
    
    length = len(data_bytes)
    
    # Calculate CRC
    crc = calculate_crc(PREFIX, length, ID, command, data_bytes)
    
    # Build message: prefix + length + id + command + data + crc
    message = struct.pack('B B B B', PREFIX, length, ID, command)
    message += bytes(data_bytes)
    message += struct.pack('B', crc)
    
    return message

def create_enable_gait_message(enable):
    """
    Create an ENABLE_GAIT command message
    
    Args:
        enable: True to enable, False to disable
    
    Returns:
        bytes: Packed message ready to send
    """
    command = COMMANDS.get('ENABLE_GAIT', 80)
    length = 1
    data_bytes = [1 if enable else 0]
    
    # Calculate CRC
    crc = calculate_crc(PREFIX, length, ID, command, data_bytes)
    
    # Build message: prefix + length + id + command + data + crc
    message = struct.pack('B B B B B B', PREFIX, length, ID, command, data_bytes[0], crc)
    
    return message

def create_set_gait_message(gait_type):
    """
    Create a SET_GAIT command message
    
    Args:
        gait_type: Gait type (0=TRIPOD, 1=WAVE, 2=RIPPLE)
    
    Returns:
        bytes: Packed message ready to send
    """
    command = COMMANDS.get('SET_GAIT', 81)
    length = 1
    data_bytes = [gait_type]
    
    # Calculate CRC
    crc = calculate_crc(PREFIX, length, ID, command, data_bytes)
    
    # Build message: prefix + length + id + command + data + crc
    message = struct.pack('B B B B B B', PREFIX, length, ID, command, data_bytes[0], crc)
    
    return message

def create_set_gait_timestep_message(timestep_ms):
    """
    Create a SET_GAIT_TIMESTEP command message
    
    Args:
        timestep_ms: uint32_t timestep in milliseconds
    
    Returns:
        bytes: Packed message ready to send
    """
    command = COMMANDS.get('SET_GAIT_TIMESTEP', 82)
    length = 4  # Four bytes of data (uint32_t)
    data_bytes = list(struct.pack('<I', timestep_ms))
    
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

def collect_gait_data(legs_to_monitor, ser, duration, sample_rate, radius, period, forward_only=False, verbose=False):
    """
    Collect gait data by sending acceleration commands and reading servo angles
    
    Args:
        legs_to_monitor: List of leg numbers to monitor (0-5)
        ser: Serial port object
        duration: Test duration in seconds
        sample_rate: Sampling rate in Hz
        radius: Acceleration magnitude/radius
        period: Circle period in seconds (only used in circular mode)
        forward_only: If True, use constant forward acceleration; if False, use circular acceleration
        verbose: Show detailed info
    
    Returns:
        dict: Dictionary with timestamps, acceleration data, and joint positions for each leg
    """
    data = {
        'timestamps': [],
        'acceleration': [],
        'legs': {leg: {'joint_positions': []} for leg in legs_to_monitor},
        'mode': 'forward' if forward_only else 'circular'
    }
    
    start_time = time.time()
    sample_interval = 1.0 / sample_rate
    next_sample_time = start_time
    
    mode_str = "forward-only" if forward_only else "circular"
    print(f"\nCollecting gait data for {duration} seconds ({mode_str} mode)...")
    print(f"Monitoring legs: {legs_to_monitor}")
    print(f"Sampling rate: {sample_rate} Hz")
    
    while (time.time() - start_time) < duration:
        current_time = time.time() - start_time
        
        # Calculate acceleration based on mode
        if forward_only:
            # Forward-only mode: constant forward acceleration (+Y is forward)
            accel_x = 0.0
            accel_y = radius
        else:
            # Circular mode: circular acceleration pattern
            angle = 2.0 * np.pi * (current_time / period)
            accel_x = radius * np.cos(angle)
            accel_y = radius * np.sin(angle)
        
        # Send MOVE command with acceleration
        try:
            move_msg = create_move_message(accel_x, accel_y)
            ser.write(move_msg)
            ser.flush()
        except (OSError, serial.SerialException) as e:
            if verbose:
                print(f"Error sending MOVE command: {e}")
            time.sleep(0.01)
            continue
        
        # Sample servo angles at specified rate
        if time.time() >= next_sample_time:
            # Request servo angles
            try:
                get_angles_msg = create_get_servo_angles_message()
                ser.write(get_angles_msg)
                ser.flush()
            except (OSError, serial.SerialException) as e:
                if verbose:
                    print(f"Error requesting servo angles: {e}")
                next_sample_time += sample_interval
                continue
            
            # Read response
            expected_cmd = COMMANDS.get('GET_SERVO_ANGLES', 60)
            command, data_bytes = read_response(ser, timeout=0.5, expected_command=expected_cmd)
            
            if command is not None and data_bytes is not None:
                # Parse servo angles
                all_angles = parse_servo_angles_response(data_bytes)
                if all_angles is not None:
                    # Store timestamp and acceleration
                    data['timestamps'].append(current_time)
                    data['acceleration'].append([accel_x, accel_y])
                    
                    # Request ADC values for ghost legs
                    ghost_joint_positions = {}
                    try:
                        get_adc_msg = create_get_adc_values_message()
                        ser.write(get_adc_msg)
                        ser.flush()
                    except (OSError, serial.SerialException) as e:
                        if verbose:
                            print(f"Error requesting ADC values: {e}")
                    else:
                        # Read ADC response
                        expected_adc_cmd = COMMANDS.get('GET_ADC_VALUES', 78)
                        adc_command, adc_data_bytes = read_response(ser, timeout=0.5, expected_command=expected_adc_cmd)
                        
                        if adc_command is not None and adc_data_bytes is not None:
                            # Parse ADC values
                            adc_values = parse_adc_values_response(adc_data_bytes)
                            if adc_values is not None:
                                # Calculate ghost leg positions for each monitored leg
                                for leg_num in legs_to_monitor:
                                    config = LEG_CONFIGS[leg_num]
                                    servo_coxa, servo_femur, servo_tibia = config[7], config[8], config[9]
                                    adc_coxa_angle = adc_values[servo_coxa]
                                    adc_femur_angle = adc_values[servo_femur]
                                    adc_tibia_angle = adc_values[servo_tibia]
                                    
                                    # Calculate forward kinematics for ghost leg
                                    ghost_end_effector, ghost_joint_pos = forward_kinematics(
                                        leg_num, adc_coxa_angle, adc_femur_angle, adc_tibia_angle)
                                    ghost_joint_positions[leg_num] = ghost_joint_pos
                    
                    # Process each monitored leg
                    for leg_num in legs_to_monitor:
                        config = LEG_CONFIGS[leg_num]
                        servo_coxa, servo_femur, servo_tibia = config[7], config[8], config[9]
                        coxa_angle = all_angles[servo_coxa]
                        femur_angle = all_angles[servo_femur]
                        tibia_angle = all_angles[servo_tibia]
                        
                        # Calculate forward kinematics
                        end_effector_pos, joint_positions = forward_kinematics(
                            leg_num, coxa_angle, femur_angle, tibia_angle)
                        
                        # Store joint positions with ghost leg data
                        data['legs'][leg_num]['joint_positions'].append({
                            'actual': joint_positions,
                            'ghost': ghost_joint_positions.get(leg_num)
                        })
                    
                    if verbose and len(data['timestamps']) % (sample_rate * 2) == 0:
                        print(f"  Sample {len(data['timestamps'])}: t={current_time:.2f}s, accel=[{accel_x:.3f}, {accel_y:.3f}]")
            
            next_sample_time += sample_interval
        
        time.sleep(0.01)  # Small delay to avoid overwhelming the serial port
    
    print(f"\nCollected {len(data['timestamps'])} samples")
    return data

def animate_gait(legs_to_monitor, data, playback_speed=0.1):
    """
    Animate gait movement
    
    Args:
        legs_to_monitor: List of leg numbers to monitor
        data: Data dictionary from collect_gait_data
        playback_speed: Delay between animation frames in seconds
    """
    if len(data['timestamps']) == 0:
        print("Error: No data to animate!")
        return
    
    # Create 3D plot
    fig = plt.figure(figsize=(16, 10), facecolor='#1e1e1e')
    ax = fig.add_subplot(111, projection='3d')
    ax.set_facecolor('#1e1e1e')
    
    # Set axis labels
    ax.set_xlabel('X (mm)', color='#ffffff', fontsize=12, fontweight='bold')
    ax.set_ylabel('Y (mm)', color='#ffffff', fontsize=12, fontweight='bold')
    ax.set_zlabel('Z (mm)', color='#ffffff', fontsize=12, fontweight='bold')
    
    # Set title based on mode
    legs_str = ','.join([str(l+1) for l in legs_to_monitor])
    mode = data.get('mode', 'circular')
    mode_str = 'Forward-Only' if mode == 'forward' else 'Circular Acceleration'
    ax.set_title(f'Gait Test - Legs {legs_str} - {mode_str}', 
                 color='#ffffff', fontsize=14, fontweight='bold', pad=20)
    
    # Customize grid and spines
    ax.grid(True, color='#666666', linestyle='--', linewidth=0.5, alpha=0.25)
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
    ax.tick_params(colors='#cccccc', labelsize=10)
    
    # Draw robot base - all 6 leg base positions
    base_positions = []
    for leg_cfg in LEG_CONFIGS:
        base_positions.append([leg_cfg[0], leg_cfg[1], leg_cfg[2]])
    
    base_array = np.array(base_positions)
    ax.scatter(base_array[:, 0], base_array[:, 1], base_array[:, 2], 
               color='#666666', s=80, marker='o', alpha=0.6, label='Leg Bases', edgecolors='none')
    
    # Connect base positions
    base_connection_order = [0, 1, 2, 3, 4, 5, 0]
    for i in range(len(base_connection_order) - 1):
        idx1 = base_connection_order[i]
        idx2 = base_connection_order[i + 1]
        ax.plot([base_array[idx1, 0], base_array[idx2, 0]], 
                [base_array[idx1, 1], base_array[idx2, 1]], 
                [base_array[idx1, 2], base_array[idx2, 2]],
                color='#888888', linewidth=2.0, alpha=0.6, linestyle='-')
    
    # Color palette for different legs
    leg_colors = ['#00aaff', '#ffaa00', '#ff00aa', '#00ffaa', '#aa00ff', '#ffaa00']
    
    # Initialize plot objects for each leg
    leg_lines = {}
    leg_paths = {}
    leg_scatters = {}
    ghost_leg_lines = {}
    
    for leg_num in legs_to_monitor:
        color = leg_colors[leg_num % len(leg_colors)]
        # Three segments per leg
        line1, = ax.plot([], [], [], color=color, linewidth=3.0, alpha=0.9, label=f'Leg {leg_num+1}')
        line2, = ax.plot([], [], [], color=color, linewidth=3.0, alpha=0.9)
        line3, = ax.plot([], [], [], color=color, linewidth=3.0, alpha=0.9)
        leg_lines[leg_num] = [line1, line2, line3]
        
        # Ghost leg segments (semi-transparent)
        ghost_line1, = ax.plot([], [], [], color=color, linewidth=6.0, alpha=0.4, linestyle='--')
        ghost_line2, = ax.plot([], [], [], color=color, linewidth=6.0, alpha=0.4, linestyle='--')
        ghost_line3, = ax.plot([], [], [], color=color, linewidth=6.0, alpha=0.4, linestyle='--')
        ghost_leg_lines[leg_num] = [ghost_line1, ghost_line2, ghost_line3]
        
        # Path line
        path_line, = ax.plot([], [], [], color=color, linewidth=2.0, alpha=0.5, linestyle='--')
        leg_paths[leg_num] = path_line
        
        # End-effector scatter
        scatter = ax.scatter([], [], [], color=color, s=70, marker='o', edgecolors='none', zorder=10)
        leg_scatters[leg_num] = scatter
    
    # Draw complete paths for all legs (actual and ghost)
    for leg_num in legs_to_monitor:
        if len(data['legs'][leg_num]['joint_positions']) > 0:
            # Handle new data structure with 'actual' and 'ghost' keys
            end_effector_positions = []
            ghost_end_effector_positions = []
            for jp_data in data['legs'][leg_num]['joint_positions']:
                if isinstance(jp_data, dict) and 'actual' in jp_data:
                    end_effector_positions.append(jp_data['actual']['end_effector'])
                    if jp_data.get('ghost') is not None:
                        ghost_end_effector_positions.append(jp_data['ghost']['end_effector'])
                else:
                    # Backward compatibility
                    end_effector_positions.append(jp_data['end_effector'])
            
            if len(end_effector_positions) > 0:
                path_array = np.array(end_effector_positions)
                leg_paths[leg_num].set_data(path_array[:, 0], path_array[:, 1])
                leg_paths[leg_num].set_3d_properties(path_array[:, 2])
            
            # Draw ghost path if available
            if len(ghost_end_effector_positions) > 0:
                ghost_path_array = np.array(ghost_end_effector_positions)
                # Create ghost path line if it doesn't exist
                if leg_num not in leg_paths or not hasattr(leg_paths[leg_num], '_ghost_path'):
                    ghost_path_line, = ax.plot([], [], [], color=leg_colors[leg_num % len(leg_colors)], 
                                               linewidth=1.5, alpha=0.4, linestyle=':')
                    leg_paths[leg_num]._ghost_path = ghost_path_line
                leg_paths[leg_num]._ghost_path.set_data(ghost_path_array[:, 0], ghost_path_array[:, 1])
                leg_paths[leg_num]._ghost_path.set_3d_properties(ghost_path_array[:, 2])
    
    # Calculate axis limits (include ghost legs)
    all_x, all_y, all_z = [], [], []
    for leg_num in legs_to_monitor:
        for jp_data in data['legs'][leg_num]['joint_positions']:
            # Handle new data structure with 'actual' and 'ghost' keys
            if isinstance(jp_data, dict) and 'actual' in jp_data:
                jp = jp_data['actual']
                all_x.extend([jp['coxa'][0], jp['femur'][0], jp['tibia'][0], jp['end_effector'][0]])
                all_y.extend([jp['coxa'][1], jp['femur'][1], jp['tibia'][1], jp['end_effector'][1]])
                all_z.extend([jp['coxa'][2], jp['femur'][2], jp['tibia'][2], jp['end_effector'][2]])
                
                # Include ghost leg if available
                if jp_data.get('ghost') is not None:
                    ghost_jp = jp_data['ghost']
                    all_x.extend([ghost_jp['coxa'][0], ghost_jp['femur'][0], ghost_jp['tibia'][0], ghost_jp['end_effector'][0]])
                    all_y.extend([ghost_jp['coxa'][1], ghost_jp['femur'][1], ghost_jp['tibia'][1], ghost_jp['end_effector'][1]])
                    all_z.extend([ghost_jp['coxa'][2], ghost_jp['femur'][2], ghost_jp['tibia'][2], ghost_jp['end_effector'][2]])
            else:
                # Backward compatibility
                all_x.extend([jp_data['coxa'][0], jp_data['femur'][0], jp_data['tibia'][0], jp_data['end_effector'][0]])
                all_y.extend([jp_data['coxa'][1], jp_data['femur'][1], jp_data['tibia'][1], jp_data['end_effector'][1]])
                all_z.extend([jp_data['coxa'][2], jp_data['femur'][2], jp_data['tibia'][2], jp_data['end_effector'][2]])
    
    all_x.extend(base_array[:, 0].tolist())
    all_y.extend(base_array[:, 1].tolist())
    all_z.extend(base_array[:, 2].tolist())
    
    if len(all_x) > 0:
        center_x = (min(all_x) + max(all_x)) / 2.0
        center_y = (min(all_y) + max(all_y)) / 2.0
        center_z = (min(all_z) + max(all_z)) / 2.0
        range_x = max(all_x) - min(all_x)
        range_y = max(all_y) - min(all_y)
        range_z = max(all_z) - min(all_z)
        max_range = max(range_x, range_y, range_z)
        margin = max_range * 0.1
        half_range = max_range / 2.0 + margin
        ax.set_xlim([center_x - half_range, center_x + half_range])
        ax.set_ylim([center_y - half_range, center_y + half_range])
        ax.set_zlim([center_z - half_range, center_z + half_range])
        ax.set_box_aspect([1, 1, 1])
    
    # Animation function
    def animate_frame(frame):
        i = frame % len(data['timestamps'])
        
        for leg_num in legs_to_monitor:
            if i < len(data['legs'][leg_num]['joint_positions']):
                jp_data = data['legs'][leg_num]['joint_positions'][i]
                
                # Handle new data structure with 'actual' and 'ghost' keys
                if isinstance(jp_data, dict) and 'actual' in jp_data:
                    jp = jp_data['actual']
                    ghost_jp = jp_data.get('ghost')
                else:
                    # Backward compatibility
                    jp = jp_data
                    ghost_jp = None
                
                coxa_pos = jp['coxa']
                femur_pos = jp['femur']
                tibia_pos = jp['tibia']
                end_pos = jp['end_effector']
                
                # Update actual leg segments
                leg_lines[leg_num][0].set_data([coxa_pos[0], femur_pos[0]], [coxa_pos[1], femur_pos[1]])
                leg_lines[leg_num][0].set_3d_properties([coxa_pos[2], femur_pos[2]])
                
                leg_lines[leg_num][1].set_data([femur_pos[0], tibia_pos[0]], [femur_pos[1], tibia_pos[1]])
                leg_lines[leg_num][1].set_3d_properties([femur_pos[2], tibia_pos[2]])
                
                leg_lines[leg_num][2].set_data([tibia_pos[0], end_pos[0]], [tibia_pos[1], end_pos[1]])
                leg_lines[leg_num][2].set_3d_properties([tibia_pos[2], end_pos[2]])
                
                # Update ghost leg if available
                if ghost_jp is not None:
                    ghost_coxa = ghost_jp['coxa']
                    ghost_femur = ghost_jp['femur']
                    ghost_tibia = ghost_jp['tibia']
                    ghost_end = ghost_jp['end_effector']
                    
                    ghost_leg_lines[leg_num][0].set_data([ghost_coxa[0], ghost_femur[0]], [ghost_coxa[1], ghost_femur[1]])
                    ghost_leg_lines[leg_num][0].set_3d_properties([ghost_coxa[2], ghost_femur[2]])
                    
                    ghost_leg_lines[leg_num][1].set_data([ghost_femur[0], ghost_tibia[0]], [ghost_femur[1], ghost_tibia[1]])
                    ghost_leg_lines[leg_num][1].set_3d_properties([ghost_femur[2], ghost_tibia[2]])
                    
                    ghost_leg_lines[leg_num][2].set_data([ghost_tibia[0], ghost_end[0]], [ghost_tibia[1], ghost_end[1]])
                    ghost_leg_lines[leg_num][2].set_3d_properties([ghost_tibia[2], ghost_end[2]])
                else:
                    # Hide ghost leg if not available
                    ghost_leg_lines[leg_num][0].set_data([], [])
                    ghost_leg_lines[leg_num][0].set_3d_properties([])
                    ghost_leg_lines[leg_num][1].set_data([], [])
                    ghost_leg_lines[leg_num][1].set_3d_properties([])
                    ghost_leg_lines[leg_num][2].set_data([], [])
                    ghost_leg_lines[leg_num][2].set_3d_properties([])
                
                # Update end-effector scatter
                leg_scatters[leg_num]._offsets3d = ([end_pos[0]], [end_pos[1]], [end_pos[2]])
        
        return tuple([item for sublist in leg_lines.values() for item in sublist] + 
                     [item for sublist in ghost_leg_lines.values() for item in sublist] + 
                     list(leg_scatters.values()))
    
    # Add legend
    ax.legend(loc='upper right', facecolor='#2d2d2d', 
             edgecolor='#555555', labelcolor='#ffffff', framealpha=0.8,
             fontsize=9, handlelength=1.5)
    
    plt.tight_layout()
    
    # Create animation
    interval_ms = int(playback_speed * 1000)
    anim = FuncAnimation(fig, animate_frame, frames=len(data['timestamps']) * 100,
                         interval=interval_ms, blit=False, repeat=True, cache_frame_data=False)
    print("\nAnimation started. Close the window to exit.")
    plt.show()

def main():
    parser = argparse.ArgumentParser(
        description='Test gait system with acceleration commands',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument('--legs', type=str, default='0',
                       help='Leg numbers to monitor (0-5, comma-separated, default: 0)')
    parser.add_argument('--port', type=str, default='/dev/ttyACM0',
                       help='Serial port path (default: /dev/ttyACM0)')
    parser.add_argument('--radius', type=float, default=0.5,
                       help='Acceleration magnitude/radius (default: 0.5)')
    parser.add_argument('--period', type=float, default=10.0,
                       help='Circle period in seconds (default: 10.0, only used in circular mode)')
    parser.add_argument('--duration', type=float, default=30.0,
                       help='Test duration in seconds (default: 30.0)')
    parser.add_argument('--gait', type=int, default=0, choices=[0, 1, 2],
                       help='Gait type (0=TRIPOD, 1=WAVE, 2=RIPPLE, default: 0)')
    parser.add_argument('--timestep', type=int, default=50,
                       help='Gait timestep in milliseconds (default: 50)')
    parser.add_argument('--sample-rate', type=float, default=10.0,
                       help='Servo angle sampling rate in Hz (default: 10)')
    parser.add_argument('--forward-only', action='store_true',
                       help='Use forward-only mode (constant forward acceleration)')
    parser.add_argument('--verbose', action='store_true',
                       help='Show detailed command/response info')
    parser.add_argument('--playback-speed', type=float, default=0.1,
                       help='Animation playback speed in seconds per frame (default: 0.1)')
    parser.add_argument('--adc-interval', type=int, default=None, metavar='MS',
                       help='ADC reading interval in milliseconds (default: use device default)')
    parser.add_argument('--adc-average', type=int, default=None, metavar='COUNT',
                       help='ADC averaging count (1-255, default: use device default)')
    parser.add_argument('--adc-usb-log', type=str, default=None, metavar='BOOL',
                       help='Enable ADC USB logging (true/false/1/0, default: use device default)')
    parser.add_argument('--adc-angle-conversion', type=str, default=None, metavar='BOOL',
                       help='Enable/disable ADC angle conversion (true/false/1/0, default: use device default)')
    
    args = parser.parse_args()
    
    # Parse legs argument
    try:
        legs_to_monitor = [int(l.strip()) for l in args.legs.split(',')]
        for leg in legs_to_monitor:
            if leg < 0 or leg >= NUM_LEGS:
                print(f"Error: Invalid leg number: {leg} (must be 0-5)")
                sys.exit(1)
    except ValueError:
        print(f"Error: Invalid legs format: {args.legs}")
        sys.exit(1)
    
    # Validate serial port
    if not Path(args.port).exists():
        print(f"Error: Serial port not found: {args.port}")
        sys.exit(1)
    
            # Open serial port
    try:
        with serial.Serial(args.port, 115200, timeout=3) as ser:
            ser.reset_input_buffer()
            print(f"\nConnected to {args.port}")
            
            # Enable ADC thread for ghost legs
            print("Enabling ADC thread for ghost legs...")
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
            
            # Configure gait
            print(f"Setting gait type to {args.gait}...")
            set_gait_msg = create_set_gait_message(args.gait)
            ser.write(set_gait_msg)
            ser.flush()
            time.sleep(0.1)
            
            print(f"Setting gait timestep to {args.timestep}ms...")
            set_timestep_msg = create_set_gait_timestep_message(args.timestep)
            ser.write(set_timestep_msg)
            ser.flush()
            time.sleep(0.1)
            
            # Enable gait thread
            print("Enabling gait thread...")
            enable_gait_msg = create_enable_gait_message(True)
            ser.write(enable_gait_msg)
            ser.flush()
            time.sleep(0.5)  # Give thread time to start
            
            print("\nStarting gait test...")
            mode_str = "forward-only" if args.forward_only else "circular"
            print(f"  Mode: {mode_str}")
            print(f"  Acceleration magnitude: {args.radius}")
            if not args.forward_only:
                print(f"  Circle period: {args.period}s")
            print(f"  Test duration: {args.duration}s")
            print(f"  Monitoring legs: {legs_to_monitor}")
            
            # Collect data
            data = collect_gait_data(legs_to_monitor, ser, args.duration, args.sample_rate,
                                   args.radius, args.period, args.forward_only, args.verbose)
            
            # Disable gait thread
            print("\nDisabling gait thread...")
            disable_gait_msg = create_enable_gait_message(False)
            ser.write(disable_gait_msg)
            ser.flush()
            time.sleep(0.1)
            
            # Animate results
            if len(data['timestamps']) > 0:
                animate_gait(legs_to_monitor, data, args.playback_speed)
            else:
                print("Error: No data collected!")
            
    except serial.SerialException as e:
        print(f"Serial port error: {e}")
        print(f"Make sure {args.port} exists and is not in use by another program")
        sys.exit(1)
    except KeyboardInterrupt:
        print("\nInterrupted")
        sys.exit(1)

if __name__ == "__main__":
    main()

