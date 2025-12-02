#!/usr/bin/env python3
"""
Servo Sweep Logger
Sweeps all servos and logs both commanded angles and feedback angles from ADC

This script:
1. Enables servo controller and ADC threads
2. Performs a servo sweep (like sweep_servos.py)
3. Logs both commanded angles (from sweep) and feedback angles (from ADC)
4. Disables threads at the end

Usage:
    python log_servo.py [options]
    
Options:
    -p, --port PORT        Serial port path (default: /dev/ttyACM0)
    -s, --speed SPEED      Sweep speed in steps per second (default: 10)
    -r, --range MIN MAX    Angle range in radians (default: -2.356 to 2.356)
    -c, --cycles CYCLES    Number of complete sweep cycles (default: 1)
    -o, --output FILE      Output CSV file (default: servo_log_<timestamp>.csv)
    -i, --interval MS      ADC reading interval in milliseconds (default: 10)
    -a, --average COUNT    ADC averaging count (default: 1)
    -l, --log-interval MS  Internal logging interval in milliseconds (default: 100)
                            Set to 0 to disable internal logging
    --log-output FILE      Output file for internal log data (default: robot_log_<timestamp>.csv)
    -v, --verbose          Show detailed information
"""

import serial
import struct
import sys
import time
import csv
import argparse
import math
from datetime import datetime
from pathlib import Path
from parse_header import get_message_constants

# Get constants from header file
_constants = get_message_constants()
PREFIX = _constants['PREFIX']
ID = _constants['ID']
JOINTS_COMMAND = _constants['commands']['JOINTS']
LEGS_ADC_COMMAND = _constants['commands']['LEGS_ADC']
SET_ADC_INTERVAL_COMMAND = _constants['commands']['SET_ADC_INTERVAL']
SET_ADC_AVERAGE_COUNT_COMMAND = _constants['commands']['SET_ADC_AVERAGE_COUNT']
SET_ADC_USB_LOG_COMMAND = _constants['commands']['SET_ADC_USB_LOG']
SET_ADC_ANGLE_CONVERSION_COMMAND = _constants['commands']['SET_ADC_ANGLE_CONVERSION']
ENABLE_SERVO_CONTROLLER_COMMAND = _constants['commands']['ENABLE_SERVO_CONTROLLER']
START_LOG_COMMAND = _constants['commands'].get('START_LOG', 70)
STOP_LOG_COMMAND = _constants['commands'].get('STOP_LOG', 71)
READ_LOG_COMMAND = _constants['commands'].get('READ_LOG', 72)

NUM_SERVO_CHANNELS = 18

# Servo angle range (radians)
SERVO_MIN_ANGLE_RAD = -2.356  # -135 degrees
SERVO_MAX_ANGLE_RAD = 2.356   # +135 degrees

def calculate_crc(prefix, length, id_val, command, data_bytes):
    """
    Calculate CRC for command message - matches C implementation exactly
    CRC is calculated over: prefix + length + id + command + data[0..length-1]
    """
    sum_bytes = prefix + length + id_val + command
    for byte in data_bytes[:length]:
        sum_bytes += byte
    
    crc = (0x100 - (sum_bytes & 0xFF)) & 0xFF
    return crc

def create_joints_message(angles):
    """
    Create a JOINTS command message with 18 servo angles
    
    Args:
        angles: List of 18 angles in radians (float values)
    
    Returns:
        bytes: Packed message ready to send
    """
    if len(angles) != NUM_SERVO_CHANNELS:
        raise ValueError(f"Expected {NUM_SERVO_CHANNELS} angles, got {len(angles)}")
    
    length = NUM_SERVO_CHANNELS * 4  # 18 floats * 4 bytes each = 72 bytes
    
    # Pack angles as little-endian floats
    data_bytes = []
    for angle in angles:
        data_bytes.extend(struct.pack('<f', float(angle)))
    
    # Calculate CRC
    crc = calculate_crc(PREFIX, length, ID, JOINTS_COMMAND, data_bytes)
    
    # Build message: prefix + length + id + command + data + crc
    message = struct.pack('B B B B', PREFIX, length, ID, JOINTS_COMMAND)
    message += bytes(data_bytes)
    message += struct.pack('B', crc)
    
    return message

def create_legs_adc_message(enable):
    """Create a LEGS_ADC command message to enable/disable ADC thread"""
    length = 1  # One byte of data (enable flag: 0 = disable, non-zero = enable)
    data = [1 if enable else 0]
    
    crc = calculate_crc(PREFIX, length, ID, LEGS_ADC_COMMAND, data)
    
    message = struct.pack('B B B B B B',
                          PREFIX,
                          length,
                          ID,
                          LEGS_ADC_COMMAND,
                          data[0],
                          crc)
    
    return message

def create_set_adc_interval_message(interval_ms):
    """Create a SET_ADC_INTERVAL command message"""
    length = 4  # Four bytes of data (uint32_t)
    data = list(struct.pack('<I', interval_ms))
    
    crc = calculate_crc(PREFIX, length, ID, SET_ADC_INTERVAL_COMMAND, data)
    
    message = struct.pack('B B B B I B',
                          PREFIX,
                          length,
                          ID,
                          SET_ADC_INTERVAL_COMMAND,
                          interval_ms,
                          crc)
    
    return message

def create_set_adc_average_count_message(count):
    """Create a SET_ADC_AVERAGE_COUNT command message"""
    length = 1
    data = [count]
    
    crc = calculate_crc(PREFIX, length, ID, SET_ADC_AVERAGE_COUNT_COMMAND, data)
    
    message = struct.pack('B B B B B B',
                          PREFIX,
                          length,
                          ID,
                          SET_ADC_AVERAGE_COUNT_COMMAND,
                          data[0],
                          crc)
    
    return message

def create_set_adc_usb_log_message(enable):
    """Create a SET_ADC_USB_LOG command message"""
    length = 1
    data = [1 if enable else 0]
    
    crc = calculate_crc(PREFIX, length, ID, SET_ADC_USB_LOG_COMMAND, data)
    
    message = struct.pack('B B B B B B',
                          PREFIX,
                          length,
                          ID,
                          SET_ADC_USB_LOG_COMMAND,
                          data[0],
                          crc)
    
    return message

def create_set_adc_angle_conversion_message(enable):
    """Create a SET_ADC_ANGLE_CONVERSION command message"""
    length = 1
    data = [1 if enable else 0]
    
    crc = calculate_crc(PREFIX, length, ID, SET_ADC_ANGLE_CONVERSION_COMMAND, data)
    
    message = struct.pack('B B B B B B',
                          PREFIX,
                          length,
                          ID,
                          SET_ADC_ANGLE_CONVERSION_COMMAND,
                          data[0],
                          crc)
    
    return message

def create_enable_servo_controller_message(enable):
    """Create an ENABLE_SERVO_CONTROLLER command message"""
    length = 1
    data = [1 if enable else 0]
    
    crc = calculate_crc(PREFIX, length, ID, ENABLE_SERVO_CONTROLLER_COMMAND, data)
    
    message = struct.pack('B B B B B B',
                          PREFIX,
                          length,
                          ID,
                          ENABLE_SERVO_CONTROLLER_COMMAND,
                          data[0],
                          crc)
    
    return message

def create_start_log_message(interval_ms):
    """Create a START_LOG command message"""
    length = 4  # Four bytes of data (uint32_t)
    data = list(struct.pack('<I', interval_ms))
    
    crc = calculate_crc(PREFIX, length, ID, START_LOG_COMMAND, data)
    
    message = struct.pack('B B B B I B',
                          PREFIX,
                          length,
                          ID,
                          START_LOG_COMMAND,
                          interval_ms,
                          crc)
    
    return message

def create_stop_log_message():
    """Create a STOP_LOG command message"""
    length = 0  # No data
    data = []
    
    crc = calculate_crc(PREFIX, length, ID, STOP_LOG_COMMAND, data)
    
    message = struct.pack('B B B B B',
                          PREFIX,
                          length,
                          ID,
                          STOP_LOG_COMMAND,
                          crc)
    
    return message

def create_read_log_message(start_index, count):
    """Create a READ_LOG command message"""
    # Pack start_index and count as little-endian uint32_t
    data = list(struct.pack('<I', start_index)) + list(struct.pack('<I', count))
    length = len(data)
    
    crc = calculate_crc(PREFIX, length, ID, READ_LOG_COMMAND, data)
    
    message = struct.pack('B B B B', PREFIX, length, ID, READ_LOG_COMMAND)
    message += struct.pack('<I I', start_index, count)
    message += struct.pack('B', crc)
    
    return message

def read_log_metadata(ser):
    """Read log metadata (total count, is_active)"""
    message = create_read_log_message(0, 0)
    ser.write(message)
    time.sleep(0.1)
    
    response = ser.read(100)
    if len(response) < 5:
        return None, None
    
    parsed = parse_message(response)
    if parsed is None or parsed[3] != READ_LOG_COMMAND:
        return None, None
    
    data_bytes = parsed[4]
    if len(data_bytes) < 5:
        return None, None
    
    total_count = struct.unpack('<I', bytes(data_bytes[0:4]))[0]
    is_active = data_bytes[4] != 0
    
    return total_count, is_active

def read_log_entry(ser, index):
    """Read a single log entry at the given index"""
    message = create_read_log_message(index, 1)
    ser.write(message)
    time.sleep(0.1)
    
    response = ser.read(100)
    if len(response) < 8:
        return None, None
    
    parsed = parse_message(response)
    if parsed is None or parsed[3] != READ_LOG_COMMAND:
        return None, None
    
    data_bytes = parsed[4]
    if len(data_bytes) < 8:
        return None, None
    
    start_index = struct.unpack('<I', bytes(data_bytes[0:4]))[0]
    timestamp_ms = struct.unpack('<I', bytes(data_bytes[4:8]))[0]
    
    servo_angles = []
    if len(data_bytes) >= 80:
        for i in range(NUM_SERVO_CHANNELS):
            offset = 8 + i * 4
            if offset + 4 <= len(data_bytes):
                angle = struct.unpack('<f', bytes(data_bytes[offset:offset+4]))[0]
                servo_angles.append(angle)
            else:
                servo_angles.append(0.0)
    else:
        return None, None
    
    return timestamp_ms, servo_angles

def parse_message(data):
    """
    Parse a command message from raw bytes
    
    Returns:
        tuple: (prefix, length, id, command, data_bytes, crc) or None if invalid
    """
    if len(data) < 4:
        return None
    
    prefix = data[0]
    if prefix != PREFIX:
        return None
    
    length = data[1]
    id_val = data[2]
    command = data[3]
    
    total_size = 4 + length + 1
    
    if len(data) < total_size:
        return None
    
    data_bytes = list(data[4:4+length])
    crc = data[total_size - 1]
    
    # Verify CRC
    calculated_crc = calculate_crc(prefix, length, id_val, command, data_bytes)
    if calculated_crc != crc:
        return None
    
    # Verify ID
    if id_val != ID:
        return None
    
    return (prefix, length, id_val, command, data_bytes, crc)

def parse_adc_data(data_bytes):
    """
    Parse ADC data from message data bytes
    Format: timestamp (4 bytes uint32_t) + angle0 (4 bytes float) + angle1 (4 bytes float) + ... (18 angles)
    
    Returns:
        tuple: (timestamp_ms, angles_list) where angles_list contains float angles in radians
    """
    if len(data_bytes) < 4:
        return None, []
    
    # Extract timestamp (4 bytes, little-endian uint32_t)
    timestamp_bytes = bytes(data_bytes[0:4])
    timestamp_ms = struct.unpack('<I', timestamp_bytes)[0]
    
    # Extract angles (each 4 bytes, little-endian float) - 18 channels total
    angles = []
    offset = 4
    while offset + 4 <= len(data_bytes):
        angle_bytes = bytes(data_bytes[offset:offset+4])
        angle_rad = struct.unpack('<f', angle_bytes)[0]  # float
        angles.append(angle_rad)
        offset += 4
    
    return timestamp_ms, angles

def main():
    parser = argparse.ArgumentParser(
        description='Sweep servos and log commanded and feedback angles',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument('-p', '--port', type=str, default='/dev/ttyACM0',
                       help='Serial port path (default: /dev/ttyACM0)')
    parser.add_argument('-s', '--speed', type=float, default=10.0,
                       help='Sweep speed in steps per second (default: 10)')
    parser.add_argument('-r', '--range', nargs=2, type=float,
                       metavar=('MIN', 'MAX'),
                       default=[SERVO_MIN_ANGLE_RAD, SERVO_MAX_ANGLE_RAD],
                       help=f'Angle range in radians (default: {SERVO_MIN_ANGLE_RAD} to {SERVO_MAX_ANGLE_RAD})')
    parser.add_argument('-c', '--cycles', type=int, default=1,
                       help='Number of complete sweep cycles (default: 1)')
    parser.add_argument('-o', '--output', type=str, default=None,
                       help='Output CSV file (default: servo_log_<timestamp>.csv)')
    parser.add_argument('-i', '--interval', type=int, default=10,
                       help='ADC reading interval in milliseconds (default: 10)')
    parser.add_argument('-a', '--average', type=int, default=1,
                       help='ADC averaging count (1-255, default: 1)')
    parser.add_argument('-l', '--log-interval', type=int, default=100,
                       help='Internal logging interval in milliseconds (0 to disable, default: 100)')
    parser.add_argument('--log-output', type=str, default=None,
                       help='Output file for internal log data (default: robot_log_<timestamp>.csv)')
    parser.add_argument('-v', '--verbose', action='store_true',
                       help='Show detailed information')
    
    args = parser.parse_args()
    
    min_angle = args.range[0]
    max_angle = args.range[1]
    
    if min_angle >= max_angle:
        print(f"Error: MIN angle ({min_angle}) must be less than MAX angle ({max_angle})")
        sys.exit(1)
    
    # Validate interval
    if args.interval < 1:
        print(f"Error: Interval must be at least 1ms (got {args.interval}ms)")
        sys.exit(1)
    
    # Validate average count
    if args.average < 1 or args.average > 255:
        print(f"Error: Average count must be between 1 and 255 (got {args.average})")
        sys.exit(1)
    
    # Validate log interval
    if args.log_interval < 0:
        print(f"Error: Log interval must be >= 0 (got {args.log_interval})")
        sys.exit(1)
    if args.log_interval > 0 and args.log_interval < 10:
        print(f"Warning: Log interval {args.log_interval}ms is very small (minimum recommended: 10ms)")
    
    # Generate log output filename if not provided
    log_output_path = None
    if args.log_interval > 0:
        if args.log_output:
            log_output_path = Path(args.log_output)
        else:
            timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
            log_output_path = Path(f'robot_log_{timestamp}.csv')
    
    # Generate output filename if not provided
    if args.output:
        output_path = Path(args.output)
    else:
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        output_path = Path(f'servo_log_{timestamp}.csv')
    
    # Calculate step size based on speed
    step_size = (max_angle - min_angle) / 100.0  # 100 steps per sweep direction
    step_delay = 1.0 / args.speed  # Delay between steps
    
    # Configure serial port
    serial_port = args.port
    baud_rate = 115200
    timeout = 0.1
    
    print("Servo Sweep Logger")
    print("=" * 60)
    print(f"Serial port: {serial_port}")
    print(f"Output file: {output_path}")
    print(f"Angle range: {min_angle:.3f} to {max_angle:.3f} radians")
    print(f"Step size: {step_size:.4f} radians")
    print(f"Step delay: {step_delay:.3f} seconds")
    print(f"Cycles: {args.cycles}")
    print(f"ADC interval: {args.interval}ms")
    print(f"ADC averaging: {args.average} samples")
    if args.log_interval > 0:
        print(f"Internal logging: Enabled ({args.log_interval}ms interval)")
        print(f"Internal log output: {log_output_path}")
    else:
        print(f"Internal logging: Disabled")
    print()
    
    try:
        with serial.Serial(serial_port, baud_rate, timeout=timeout) as ser:
            print(f"Connected to {serial_port}")
            
            # Flush any old data from the serial buffer
            ser.reset_input_buffer()
            time.sleep(0.1)
            
            # Enable ADC thread
            print("Enabling ADC thread...")
            message = create_legs_adc_message(True)
            ser.write(message)
            time.sleep(0.5)
            ser.reset_input_buffer()
            print("ADC thread enabled")
            
            # Enable servo controller
            print("Enabling servo controller...")
            message = create_enable_servo_controller_message(True)
            ser.write(message)
            time.sleep(0.5)
            ser.reset_input_buffer()
            print("Servo controller enabled")
            
            # Configure ADC interval
            print(f"Setting ADC interval to {args.interval}ms...")
            message = create_set_adc_interval_message(args.interval)
            ser.write(message)
            time.sleep(0.2)
            ser.reset_input_buffer()
            print("ADC interval configured")
            
            # Configure ADC averaging
            print(f"Setting ADC averaging to {args.average} samples...")
            message = create_set_adc_average_count_message(args.average)
            ser.write(message)
            time.sleep(0.2)
            ser.reset_input_buffer()
            print("ADC averaging configured")
            
            # Enable angle conversion (to get angles instead of raw ADC)
            print("Enabling angle conversion...")
            message = create_set_adc_angle_conversion_message(True)
            ser.write(message)
            time.sleep(0.2)
            ser.reset_input_buffer()
            print("Angle conversion enabled")
            
            # Enable ADC USB logging
            print("Enabling ADC USB logging...")
            message = create_set_adc_usb_log_message(True)
            ser.write(message)
            time.sleep(0.2)
            ser.reset_input_buffer()
            print("ADC USB logging enabled")
            
            # Start internal logging if enabled
            if args.log_interval > 0:
                print(f"Starting internal logging (interval: {args.log_interval}ms)...")
                message = create_start_log_message(args.log_interval)
                ser.write(message)
                time.sleep(0.2)
                ser.reset_input_buffer()
                print("Internal logging started")
            
            # Final flush and delay
            print("Flushing serial buffer and waiting for settings to take effect...")
            time.sleep(0.5)
            ser.reset_input_buffer()
            time.sleep(0.2)
            
            print()
            print("Starting servo sweep and logging...")
            print("Press Ctrl+C to stop")
            print()
            print("Waiting a moment for ADC messages to start arriving...")
            time.sleep(1.0)  # Give ADC thread time to start sending messages
            ser.reset_input_buffer()  # Clear any initial messages
            print("Starting sweep...")
            print()
            
            # Open CSV file for writing
            csv_file = open(output_path, 'w', newline='')
            csv_writer = csv.writer(csv_file)
            
            # Write CSV header
            # Columns: sample_number, commanded_angle, feedback_angle_0, feedback_angle_1, ..., feedback_angle_17
            # Using sample_number instead of timestamp_ms for consistent relative time
            header = ['sample_number', 'commanded_angle']
            header.extend([f'feedback_angle_{i}' for i in range(NUM_SERVO_CHANNELS)])
            csv_writer.writerow(header)
            
            # Message parsing state
            rx_buffer = bytearray()
            message_count = 0
            sample_count = 0
            
            # Store latest feedback angles (most recent received)
            # Value: tuple of (device_timestamp_ms, list of 18 angles, unix_receive_time_ms)
            latest_feedback = None
            sample_counter = 0  # Counter for consistent relative time
            
            try:
                cycle_count = 0
                while cycle_count < args.cycles:
                    # Sweep forward: min to max
                    if args.verbose:
                        print(f"Cycle {cycle_count + 1}: Sweeping forward (min to max)...")
                    
                    angle = min_angle
                    while angle <= max_angle:
                        # Read any available ADC messages continuously
                        if ser.in_waiting > 0:
                            new_data = ser.read(ser.in_waiting)
                            rx_buffer.extend(new_data)
                        
                        # Try to parse messages from buffer
                        while len(rx_buffer) >= 4:
                            # Look for PREFIX
                            if rx_buffer[0] != PREFIX:
                                try:
                                    prefix_idx = rx_buffer.index(PREFIX, 1)
                                    rx_buffer = rx_buffer[prefix_idx:]
                                except ValueError:
                                    rx_buffer.clear()
                                continue
                            
                            # Check if we have enough data for at least the header
                            if len(rx_buffer) < 4:
                                break
                            
                            length = rx_buffer[1]
                            total_size = 4 + length + 1
                            
                            # Check if we have a complete message
                            if len(rx_buffer) < total_size:
                                break
                            
                            # Extract complete message
                            message_data = bytes(rx_buffer[:total_size])
                            rx_buffer = rx_buffer[total_size:]
                            
                            # Parse message
                            parsed = parse_message(message_data)
                            if parsed is None:
                                continue
                            
                            prefix, msg_length, id_val, command, data_bytes, crc = parsed
                            
                            # Check if it's an ADC message
                            if command == LEGS_ADC_COMMAND:
                                timestamp_ms, angles = parse_adc_data(data_bytes)
                                
                                if timestamp_ms is not None:
                                    if len(angles) == NUM_SERVO_CHANNELS:
                                        message_count += 1
                                        unix_receive_time = int(time.time() * 1000)
                                        latest_feedback = (timestamp_ms, angles, unix_receive_time)
                                        if args.verbose and message_count % 10 == 0:
                                            print(f"  Received ADC message {message_count}, device timestamp: {timestamp_ms} ms, first angle: {angles[0]:.3f} rad")
                                    else:
                                        print(f"  WARNING: ADC message has {len(angles)} angles, expected {NUM_SERVO_CHANNELS}")
                                else:
                                    print(f"  WARNING: Failed to parse ADC message timestamp")
                        
                        # Create array of 18 angles (all servos at same angle)
                        angles = [angle] * NUM_SERVO_CHANNELS
                        
                        # Create and send message
                        message = create_joints_message(angles)
                        ser.write(message)
                        
                        # Increment sample counter for consistent relative time
                        sample_counter += 1
                        
                        # Use latest feedback if available and recent (within 500ms)
                        feedback_angles = None
                        current_time_ms = int(time.time() * 1000)
                        
                        if latest_feedback is not None:
                            device_timestamp, angles_data, unix_receive_time = latest_feedback
                            time_since_feedback = current_time_ms - unix_receive_time
                            if time_since_feedback < 500:  # Use feedback if received within last 500ms
                                feedback_angles = angles_data
                        
                        # Write to CSV - always use sample counter for consistent relative time
                        row = [sample_counter, angle]
                        if feedback_angles is not None:
                            row.extend(feedback_angles)
                        else:
                            # No feedback available, log commanded angle with NaN for feedback
                            row.extend([float('nan')] * NUM_SERVO_CHANNELS)
                        csv_writer.writerow(row)
                        sample_count += 1
                        
                        if args.verbose:
                            print(f"  Angle: {angle:.3f} rad ({math.degrees(angle):.1f}°)")
                        
                        angle += step_size
                        time.sleep(step_delay)
                    
                    # Sweep backward: max to min
                    if args.verbose:
                        print(f"Cycle {cycle_count + 1}: Sweeping backward (max to min)...")
                    
                    angle = max_angle
                    while angle >= min_angle:
                        # Read any available ADC messages continuously
                        if ser.in_waiting > 0:
                            new_data = ser.read(ser.in_waiting)
                            rx_buffer.extend(new_data)
                        
                        # Try to parse messages from buffer
                        while len(rx_buffer) >= 4:
                            # Look for PREFIX
                            if rx_buffer[0] != PREFIX:
                                try:
                                    prefix_idx = rx_buffer.index(PREFIX, 1)
                                    rx_buffer = rx_buffer[prefix_idx:]
                                except ValueError:
                                    rx_buffer.clear()
                                continue
                            
                            # Check if we have enough data for at least the header
                            if len(rx_buffer) < 4:
                                break
                            
                            length = rx_buffer[1]
                            total_size = 4 + length + 1
                            
                            # Check if we have a complete message
                            if len(rx_buffer) < total_size:
                                break
                            
                            # Extract complete message
                            message_data = bytes(rx_buffer[:total_size])
                            rx_buffer = rx_buffer[total_size:]
                            
                            # Parse message
                            parsed = parse_message(message_data)
                            if parsed is None:
                                continue
                            
                            prefix, msg_length, id_val, command, data_bytes, crc = parsed
                            
                            # Check if it's an ADC message
                            if command == LEGS_ADC_COMMAND:
                                timestamp_ms, angles = parse_adc_data(data_bytes)
                                
                                if timestamp_ms is not None:
                                    if len(angles) == NUM_SERVO_CHANNELS:
                                        message_count += 1
                                        unix_receive_time = int(time.time() * 1000)
                                        latest_feedback = (timestamp_ms, angles, unix_receive_time)
                                        if args.verbose and message_count % 10 == 0:
                                            print(f"  Received ADC message {message_count}, device timestamp: {timestamp_ms} ms, first angle: {angles[0]:.3f} rad")
                                    else:
                                        print(f"  WARNING: ADC message has {len(angles)} angles, expected {NUM_SERVO_CHANNELS}")
                                else:
                                    print(f"  WARNING: Failed to parse ADC message timestamp")
                        
                        # Create array of 18 angles (all servos at same angle)
                        angles = [angle] * NUM_SERVO_CHANNELS
                        
                        # Create and send message
                        message = create_joints_message(angles)
                        ser.write(message)
                        
                        # Give a small delay for feedback to arrive after sending command
                        time.sleep(0.01)  # 10ms delay
                        
                        # Read any additional messages that arrived after sending command
                        if ser.in_waiting > 0:
                            new_data = ser.read(ser.in_waiting)
                            rx_buffer.extend(new_data)
                        
                        # Try to parse any new messages
                        while len(rx_buffer) >= 4:
                            # Look for PREFIX
                            if rx_buffer[0] != PREFIX:
                                try:
                                    prefix_idx = rx_buffer.index(PREFIX, 1)
                                    rx_buffer = rx_buffer[prefix_idx:]
                                except ValueError:
                                    rx_buffer.clear()
                                continue
                            
                            # Check if we have enough data for at least the header
                            if len(rx_buffer) < 4:
                                break
                            
                            length = rx_buffer[1]
                            total_size = 4 + length + 1
                            
                            # Check if we have a complete message
                            if len(rx_buffer) < total_size:
                                break
                            
                            # Extract complete message
                            message_data = bytes(rx_buffer[:total_size])
                            rx_buffer = rx_buffer[total_size:]
                            
                            # Parse message
                            parsed = parse_message(message_data)
                            if parsed is None:
                                continue
                            
                            prefix, msg_length, id_val, command, data_bytes, crc = parsed
                            
                            # Check if it's an ADC message
                            if command == LEGS_ADC_COMMAND:
                                timestamp_ms, angles_parsed = parse_adc_data(data_bytes)
                                
                                if timestamp_ms is not None and len(angles_parsed) == NUM_SERVO_CHANNELS:
                                    message_count += 1
                                    unix_receive_time = int(time.time() * 1000)
                                    latest_feedback = (timestamp_ms, angles_parsed, unix_receive_time)
                                    if args.verbose and message_count % 10 == 0:
                                        print(f"  Received ADC message {message_count}, device timestamp: {timestamp_ms} ms")
                        
                        # Increment sample counter for consistent relative time
                        sample_counter += 1
                        
                        # Use latest feedback if available and recent (within 500ms)
                        feedback_angles = None
                        current_time_ms = int(time.time() * 1000)
                        
                        if latest_feedback is not None:
                            device_timestamp, angles_data, unix_receive_time = latest_feedback
                            time_since_feedback = current_time_ms - unix_receive_time
                            if time_since_feedback < 500:  # Use feedback if received within last 500ms
                                feedback_angles = angles_data
                        
                        # Write to CSV - always use sample counter for consistent relative time
                        row = [sample_counter, angle]
                        if feedback_angles is not None:
                            row.extend(feedback_angles)
                        else:
                            # No feedback available, log commanded angle with NaN for feedback
                            row.extend([float('nan')] * NUM_SERVO_CHANNELS)
                        csv_writer.writerow(row)
                        sample_count += 1
                        
                        if args.verbose:
                            print(f"  Angle: {angle:.3f} rad ({math.degrees(angle):.1f}°)")
                        
                        angle -= step_size
                        time.sleep(step_delay)
                    
                    cycle_count += 1
                    
                    if not args.verbose:
                        print(f"Completed cycle {cycle_count}/{args.cycles}")
                    
            except KeyboardInterrupt:
                print()
                print(f"\nStopped after {cycle_count} cycle(s)")
            
            finally:
                csv_file.close()
                
                # Return all servos to center position
                print("Returning all servos to center position...")
                angles = [0.0] * NUM_SERVO_CHANNELS
                message = create_joints_message(angles)
                ser.write(message)
                time.sleep(0.5)
                
                # Stop internal logging if enabled
                if args.log_interval > 0:
                    print("Stopping internal logging...")
                    message = create_stop_log_message()
                    ser.write(message)
                    time.sleep(0.5)  # Give time for logging to stop
                    ser.reset_input_buffer()
                    print("Internal logging stopped")
                    
                    # Read and save internal log data
                    if log_output_path:
                        print(f"Reading internal log data...")
                        total_count, is_active = read_log_metadata(ser)
                        
                        if total_count is not None and total_count > 0:
                            print(f"Found {total_count} log entries, saving to {log_output_path}...")
                            
                            # Open CSV file for writing
                            log_csv_file = open(log_output_path, 'w', newline='')
                            log_csv_writer = csv.writer(log_csv_file)
                            
                            # Write CSV header
                            header = ['index', 'timestamp_ms']
                            for i in range(NUM_SERVO_CHANNELS):
                                header.append(f'servo_angle_{i}')
                            log_csv_writer.writerow(header)
                            
                            # Read entries
                            entries_read = 0
                            for i in range(total_count):
                                timestamp_ms, servo_angles = read_log_entry(ser, i)
                                
                                if timestamp_ms is not None and servo_angles is not None:
                                    row = [i, timestamp_ms] + servo_angles
                                    log_csv_writer.writerow(row)
                                    entries_read += 1
                                
                                time.sleep(0.05)  # Small delay between reads
                            
                            log_csv_file.close()
                            print(f"Saved {entries_read} entries to {log_output_path}")
                        else:
                            print(f"No log entries found (total_count: {total_count})")
                
                # Cleanup: Disable threads
                print("\nCleaning up...")
                try:
                    # Disable ADC USB logging
                    print("Disabling ADC USB logging...")
                    message = create_set_adc_usb_log_message(False)
                    ser.write(message)
                    time.sleep(0.2)
                    
                    # Disable ADC thread
                    print("Disabling ADC thread...")
                    message = create_legs_adc_message(False)
                    ser.write(message)
                    time.sleep(0.2)
                    
                    # Disable servo controller
                    print("Disabling servo controller...")
                    message = create_enable_servo_controller_message(False)
                    ser.write(message)
                    time.sleep(0.2)
                    
                    print("Cleanup complete")
                except Exception as e:
                    print(f"Warning: Error during cleanup: {e}")
                
                print()
                print(f"Total samples logged: {sample_count}")
                print(f"Total ADC messages received: {message_count}")
                if message_count == 0:
                    print("WARNING: No ADC messages were received!")
                    print("  - Check that ADC thread is enabled")
                    print("  - Check that ADC USB logging is enabled")
                    print("  - Check serial connection")
                print(f"Data saved to: {output_path}")
                
    except serial.SerialException as e:
        print(f"Serial port error: {e}")
        print(f"Make sure {serial_port} exists and is not in use by another program")
        sys.exit(1)
    except FileNotFoundError:
        print(f"Serial port {serial_port} not found")
        sys.exit(1)
    except Exception as e:
        print(f"Error: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)

if __name__ == "__main__":
    main()

