#!/usr/bin/env python3
"""
Position Test with RAM Logging
Moves servos to discrete positions, stays at each position for a set time, then moves to next position

This script:
1. Enables DMA logging (RAM only, no USB traffic)
2. Disables ADC USB logging to avoid USB traffic during test
3. Moves servos to discrete positions with pauses
4. Disables everything
5. Reads log data from RAM using READ_DATA_LOG command
6. Saves log data to CSV file

Usage:
    python position_test_log_ram.py [options]
    
Options:
    -p, --port PORT        Serial port path (default: /dev/ttyACM0)
    -r, --range MIN MAX    Angle range in radians (default: -2.356 to 2.356)
    -s, --step STEP        Step size in radians (default: 0.5)
    -d, --delay MS         Delay at each position in milliseconds (default: 300)
    -c, --cycles CYCLES    Number of complete cycles (default: 1)
    -o, --output FILE      Output CSV file (default: position_test_<timestamp>.csv)
    -i, --interval MS      ADC reading interval in milliseconds (default: 10)
    -a, --average COUNT    ADC averaging count (default: 1)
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
ENABLE_DATA_LOG_COMMAND = _constants['commands']['ENABLE_DATA_LOG']
READ_DATA_LOG_COMMAND = _constants['commands']['READ_DATA_LOG']

NUM_SERVO_CHANNELS = 18
NUM_ADC_CHANNELS = 18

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

def create_enable_data_log_message(enable):
    """Create an ENABLE_DATA_LOG command message"""
    length = 1
    data = [1 if enable else 0]
    
    crc = calculate_crc(PREFIX, length, ID, ENABLE_DATA_LOG_COMMAND, data)
    
    message = struct.pack('B B B B B B',
                          PREFIX,
                          length,
                          ID,
                          ENABLE_DATA_LOG_COMMAND,
                          data[0],
                          crc)
    
    return message

def create_read_data_log_message(index):
    """Create a READ_DATA_LOG command message"""
    length = 4  # Four bytes for index (uint32_t)
    data = list(struct.pack('<I', index))
    
    crc = calculate_crc(PREFIX, length, ID, READ_DATA_LOG_COMMAND, data)
    
    message = struct.pack('B B B B I B',
                          PREFIX,
                          length,
                          ID,
                          READ_DATA_LOG_COMMAND,
                          index,
                          crc)
    
    return message

def create_legs_adc_message(enable):
    """Create a LEGS_ADC command message to enable/disable ADC thread"""
    length = 1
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
    length = 4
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

def read_log_entry(ser, index, verbose=False):
    """
    Read a single log entry from RAM
    
    Args:
        ser: Serial port object
        index: Index of the log entry to read
        verbose: If True, print debug information
    
    Returns:
        tuple: (index, timestamp_ms, adc_values, servo_angles) or (None, None, None, None) on error
    """
    # Clear input buffer before sending request
    ser.reset_input_buffer()
    
    message = create_read_data_log_message(index)
    ser.write(message)
    ser.flush()  # Ensure message is sent
    
    # Wait for response - need to accumulate bytes
    # Expected message size: 4 (header) + 152 (data) + 1 (CRC) = 157 bytes
    response = bytearray()
    start_time = time.time()
    timeout = 1.0  # 1 second timeout
    
    # Read until we have a complete message or timeout
    while time.time() - start_time < timeout:
        if ser.in_waiting > 0:
            new_data = ser.read(ser.in_waiting)
            response.extend(new_data)
            
            # Check if we have enough data for at least the header
            if len(response) >= 4:
                length = response[1]
                total_size = 4 + length + 1
                
                # Check if we have a complete message
                if len(response) >= total_size:
                    break
        
        time.sleep(0.01)  # Small delay to avoid busy waiting
    
    if len(response) < 4:
        if verbose:
            print(f"  No response received for index {index}")
        return None, None, None, None
    
    # Try to find message start (look for PREFIX)
    message_start = -1
    for i in range(len(response)):
        if response[i] == PREFIX:
            message_start = i
            break
    
    if message_start < 0:
        if verbose:
            print(f"  No valid message prefix found for index {index}")
        return None, None, None, None
    
    # Extract message starting from PREFIX
    message_data = bytes(response[message_start:])
    
    if len(message_data) < 4:
        if verbose:
            print(f"  Message too short for index {index}: {len(message_data)} bytes")
        return None, None, None, None
    
    length = message_data[1]
    total_size = 4 + length + 1
    
    if len(message_data) < total_size:
        if verbose:
            print(f"  Incomplete message for index {index}: got {len(message_data)}, need {total_size}")
        return None, None, None, None
    
    parsed = parse_message(message_data[:total_size])
    if parsed is None:
        if verbose:
            print(f"  Failed to parse message for index {index}")
        return None, None, None, None
    
    if parsed[3] != READ_DATA_LOG_COMMAND:
        if verbose:
            print(f"  Wrong command in response for index {index}: got {parsed[3]}, expected {READ_DATA_LOG_COMMAND}")
        return None, None, None, None
    
    data_bytes = parsed[4]
    # Response format: index (4) + timestamp (4) + adc_values[18] (72 bytes, float) + servo_angles[18] (72 bytes, float) = 152 bytes
    if len(data_bytes) < 152:
        if verbose:
            print(f"  Insufficient data in response for index {index}: got {len(data_bytes)}, need 152")
        return None, None, None, None
    
    # Parse response: index (4) + robot_log_data_t (148 bytes)
    # index (4 bytes)
    response_index = struct.unpack('<I', bytes(data_bytes[0:4]))[0]
    
    # Check for error (0xFFFFFFFF)
    if response_index == 0xFFFFFFFF:
        if verbose:
            print(f"  Error response for index {index} (out of range)")
        return None, None, None, None
    
    # timestamp_ms (4 bytes)
    timestamp_ms = struct.unpack('<I', bytes(data_bytes[4:8]))[0]
    
    # adc_values[18] (72 bytes, float each) - now in radians
    adc_values = []
    for i in range(NUM_ADC_CHANNELS):
        offset = 8 + i * 4  # 8 + i*4 (was 8 + i*2 for int16_t)
        if offset + 4 <= len(data_bytes):
            adc_value = struct.unpack('<f', bytes(data_bytes[offset:offset+4]))[0]
            adc_values.append(adc_value)
        else:
            adc_values.append(0.0)
    
    # servo_angles[18] (72 bytes, float each)
    servo_angles = []
    for i in range(NUM_SERVO_CHANNELS):
        offset = 80 + i * 4  # 8 + 72 + i*4 (was 44 + i*4)
        if offset + 4 <= len(data_bytes):
            angle = struct.unpack('<f', bytes(data_bytes[offset:offset+4]))[0]
            servo_angles.append(angle)
        else:
            servo_angles.append(0.0)
    
    return response_index, timestamp_ms, adc_values, servo_angles

def main():
    parser = argparse.ArgumentParser(
        description='Test servo positions with RAM logging',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument('-p', '--port', type=str, default='/dev/ttyACM0',
                       help='Serial port path (default: /dev/ttyACM0)')
    parser.add_argument('-r', '--range', nargs=2, type=float,
                       metavar=('MIN', 'MAX'),
                       default=[SERVO_MIN_ANGLE_RAD, SERVO_MAX_ANGLE_RAD],
                       help=f'Angle range in radians (default: {SERVO_MIN_ANGLE_RAD} to {SERVO_MAX_ANGLE_RAD})')
    parser.add_argument('-s', '--step', type=float, default=0.5,
                       help='Step size in radians (default: 0.5)')
    parser.add_argument('-d', '--delay', type=int, default=300,
                       help='Delay at each position in milliseconds (default: 300)')
    parser.add_argument('-c', '--cycles', type=int, default=1,
                       help='Number of complete cycles (default: 1)')
    parser.add_argument('-o', '--output', type=str, default=None,
                       help='Output CSV file (default: position_test_<timestamp>.csv)')
    parser.add_argument('-i', '--interval', type=int, default=10,
                       help='ADC reading interval in milliseconds (default: 10)')
    parser.add_argument('-a', '--average', type=int, default=1,
                       help='ADC averaging count (1-255, default: 1)')
    parser.add_argument('-v', '--verbose', action='store_true',
                       help='Show detailed information')
    
    args = parser.parse_args()
    
    min_angle = args.range[0]
    max_angle = args.range[1]
    step_size = args.step
    delay_ms = args.delay
    
    if min_angle >= max_angle:
        print(f"Error: MIN angle ({min_angle}) must be less than MAX angle ({max_angle})")
        sys.exit(1)
    
    if step_size <= 0:
        print(f"Error: Step size must be positive (got {step_size})")
        sys.exit(1)
    
    if delay_ms < 0:
        print(f"Error: Delay must be non-negative (got {delay_ms}ms)")
        sys.exit(1)
    
    # Validate interval
    if args.interval < 1:
        print(f"Error: Interval must be at least 1ms (got {args.interval}ms)")
        sys.exit(1)
    
    # Validate average count
    if args.average < 1 or args.average > 255:
        print(f"Error: Average count must be between 1 and 255 (got {args.average})")
        sys.exit(1)
    
    # Generate output filename if not provided
    if args.output:
        output_path = Path(args.output)
    else:
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        output_path = Path(f'position_test_{timestamp}.csv')
    
    # Calculate number of positions
    num_positions = int((max_angle - min_angle) / step_size) + 1
    
    # Configure serial port
    serial_port = args.port
    baud_rate = 115200
    timeout = 1.0  # Increased timeout for reading responses
    
    print("Position Test with RAM Logging")
    print("=" * 60)
    print(f"Serial port: {serial_port}")
    print(f"Output file: {output_path}")
    print(f"Angle range: {min_angle:.3f} to {max_angle:.3f} radians")
    print(f"Step size: {step_size:.4f} radians ({math.degrees(step_size):.1f}°)")
    print(f"Delay per position: {delay_ms}ms")
    print(f"Number of positions per cycle: {num_positions}")
    print(f"Cycles: {args.cycles}")
    print(f"ADC interval: {args.interval}ms")
    print(f"ADC averaging: {args.average} samples")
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
            
            # Enable angle conversion
            print("Enabling angle conversion...")
            message = create_set_adc_angle_conversion_message(True)
            ser.write(message)
            time.sleep(0.2)
            ser.reset_input_buffer()
            print("Angle conversion enabled")
            
            # Disable ADC USB logging (to avoid USB traffic during test)
            print("Disabling ADC USB logging...")
            message = create_set_adc_usb_log_message(False)
            ser.write(message)
            time.sleep(0.2)
            ser.reset_input_buffer()
            print("ADC USB logging disabled")
            
            # Move servos to starting position (min_angle) before enabling logging
            print(f"Moving servos to starting position ({min_angle:.3f} rad)...")
            angles = [min_angle] * NUM_SERVO_CHANNELS
            message = create_joints_message(angles)
            ser.write(message)
            time.sleep(1.0)  # Wait for servos to reach starting position
            print("Servos at starting position")
            
            # Enable DMA logging (after servos are in position)
            print("Enabling DMA logging (RAM only)...")
            message = create_enable_data_log_message(True)
            ser.write(message)
            time.sleep(0.2)
            ser.reset_input_buffer()
            print("DMA logging enabled")
            
            # Final flush and delay
            print("Flushing serial buffer and waiting for settings to take effect...")
            time.sleep(0.5)
            ser.reset_input_buffer()
            time.sleep(0.2)
            
            print()
            print("Starting position test...")
            print("Press Ctrl+C to stop")
            print()
            
            try:
                cycle_count = 0
                while cycle_count < args.cycles:
                    if args.verbose:
                        print(f"Cycle {cycle_count + 1}: Moving through positions...")
                    
                    # Move forward: min to max
                    angle = min_angle
                    position = 0
                    while angle <= max_angle:
                        # Create array of 18 angles (all servos at same angle)
                        angles = [angle] * NUM_SERVO_CHANNELS
                        
                        # Create and send message
                        message = create_joints_message(angles)
                        ser.write(message)
                        
                        if args.verbose:
                            print(f"  Position {position + 1}/{num_positions}: {angle:.3f} rad ({math.degrees(angle):.1f}°)")
                        
                        # Wait at this position
                        time.sleep(delay_ms / 1000.0)
                        
                        angle += step_size
                        position += 1
                    
                    # Move backward: max to min
                    angle = max_angle
                    position = 0
                    while angle >= min_angle:
                        # Create array of 18 angles (all servos at same angle)
                        angles = [angle] * NUM_SERVO_CHANNELS
                        
                        # Create and send message
                        message = create_joints_message(angles)
                        ser.write(message)
                        
                        if args.verbose:
                            print(f"  Position {position + 1}/{num_positions}: {angle:.3f} rad ({math.degrees(angle):.1f}°)")
                        
                        # Wait at this position
                        time.sleep(delay_ms / 1000.0)
                        
                        angle -= step_size
                        position += 1
                    
                    cycle_count += 1
                    
                    if not args.verbose:
                        print(f"Completed cycle {cycle_count}/{args.cycles}")
                    
            except KeyboardInterrupt:
                print()
                print(f"\nStopped after {cycle_count} cycle(s)")
            
            finally:
                # Return all servos to center position
                print("Returning all servos to center position...")
                angles = [0.0] * NUM_SERVO_CHANNELS
                message = create_joints_message(angles)
                ser.write(message)
                time.sleep(0.5)
                
                # Disable DMA logging
                print("Disabling DMA logging...")
                message = create_enable_data_log_message(False)
                ser.write(message)
                time.sleep(0.5)
                ser.reset_input_buffer()
                print("DMA logging disabled")
                
                # Wait a bit for any final DMA transfers to complete
                print("Waiting for DMA transfers to complete...")
                time.sleep(0.5)
                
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
                
                # Clear any remaining data in buffer
                ser.reset_input_buffer()
                time.sleep(0.1)
                
                print()
                print("Reading log data from RAM...")
                
                # Read log entries (try reading up to 1000 entries, stop on error)
                log_entries = []
                max_entries_to_read = 1000
                consecutive_errors = 0
                max_consecutive_errors = 3
                
                for i in range(max_entries_to_read):
                    if args.verbose:
                        print(f"  Reading entry {i}...", end=' ', flush=True)
                    
                    index, timestamp_ms, adc_values, servo_angles = read_log_entry(ser, i, verbose=args.verbose)
                    
                    if timestamp_ms is None:
                        # No more entries or error
                        consecutive_errors += 1
                        if args.verbose:
                            print("failed")
                        
                        # Stop after a few consecutive errors (likely no more entries)
                        if consecutive_errors >= max_consecutive_errors:
                            if args.verbose:
                                print(f"  Stopping after {consecutive_errors} consecutive errors")
                            break
                    else:
                        consecutive_errors = 0
                        log_entries.append((index, timestamp_ms, adc_values, servo_angles))
                        if args.verbose:
                            print(f"OK (timestamp: {timestamp_ms}ms)")
                        elif (i + 1) % 100 == 0:
                            print(f"  Read {i + 1} entries...")
                    
                    # Small delay between reads to avoid overwhelming the system
                    time.sleep(0.05)
                
                print(f"Read {len(log_entries)} log entries from RAM")
                
                # Save to CSV
                if len(log_entries) > 0:
                    print(f"Saving log data to {output_path}...")
                    
                    with open(output_path, 'w', newline='') as csv_file:
                        csv_writer = csv.writer(csv_file)
                        
                        # Write CSV header
                        header = ['index', 'timestamp_ms']
                        for i in range(NUM_ADC_CHANNELS):
                            header.append(f'adc_value_{i}')
                        for i in range(NUM_SERVO_CHANNELS):
                            header.append(f'servo_angle_{i}')
                        csv_writer.writerow(header)
                        
                        # Write log entries
                        for index, timestamp_ms, adc_values, servo_angles in log_entries:
                            row = [index, timestamp_ms]
                            row.extend(adc_values)
                            row.extend(servo_angles)
                            csv_writer.writerow(row)
                    
                    print(f"Saved {len(log_entries)} entries to {output_path}")
                else:
                    print("No log entries found in RAM")
                
                print()
                print("Cleanup complete")
                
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

