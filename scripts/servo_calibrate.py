#!/usr/bin/env python3
"""
Servo Calibration Script
Calibrates ADC to angle conversion for servos by sweeping and collecting data

This script:
1. Disables angle conversion to get raw ADC values
2. Sweeps servo(s) through their range
3. Collects (commanded_angle, raw_adc_value) pairs
4. Fits linear model: adc = adc_zero + adc_scale * angle
5. Calculates calibration values (adc_zero, adc_scale)
6. Prints calibration values
7. Optionally sends them to the device

Usage:
    python servo_calibrate.py [options]
    
Options:
    -p, --port PORT        Serial port path (default: /dev/ttyACM0)
    -c, --channel CH       Servo channel to calibrate (0-17, default: all)
    -s, --speed SPEED      Sweep speed in steps per second (default: 5)
    -r, --range MIN MAX    Angle range in radians (default: -2.356 to 2.356)
    -i, --interval MS      ADC reading interval in milliseconds (default: 10)
    -a, --average COUNT    ADC averaging count (default: 10)
    --send                 Send calibration values to device (requires command support)
    -v, --verbose          Show detailed information
"""

import serial
import struct
import sys
import time
import argparse
import math
import numpy as np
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
SET_ADC_CALIBRATION_COMMAND = _constants['commands']['SET_ADC_CALIBRATION']
ENABLE_SERVO_CONTROLLER_COMMAND = _constants['commands']['ENABLE_SERVO_CONTROLLER']
SAVE_SERVO_SETTINGS_COMMAND = _constants['commands']['SAVE_SERVO_SETTINGS']
REBOOT_DEVICE_COMMAND = _constants['commands']['REBOOT_DEVICE']

NUM_SERVO_CHANNELS = 18

# Servo angle range (radians)
SERVO_MIN_ANGLE_RAD = -2.356  # -135 degrees
SERVO_MAX_ANGLE_RAD = 2.356   # +135 degrees

def calculate_crc(prefix, length, id_val, command, data_bytes):
    """Calculate CRC for command message"""
    sum_bytes = prefix + length + id_val + command
    for byte in data_bytes[:length]:
        sum_bytes += byte
    crc = (0x100 - (sum_bytes & 0xFF)) & 0xFF
    return crc

def create_joints_message(angles):
    """Create a JOINTS command message with 18 servo angles"""
    if len(angles) != NUM_SERVO_CHANNELS:
        raise ValueError(f"Expected {NUM_SERVO_CHANNELS} angles, got {len(angles)}")
    
    length = NUM_SERVO_CHANNELS * 4
    data_bytes = []
    for angle in angles:
        data_bytes.extend(struct.pack('<f', float(angle)))
    
    crc = calculate_crc(PREFIX, length, ID, JOINTS_COMMAND, data_bytes)
    message = struct.pack('B B B B', PREFIX, length, ID, JOINTS_COMMAND)
    message += bytes(data_bytes)
    message += struct.pack('B', crc)
    
    return message

def create_legs_adc_message(enable):
    """Create a LEGS_ADC command message"""
    length = 1
    data = [1 if enable else 0]
    crc = calculate_crc(PREFIX, length, ID, LEGS_ADC_COMMAND, data)
    message = struct.pack('B B B B B B', PREFIX, length, ID, LEGS_ADC_COMMAND, data[0], crc)
    return message

def create_set_adc_interval_message(interval_ms):
    """Create a SET_ADC_INTERVAL command message"""
    length = 4
    data = list(struct.pack('<I', interval_ms))
    crc = calculate_crc(PREFIX, length, ID, SET_ADC_INTERVAL_COMMAND, data)
    message = struct.pack('B B B B I B', PREFIX, length, ID, SET_ADC_INTERVAL_COMMAND, interval_ms, crc)
    return message

def create_set_adc_average_count_message(count):
    """Create a SET_ADC_AVERAGE_COUNT command message"""
    length = 1
    data = [count]
    crc = calculate_crc(PREFIX, length, ID, SET_ADC_AVERAGE_COUNT_COMMAND, data)
    message = struct.pack('B B B B B B', PREFIX, length, ID, SET_ADC_AVERAGE_COUNT_COMMAND, data[0], crc)
    return message

def create_set_adc_usb_log_message(enable):
    """Create a SET_ADC_USB_LOG command message"""
    length = 1
    data = [1 if enable else 0]
    crc = calculate_crc(PREFIX, length, ID, SET_ADC_USB_LOG_COMMAND, data)
    message = struct.pack('B B B B B B', PREFIX, length, ID, SET_ADC_USB_LOG_COMMAND, data[0], crc)
    return message

def create_set_adc_angle_conversion_message(enable):
    """Create a SET_ADC_ANGLE_CONVERSION command message"""
    length = 1
    data = [1 if enable else 0]
    crc = calculate_crc(PREFIX, length, ID, SET_ADC_ANGLE_CONVERSION_COMMAND, data)
    message = struct.pack('B B B B B B', PREFIX, length, ID, SET_ADC_ANGLE_CONVERSION_COMMAND, data[0], crc)
    return message

def create_enable_servo_controller_message(enable):
    """Create an ENABLE_SERVO_CONTROLLER command message"""
    length = 1
    data = [1 if enable else 0]
    crc = calculate_crc(PREFIX, length, ID, ENABLE_SERVO_CONTROLLER_COMMAND, data)
    message = struct.pack('B B B B B B', PREFIX, length, ID, ENABLE_SERVO_CONTROLLER_COMMAND, data[0], crc)
    return message

def create_set_adc_calibration_message(channel, adc_zero, adc_scale):
    """
    Create a SET_ADC_CALIBRATION command message
    
    Args:
        channel: ADC channel (0-17)
        adc_zero: ADC value at zero angle (int16_t)
        adc_scale: ADC units per radian (float)
    
    Returns:
        bytes: Packed message ready to send
    """
    length = 7  # channel (1) + adc_zero (2) + adc_scale (4)
    
    # Pack data: channel + adc_zero (int16_t) + adc_scale (float)
    data_bytes = []
    data_bytes.append(channel)
    data_bytes.extend(struct.pack('<h', int(adc_zero)))  # int16_t, little-endian
    data_bytes.extend(struct.pack('<f', float(adc_scale)))  # float, little-endian
    
    crc = calculate_crc(PREFIX, length, ID, SET_ADC_CALIBRATION_COMMAND, data_bytes)
    
    # Build message
    message = struct.pack('B B B B', PREFIX, length, ID, SET_ADC_CALIBRATION_COMMAND)
    message += bytes(data_bytes)
    message += struct.pack('B', crc)
    
    return message

def create_save_servo_settings_message():
    """Create a SAVE_SERVO_SETTINGS command message"""
    length = 0
    data_bytes = []
    
    crc = calculate_crc(PREFIX, length, ID, SAVE_SERVO_SETTINGS_COMMAND, data_bytes)
    message = struct.pack('B B B B B', PREFIX, length, ID, SAVE_SERVO_SETTINGS_COMMAND, crc)
    
    return message

def create_reboot_device_message():
    """Create a REBOOT_DEVICE command message"""
    length = 0
    data_bytes = []
    
    crc = calculate_crc(PREFIX, length, ID, REBOOT_DEVICE_COMMAND, data_bytes)
    message = struct.pack('B B B B B', PREFIX, length, ID, REBOOT_DEVICE_COMMAND, crc)
    
    return message

def parse_message(data):
    """Parse a command message from raw bytes"""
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
    
    calculated_crc = calculate_crc(prefix, length, id_val, command, data_bytes)
    if calculated_crc != crc:
        return None
    
    if id_val != ID:
        return None
    
    return (prefix, length, id_val, command, data_bytes, crc)

def parse_adc_data(data_bytes):
    """
    Parse ADC data from message data bytes
    When angle conversion is disabled, returns raw ADC values as floats
    
    Returns:
        tuple: (timestamp_ms, values_list) where values_list contains float values (raw ADC or angles)
    """
    if len(data_bytes) < 4:
        return None, []
    
    timestamp_bytes = bytes(data_bytes[0:4])
    timestamp_ms = struct.unpack('<I', timestamp_bytes)[0]
    
    values = []
    offset = 4
    while offset + 4 <= len(data_bytes):
        value_bytes = bytes(data_bytes[offset:offset+4])
        value = struct.unpack('<f', value_bytes)[0]  # float
        values.append(value)
        offset += 4
    
    return timestamp_ms, values

def fit_linear_calibration(angles, adc_values):
    """
    Fit linear calibration: adc = adc_zero + adc_scale * angle
    
    Returns:
        tuple: (adc_zero, adc_scale, r_squared)
    """
    if len(angles) < 2:
        return None, None, 0.0
    
    # Convert to numpy arrays
    angles_arr = np.array(angles)
    adc_arr = np.array(adc_values)
    
    # Fit linear model: adc = a + b * angle
    # Using least squares: adc_scale = slope, adc_zero = intercept
    coeffs = np.polyfit(angles_arr, adc_arr, 1)
    adc_scale = coeffs[0]  # slope
    adc_zero = coeffs[1]    # intercept (ADC value at angle=0)
    
    # Calculate R-squared
    adc_predicted = adc_zero + adc_scale * angles_arr
    ss_res = np.sum((adc_arr - adc_predicted) ** 2)
    ss_tot = np.sum((adc_arr - np.mean(adc_arr)) ** 2)
    r_squared = 1 - (ss_res / ss_tot) if ss_tot > 0 else 0.0
    
    return float(adc_zero), float(adc_scale), float(r_squared)

def main():
    parser = argparse.ArgumentParser(
        description='Calibrate servo ADC to angle conversion',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument('-p', '--port', type=str, default='/dev/ttyACM0',
                       help='Serial port path (default: /dev/ttyACM0)')
    parser.add_argument('-c', '--channel', type=int, default=None,
                       help='Servo channel to calibrate (0-17, default: all)')
    parser.add_argument('-s', '--speed', type=float, default=5.0,
                       help='Sweep speed in steps per second (default: 5)')
    parser.add_argument('-r', '--range', nargs=2, type=float,
                       metavar=('MIN', 'MAX'),
                       default=[SERVO_MIN_ANGLE_RAD, SERVO_MAX_ANGLE_RAD],
                       help=f'Angle range in radians (default: {SERVO_MIN_ANGLE_RAD} to {SERVO_MAX_ANGLE_RAD})')
    parser.add_argument('-i', '--interval', type=int, default=10,
                       help='ADC reading interval in milliseconds (default: 10)')
    parser.add_argument('-a', '--average', type=int, default=10,
                       help='ADC averaging count (default: 10)')
    parser.add_argument('--send', action='store_true',
                       help='Send calibration values to device')
    parser.add_argument('-v', '--verbose', action='store_true',
                       help='Show detailed information')
    
    args = parser.parse_args()
    
    min_angle = args.range[0]
    max_angle = args.range[1]
    
    if min_angle >= max_angle:
        print(f"Error: MIN angle ({min_angle}) must be less than MAX angle ({max_angle})")
        sys.exit(1)
    
    if args.channel is not None and (args.channel < 0 or args.channel >= NUM_SERVO_CHANNELS):
        print(f"Error: Channel must be between 0 and {NUM_SERVO_CHANNELS - 1}")
        sys.exit(1)
    
    # Calculate step size
    step_size = (max_angle - min_angle) / 50.0  # 50 steps per sweep
    step_delay = 1.0 / args.speed
    
    # Configure serial port
    serial_port = args.port
    baud_rate = 115200
    timeout = 0.1
    
    print("Servo Calibration")
    print("=" * 60)
    print(f"Serial port: {serial_port}")
    if args.channel is not None:
        print(f"Calibrating channel: {args.channel}")
    else:
        print(f"Calibrating all channels: 0-{NUM_SERVO_CHANNELS - 1}")
    print(f"Angle range: {min_angle:.3f} to {max_angle:.3f} radians")
    print(f"Step size: {step_size:.4f} radians")
    print(f"Step delay: {step_delay:.3f} seconds")
    print(f"ADC interval: {args.interval}ms")
    print(f"ADC averaging: {args.average} samples")
    print()
    
    try:
        with serial.Serial(serial_port, baud_rate, timeout=timeout) as ser:
            print(f"Connected to {serial_port}")
            
            # Flush any old data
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
            
            # Disable angle conversion to get raw ADC values
            print("Disabling angle conversion to get raw ADC values...")
            message = create_set_adc_angle_conversion_message(False)
            ser.write(message)
            time.sleep(0.2)
            ser.reset_input_buffer()
            print("Angle conversion disabled")
            
            # Enable ADC USB logging
            print("Enabling ADC USB logging...")
            message = create_set_adc_usb_log_message(True)
            ser.write(message)
            time.sleep(0.2)
            ser.reset_input_buffer()
            print("ADC USB logging enabled")
            
            # Wait for settings to take effect
            print("Waiting for settings to take effect...")
            time.sleep(0.5)
            ser.reset_input_buffer()
            print()
            
            # Data collection: {channel: [(angle, adc_value), ...]}
            calibration_data = {ch: [] for ch in range(NUM_SERVO_CHANNELS)}
            
            # Message parsing state
            rx_buffer = bytearray()
            message_count = 0
            
            # Determine which channels to calibrate
            channels_to_calibrate = [args.channel] if args.channel is not None else list(range(NUM_SERVO_CHANNELS))
            
            # Store latest ADC readings
            latest_adc_values = None
            
            # Move servos to initial position and wait for them to settle
            print("Moving servos to initial position...")
            angles = [0.0] * NUM_SERVO_CHANNELS
            for ch in channels_to_calibrate:
                angles[ch] = min_angle
            
            message = create_joints_message(angles)
            ser.write(message)
            
            # Wait for servos to move to initial position
            print(f"Waiting for servos to reach initial position ({min_angle:.3f} rad)...")
            time.sleep(1.0)  # Give servos time to move
            ser.reset_input_buffer()
            print("Ready to start calibration sweep")
            print()
            
            print("Starting calibration sweep...")
            print("Press Ctrl+C to stop")
            print()
            
            try:
                # Sweep forward: min to max
                angle = min_angle
                while angle <= max_angle:
                    # Set servo angles first
                    angles = [0.0] * NUM_SERVO_CHANNELS
                    for ch in channels_to_calibrate:
                        angles[ch] = angle
                    
                    message = create_joints_message(angles)
                    ser.write(message)
                    
                    # Give time for servo to move and ADC to read
                    time.sleep(step_delay)
                    
                    # Read any available ADC messages
                    if ser.in_waiting > 0:
                        new_data = ser.read(ser.in_waiting)
                        rx_buffer.extend(new_data)
                    
                    # Parse messages from buffer
                    while len(rx_buffer) >= 4:
                        if rx_buffer[0] != PREFIX:
                            try:
                                prefix_idx = rx_buffer.index(PREFIX, 1)
                                rx_buffer = rx_buffer[prefix_idx:]
                            except ValueError:
                                rx_buffer.clear()
                            continue
                        
                        if len(rx_buffer) < 4:
                            break
                        
                        length = rx_buffer[1]
                        total_size = 4 + length + 1
                        
                        if len(rx_buffer) < total_size:
                            break
                        
                        message_data = bytes(rx_buffer[:total_size])
                        rx_buffer = rx_buffer[total_size:]
                        
                        parsed = parse_message(message_data)
                        if parsed is None:
                            continue
                        
                        prefix, msg_length, id_val, command, data_bytes, crc = parsed
                        
                        if command == LEGS_ADC_COMMAND:
                            timestamp_ms, values = parse_adc_data(data_bytes)
                            
                            if timestamp_ms is not None and len(values) == NUM_SERVO_CHANNELS:
                                message_count += 1
                                latest_adc_values = values
                    
                    # Store data for calibration (use latest ADC values)
                    if latest_adc_values is not None:
                        for ch in channels_to_calibrate:
                            if ch < len(latest_adc_values):
                                calibration_data[ch].append((angle, latest_adc_values[ch]))
                    
                    if args.verbose:
                        adc_str = ""
                        if latest_adc_values is not None and channels_to_calibrate:
                            ch = channels_to_calibrate[0]
                            if ch < len(latest_adc_values):
                                adc_str = f", ADC: {latest_adc_values[ch]:.1f}"
                        print(f"  Angle: {angle:.3f} rad ({math.degrees(angle):.1f}°){adc_str}")
                    
                    angle += step_size
                
                # Sweep backward: max to min
                angle = max_angle
                while angle >= min_angle:
                    # Set servo angles first
                    angles = [0.0] * NUM_SERVO_CHANNELS
                    for ch in channels_to_calibrate:
                        angles[ch] = angle
                    
                    message = create_joints_message(angles)
                    ser.write(message)
                    
                    # Give time for servo to move and ADC to read
                    time.sleep(step_delay)
                    
                    # Read any available ADC messages
                    if ser.in_waiting > 0:
                        new_data = ser.read(ser.in_waiting)
                        rx_buffer.extend(new_data)
                    
                    # Parse messages from buffer
                    while len(rx_buffer) >= 4:
                        if rx_buffer[0] != PREFIX:
                            try:
                                prefix_idx = rx_buffer.index(PREFIX, 1)
                                rx_buffer = rx_buffer[prefix_idx:]
                            except ValueError:
                                rx_buffer.clear()
                            continue
                        
                        if len(rx_buffer) < 4:
                            break
                        
                        length = rx_buffer[1]
                        total_size = 4 + length + 1
                        
                        if len(rx_buffer) < total_size:
                            break
                        
                        message_data = bytes(rx_buffer[:total_size])
                        rx_buffer = rx_buffer[total_size:]
                        
                        parsed = parse_message(message_data)
                        if parsed is None:
                            continue
                        
                        prefix, msg_length, id_val, command, data_bytes, crc = parsed
                        
                        if command == LEGS_ADC_COMMAND:
                            timestamp_ms, values = parse_adc_data(data_bytes)
                            
                            if timestamp_ms is not None and len(values) == NUM_SERVO_CHANNELS:
                                message_count += 1
                                latest_adc_values = values
                    
                    # Store data for calibration (use latest ADC values)
                    if latest_adc_values is not None:
                        for ch in channels_to_calibrate:
                            if ch < len(latest_adc_values):
                                calibration_data[ch].append((angle, latest_adc_values[ch]))
                    
                    if args.verbose:
                        adc_str = ""
                        if latest_adc_values is not None and channels_to_calibrate:
                            ch = channels_to_calibrate[0]
                            if ch < len(latest_adc_values):
                                adc_str = f", ADC: {latest_adc_values[ch]:.1f}"
                        print(f"  Angle: {angle:.3f} rad ({math.degrees(angle):.1f}°){adc_str}")
                    
                    angle -= step_size
                
            except KeyboardInterrupt:
                print()
                print("\nCalibration sweep interrupted")
            
            finally:
                # Return servos to center
                print("\nReturning servos to center position...")
                angles = [0.0] * NUM_SERVO_CHANNELS
                message = create_joints_message(angles)
                ser.write(message)
                time.sleep(0.5)
                
                # Re-enable angle conversion
                print("Re-enabling angle conversion...")
                message = create_set_adc_angle_conversion_message(True)
                ser.write(message)
                time.sleep(0.2)
                
                # Cleanup
                print("Cleaning up...")
                message = create_set_adc_usb_log_message(False)
                ser.write(message)
                time.sleep(0.2)
                message = create_legs_adc_message(False)
                ser.write(message)
                time.sleep(0.2)
                message = create_enable_servo_controller_message(False)
                ser.write(message)
                time.sleep(0.2)
            
            print()
            print("=" * 60)
            print("CALIBRATION RESULTS")
            print("=" * 60)
            print(f"Total ADC messages received: {message_count}")
            print()
            
            # Calculate calibration for each channel
            calibration_results = {}
            for ch in channels_to_calibrate:
                data_points = calibration_data[ch]
                if len(data_points) < 2:
                    print(f"\nChannel {ch}: INSUFFICIENT DATA ({len(data_points)} points)")
                    continue
                
                angles_list = [point[0] for point in data_points]
                adc_values_list = [point[1] for point in data_points]
                
                adc_zero, adc_scale, r_squared = fit_linear_calibration(angles_list, adc_values_list)
                
                if adc_zero is None:
                    print(f"\nChannel {ch}: CALIBRATION FAILED")
                    continue
                
                calibration_results[ch] = {
                    'adc_zero': int(round(adc_zero)),
                    'adc_scale': adc_scale,
                    'r_squared': r_squared,
                    'samples': len(data_points)
                }
                
                print(f"\nChannel {ch}:")
                print(f"  Samples: {len(data_points)}")
                print(f"  adc_zero: {int(round(adc_zero))} (ADC value at 0 radians)")
                print(f"  adc_scale: {adc_scale:.3f} (ADC units per radian)")
                print(f"  R²: {r_squared:.4f} ({'Excellent' if r_squared > 0.99 else 'Good' if r_squared > 0.95 else 'Fair' if r_squared > 0.9 else 'Poor'})")
                print(f"  ADC range: {min(adc_values_list):.1f} to {max(adc_values_list):.1f}")
            
            # Print summary
            print()
            print("=" * 60)
            print("CALIBRATION SUMMARY")
            print("=" * 60)
            print("Channel | adc_zero | adc_scale    | R²      | Status")
            print("-" * 60)
            for ch in sorted(calibration_results.keys()):
                result = calibration_results[ch]
                status = "OK" if result['r_squared'] > 0.95 else "WARN" if result['r_squared'] > 0.9 else "FAIL"
                print(f"   {ch:2d}   | {result['adc_zero']:8d} | {result['adc_scale']:11.3f} | {result['r_squared']:7.4f} | {status}")
            
            # Optionally send to device
            if args.send:
                print()
                print("=" * 60)
                print("SENDING CALIBRATION TO DEVICE")
                print("=" * 60)
                
                for ch in sorted(calibration_results.keys()):
                    result = calibration_results[ch]
                    print(f"Sending calibration for channel {ch}...")
                    message = create_set_adc_calibration_message(
                        ch, 
                        result['adc_zero'], 
                        result['adc_scale']
                    )
                    ser.write(message)
                    time.sleep(0.1)  # Small delay between messages
                    print(f"  Channel {ch}: adc_zero={result['adc_zero']}, adc_scale={result['adc_scale']:.3f}")
                
                print("\nCalibration values sent to device")
                
                # Save settings to flash
                print("Saving settings to flash...")
                message = create_save_servo_settings_message()
                ser.write(message)
                time.sleep(0.5)  # Give device time to save to flash
                print("✓ Settings saved to flash")
                
                # Reboot device
                print("Rebooting device...")
                message = create_reboot_device_message()
                ser.write(message)
                ser.flush()  # Ensure message is sent before device reboots
                time.sleep(0.2)  # Give device time to process reboot command
                print("✓ Reboot command sent")
            
    except serial.SerialException as e:
        print(f"Serial port error: {e}")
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

