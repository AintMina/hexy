#!/usr/bin/env python3
"""
IMU Data Logger
Logs accelerometer and gyroscope data from the IMU sensor

This script:
1. Enables IMU accelerometer and/or gyroscope
2. Enables IMU USB logging
3. Reads IMU data messages and logs them to CSV
4. Disables IMU sensors and USB logging at the end

Usage:
    python log_imu.py [options]
    
Options:
    -p, --port PORT        Serial port path (default: /dev/ttyACM0)
    -o, --output FILE      Output CSV file (default: imu_log_<timestamp>.csv)
    -a, --accel            Enable accelerometer (default: True)
    --no-accel             Disable accelerometer
    -g, --gyro             Enable gyroscope (default: True)
    --no-gyro              Disable gyroscope
    -d, --duration SEC     Logging duration in seconds (default: 10, 0 = infinite)
    -v, --verbose          Show detailed information
"""

import serial
import struct
import sys
import time
import csv
import argparse
from datetime import datetime
from pathlib import Path
from parse_header import get_message_constants

# Get constants from header file
_constants = get_message_constants()
PREFIX = _constants['PREFIX']
ID = _constants['ID']
COMMANDS = _constants['commands']

ENABLE_IMU_ACCEL_COMMAND = COMMANDS.get('ENABLE_IMU_ACCEL', 70)
ENABLE_IMU_GYRO_COMMAND = COMMANDS.get('ENABLE_IMU_GYRO', 71)
GET_IMU_DATA_COMMAND = COMMANDS.get('GET_IMU_DATA', 72)
SET_IMU_USB_LOG_COMMAND = COMMANDS.get('SET_IMU_USB_LOG', 73)
GET_IMU_CONFIG_COMMAND = COMMANDS.get('GET_IMU_CONFIG', 74)
SET_IMU_CONFIG_COMMAND = COMMANDS.get('SET_IMU_CONFIG', 75)

def calculate_crc(prefix, length, id_val, command, data_bytes):
    """
    Calculate CRC for command message - matches C implementation exactly
    """
    sum_bytes = prefix + length + id_val + command
    for byte in data_bytes[:length]:
        sum_bytes += byte
    crc = (0x100 - (sum_bytes & 0xFF)) & 0xFF
    return crc

def create_message(command, data_bytes):
    """
    Create a command message
    
    Args:
        command: Command ID
        data_bytes: List of data bytes (or empty list)
    
    Returns:
        bytes: Packed message ready to send
    """
    length = len(data_bytes)
    crc = calculate_crc(PREFIX, length, ID, command, data_bytes)
    
    message = struct.pack('B B B B', PREFIX, length, ID, command)
    if data_bytes:
        message += bytes(data_bytes)
    message += struct.pack('B', crc)
    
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
    
    if len(data) < (4 + length + 1):
        return None
    
    data_bytes = list(data[4:4+length])
    crc = data[4+length]
    
    # Verify CRC
    calculated_crc = calculate_crc(prefix, length, id_val, command, data_bytes)
    if calculated_crc != crc:
        return None
    
    return (prefix, length, id_val, command, data_bytes, crc)

def read_response(ser, timeout=1.0, verbose=False):
    """
    Read a response message from serial port
    
    Returns:
        tuple: (command, data_bytes) or (None, None) on error/timeout
    """
    response = bytearray()
    start_time = time.time()
    
    while time.time() - start_time < timeout:
        try:
            if not ser.is_open:
                if verbose:
                    print("Serial port is closed")
                return (None, None)
            
            if ser.in_waiting > 0:
                new_data = ser.read(ser.in_waiting)
                response.extend(new_data)
        except (serial.SerialException, OSError) as e:
            if verbose:
                print(f"Serial read error: {e}")
            return (None, None)
        
        # Try to find message start (look for PREFIX)
        message_start = -1
        for i in range(len(response)):
            if response[i] == PREFIX:
                message_start = i
                break
        
        if message_start >= 0:
            # Extract message starting from PREFIX
            message_data = bytes(response[message_start:])
            
            if len(message_data) >= 4:
                length = message_data[1]
                total_size = 4 + length + 1
                
                if len(message_data) >= total_size:
                    parsed = parse_message(message_data[:total_size])
                    if parsed is not None:
                        return (parsed[3], parsed[4])
                    else:
                        # Invalid message, remove prefix and continue
                        response = response[message_start+1:]
        
        time.sleep(0.01)
    
    return (None, None)

def main():
    parser = argparse.ArgumentParser(description='Log IMU data from servo2350 board')
    parser.add_argument('-p', '--port', default='/dev/ttyACM0', help='Serial port path')
    parser.add_argument('-o', '--output', default=None, help='Output CSV file')
    parser.add_argument('-a', '--accel', action='store_true', default=True, help='Enable accelerometer')
    parser.add_argument('--no-accel', dest='accel', action='store_false', help='Disable accelerometer')
    parser.add_argument('-g', '--gyro', action='store_true', default=True, help='Enable gyroscope')
    parser.add_argument('--no-gyro', dest='gyro', action='store_false', help='Disable gyroscope')
    parser.add_argument('-d', '--duration', type=float, default=10.0, help='Logging duration in seconds (0 = infinite)')
    parser.add_argument('-r', '--odr', type=int, default=0xF, help='IMU ODR value (0x3-0xF, default: 0xF = 1.5625 Hz slowest, 0x3 = 6.4kHz fastest)')
    parser.add_argument('--accel-pwr-mode', type=int, default=None, 
                       help='Accelerometer power mode (0=OFF, 2=LP, 3=LN, default: keep current or use 2)')
    parser.add_argument('--gyro-pwr-mode', type=int, default=None,
                       help='Gyroscope power mode (0=OFF, 1=STANDBY, 2=LP, 3=LN, default: keep current or use 2)')
    parser.add_argument('--accel-fs', type=int, default=None,
                       help='Accelerometer full-scale range (0x0-0x4: 0=16G, 1=8G, 2=4G, 3=2G, 4=1G, default: keep current or use 0x0)')
    parser.add_argument('--gyro-fs', type=int, default=None,
                       help='Gyroscope full-scale range (0-8: 0=2000dps, 1=1000dps, 2=500dps, 3=250dps, 4=125dps, 5=62.5dps, 6=31.25dps, 7=15.625dps, 8=7.8125dps, default: keep current or use 0x0)')
    parser.add_argument('--accel-lpf', type=int, default=None,
                       help='Accelerometer low-pass filter (0-7: higher = more filtering, default: keep current or use 4)')
    parser.add_argument('--gyro-lpf', type=int, default=None,
                       help='Gyroscope low-pass filter (0-7: higher = more filtering, default: keep current or use 4)')
    parser.add_argument('-v', '--verbose', action='store_true', help='Show detailed information')
    
    args = parser.parse_args()
    
    # Generate output filename if not provided
    if args.output is None:
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        args.output = f'imu_log_{timestamp}.csv'
    
    # Validate that at least one sensor is enabled
    if not args.accel and not args.gyro:
        print("Error: At least one sensor (accelerometer or gyroscope) must be enabled")
        sys.exit(1)
    
    # Validate ODR value
    if args.odr < 0x3 or args.odr > 0xF:
        print(f"Error: ODR value must be between 0x3 and 0xF (got 0x{args.odr:X})")
        sys.exit(1)
    
    # Validate power mode values
    if args.accel_pwr_mode is not None and args.accel_pwr_mode not in [0, 2, 3]:
        print(f"Error: Accelerometer power mode must be 0 (OFF), 2 (LP), or 3 (LN)")
        sys.exit(1)
    if args.gyro_pwr_mode is not None and args.gyro_pwr_mode not in [0, 1, 2, 3]:
        print(f"Error: Gyroscope power mode must be 0 (OFF), 1 (STANDBY), 2 (LP), or 3 (LN)")
        sys.exit(1)
    
    # Validate full-scale range values
    if args.accel_fs is not None and (args.accel_fs < 0 or args.accel_fs > 4):
        print(f"Error: Accelerometer FS must be between 0 and 4 (got {args.accel_fs})")
        sys.exit(1)
    if args.gyro_fs is not None and (args.gyro_fs < 0 or args.gyro_fs > 8):
        print(f"Error: Gyroscope FS must be between 0 and 8 (got {args.gyro_fs})")
        sys.exit(1)
    
    # Validate LPF values
    if args.accel_lpf is not None and (args.accel_lpf < 0 or args.accel_lpf > 7):
        print(f"Error: Accelerometer LPF must be between 0 and 7 (got {args.accel_lpf})")
        sys.exit(1)
    if args.gyro_lpf is not None and (args.gyro_lpf < 0 or args.gyro_lpf > 7):
        print(f"Error: Gyroscope LPF must be between 0 and 7 (got {args.gyro_lpf})")
        sys.exit(1)
    
    print(f"IMU Data Logger")
    print(f"Port: {args.port}")
    print(f"Output: {args.output}")
    print(f"Accelerometer: {'Enabled' if args.accel else 'Disabled'}")
    print(f"Gyroscope: {'Enabled' if args.gyro else 'Disabled'}")
    print(f"ODR: 0x{args.odr:X}")
    if args.accel_pwr_mode is not None:
        pwr_names = {0: 'OFF', 2: 'LP', 3: 'LN'}
        print(f"Accel Power Mode: {args.accel_pwr_mode} ({pwr_names.get(args.accel_pwr_mode, 'Unknown')})")
    if args.gyro_pwr_mode is not None:
        pwr_names = {0: 'OFF', 1: 'STANDBY', 2: 'LP', 3: 'LN'}
        print(f"Gyro Power Mode: {args.gyro_pwr_mode} ({pwr_names.get(args.gyro_pwr_mode, 'Unknown')})")
    if args.accel_fs is not None:
        fs_names = {0: '16G', 1: '8G', 2: '4G', 3: '2G', 4: '1G'}
        print(f"Accel FS: 0x{args.accel_fs:X} ({fs_names.get(args.accel_fs, 'Unknown')})")
    if args.gyro_fs is not None:
        fs_names = {0: '2000dps', 1: '1000dps', 2: '500dps', 3: '250dps', 4: '125dps', 
                   5: '62.5dps', 6: '31.25dps', 7: '15.625dps', 8: '7.8125dps'}
        print(f"Gyro FS: {args.gyro_fs} ({fs_names.get(args.gyro_fs, 'Unknown')})")
    if args.accel_lpf is not None:
        print(f"Accel LPF: {args.accel_lpf} (higher = more filtering)")
    if args.gyro_lpf is not None:
        print(f"Gyro LPF: {args.gyro_lpf} (higher = more filtering)")
    print(f"Duration: {args.duration if args.duration > 0 else 'Infinite'} seconds")
    print()
    
    try:
        with serial.Serial(args.port, 115200, timeout=1) as ser:
            print(f"Connected to {args.port}")
            
            # Flush any old data from the serial buffer
            ser.reset_input_buffer()
            time.sleep(0.1)
            
            # Get current IMU configuration
            print("Reading current IMU configuration...")
            message = create_message(GET_IMU_CONFIG_COMMAND, [])
            ser.write(message)
            ser.flush()
            time.sleep(0.2)
            
            command, data_bytes = read_response(ser, timeout=1.0, verbose=args.verbose)
            if command != GET_IMU_CONFIG_COMMAND or len(data_bytes) < 8:
                print("Warning: Failed to read IMU configuration, using defaults")
                # Default values - optimized for robot motion tracking
                original_config = {
                    'accel_pwr_mode': 3,  # LN mode (Low Noise)
                    'accel_odr': 0x9,     # 100 Hz
                    'accel_fs': 0x0,      # FS 0x0 = 16G
                    'accel_lpf': 4,       # LPF 4 = moderate filtering
                    'gyro_pwr_mode': 3,   # LN mode (Low Noise)
                    'gyro_odr': 0x9,      # 100 Hz
                    'gyro_fs': 0x0,       # FS 0x0 = 2000dps
                    'gyro_lpf': 4         # LPF 4 = moderate filtering
                }
            else:
                # Parse current config: 8 bytes
                original_config = {
                    'accel_pwr_mode': data_bytes[0],
                    'accel_odr': data_bytes[1],
                    'accel_fs': data_bytes[2],
                    'accel_lpf': data_bytes[3],
                    'gyro_pwr_mode': data_bytes[4],
                    'gyro_odr': data_bytes[5],
                    'gyro_fs': data_bytes[6],
                    'gyro_lpf': data_bytes[7]
                }
                if args.verbose:
                    print(f"  Current config: accel_odr=0x{original_config['accel_odr']:02X}, "
                          f"gyro_odr=0x{original_config['gyro_odr']:02X}")
            
            ser.reset_input_buffer()
            
            # Set IMU configuration for enabled sensors
            print(f"Setting IMU configuration...")
            new_config = original_config.copy()
            
            if args.accel:
                new_config['accel_odr'] = args.odr
                # Use provided power mode, or default to 3 (LN) if not specified
                if args.accel_pwr_mode is not None:
                    new_config['accel_pwr_mode'] = args.accel_pwr_mode
                elif new_config['accel_pwr_mode'] == 0:  # If currently OFF, set to LN
                    new_config['accel_pwr_mode'] = 3
                # Use provided FS, or default to 0x0 if not specified
                if args.accel_fs is not None:
                    new_config['accel_fs'] = args.accel_fs
                elif new_config['accel_fs'] not in [0, 1, 2, 3, 4]:  # If invalid, set to 0x0
                    new_config['accel_fs'] = 0x0
                # Use provided LPF, or default to 4 if not specified
                if args.accel_lpf is not None:
                    new_config['accel_lpf'] = args.accel_lpf
                elif 'accel_lpf' not in new_config or new_config['accel_lpf'] not in range(8):  # If invalid, set to 4
                    new_config['accel_lpf'] = 4
            
            if args.gyro:
                new_config['gyro_odr'] = args.odr
                # Use provided power mode, or default to 3 (LN) if not specified
                if args.gyro_pwr_mode is not None:
                    new_config['gyro_pwr_mode'] = args.gyro_pwr_mode
                elif new_config['gyro_pwr_mode'] == 0:  # If currently OFF, set to LN
                    new_config['gyro_pwr_mode'] = 3
                # Use provided FS, or default to 0x0 if not specified
                if args.gyro_fs is not None:
                    new_config['gyro_fs'] = args.gyro_fs
                elif new_config['gyro_fs'] not in [0, 1, 2, 3, 4, 5, 6, 7, 8]:  # If invalid, set to 0x0
                    new_config['gyro_fs'] = 0x0
                # Use provided LPF, or default to 4 if not specified
                if args.gyro_lpf is not None:
                    new_config['gyro_lpf'] = args.gyro_lpf
                elif 'gyro_lpf' not in new_config or new_config['gyro_lpf'] not in range(8):  # If invalid, set to 4
                    new_config['gyro_lpf'] = 4
            
            # Send SET_IMU_CONFIG command with new settings (8 bytes)
            config_data = [
                new_config['accel_pwr_mode'],
                new_config['accel_odr'],
                new_config['accel_fs'],
                new_config['accel_lpf'],
                new_config['gyro_pwr_mode'],
                new_config['gyro_odr'],
                new_config['gyro_fs'],
                new_config['gyro_lpf']
            ]
            message = create_message(SET_IMU_CONFIG_COMMAND, config_data)
            ser.write(message)
            ser.flush()
            time.sleep(0.5)  # Give time for IMU to reconfigure
            ser.reset_input_buffer()
            print("IMU ODR configured")
            
            # Enable accelerometer if requested
            if args.accel:
                print("Enabling accelerometer...")
                message = create_message(ENABLE_IMU_ACCEL_COMMAND, [1])
                ser.write(message)
                time.sleep(0.5)
                ser.reset_input_buffer()
                print("Accelerometer enabled")
            
            # Enable gyroscope if requested
            if args.gyro:
                print("Enabling gyroscope...")
                message = create_message(ENABLE_IMU_GYRO_COMMAND, [1])
                ser.write(message)
                time.sleep(0.5)
                ser.reset_input_buffer()
                print("Gyroscope enabled")
            
            # Enable USB logging
            print("Enabling IMU USB logging...")
            message = create_message(SET_IMU_USB_LOG_COMMAND, [1])
            ser.write(message)
            time.sleep(0.2)
            ser.reset_input_buffer()
            print("IMU USB logging enabled")
            
            print("Starting data logging...")
            print("Press Ctrl+C to stop\n")
            
            # Ensure output directory exists
            output_path = Path(args.output)
            output_path.parent.mkdir(parents=True, exist_ok=True)
            
            # Open CSV file for writing
            with open(args.output, 'w', newline='') as csvfile:
                writer = csv.writer(csvfile)
                
                # Write header
                writer.writerow([
                    'timestamp_ms',
                    'accel_x', 'accel_y', 'accel_z',
                    'gyro_x', 'gyro_y', 'gyro_z'
                ])
                
                sample_count = 0
                start_time = time.time()
                last_print_time = start_time
                
                try:
                    while True:
                        # Check if serial port is still open
                        if not ser.is_open:
                            print("\nSerial port closed unexpectedly")
                            break
                        
                        # Check duration limit
                        if args.duration > 0 and (time.time() - start_time) >= args.duration:
                            print(f"\nDuration limit reached ({args.duration} seconds)")
                            break
                        
                        # Read response
                        try:
                            command, data_bytes = read_response(ser, timeout=0.5, verbose=args.verbose)
                        except (serial.SerialException, OSError) as e:
                            print(f"\nSerial port error during read: {e}")
                            break
                        
                        if command == GET_IMU_DATA_COMMAND:
                            if data_bytes is None:
                                if args.verbose:
                                    print("Received GET_IMU_DATA command but data_bytes is None")
                                continue
                            
                            if len(data_bytes) < 16:
                                if args.verbose:
                                    print(f"Received GET_IMU_DATA command but data length is {len(data_bytes)} (expected 16)")
                                continue
                            
                            # Parse IMU data: timestamp (4) + accel[3] (6) + gyro[3] (6) = 16 bytes
                            timestamp_ms = struct.unpack('<I', bytes(data_bytes[0:4]))[0]
                            accel_x = struct.unpack('<h', bytes(data_bytes[4:6]))[0]
                            accel_y = struct.unpack('<h', bytes(data_bytes[6:8]))[0]
                            accel_z = struct.unpack('<h', bytes(data_bytes[8:10]))[0]
                            gyro_x = struct.unpack('<h', bytes(data_bytes[10:12]))[0]
                            gyro_y = struct.unpack('<h', bytes(data_bytes[12:14]))[0]
                            gyro_z = struct.unpack('<h', bytes(data_bytes[14:16]))[0]
                            
                            # Write to CSV
                            writer.writerow([
                                timestamp_ms,
                                accel_x, accel_y, accel_z,
                                gyro_x, gyro_y, gyro_z
                            ])
                            csvfile.flush()  # Ensure data is written immediately
                            
                            sample_count += 1
                            
                            # Print status every second
                            current_time = time.time()
                            if current_time - last_print_time >= 1.0:
                                elapsed = current_time - start_time
                                rate = sample_count / elapsed if elapsed > 0 else 0
                                print(f"Logged {sample_count} samples ({rate:.1f} Hz) - "
                                      f"Accel: [{accel_x:6d}, {accel_y:6d}, {accel_z:6d}] "
                                      f"Gyro: [{gyro_x:6d}, {gyro_y:6d}, {gyro_z:6d}]")
                                last_print_time = current_time
                            
                            if args.verbose:
                                print(f"  Timestamp: {timestamp_ms} ms, "
                                      f"Accel: [{accel_x}, {accel_y}, {accel_z}], "
                                      f"Gyro: [{gyro_x}, {gyro_y}, {gyro_z}]")
                        elif command is not None:
                            # Log all received commands for debugging - this helps identify what's being sent
                            print(f"DEBUG: Received command: {command} (expected {GET_IMU_DATA_COMMAND}), data length: {len(data_bytes) if data_bytes else 0}")
                            if args.verbose and data_bytes:
                                print(f"  Data bytes: {[hex(b) for b in data_bytes[:20]]}")  # Print first 20 bytes
                
                except KeyboardInterrupt:
                    print("\n\nStopping...")
            
            # Disable USB logging
            print("Disabling IMU USB logging...")
            message = create_message(SET_IMU_USB_LOG_COMMAND, [0])
            ser.write(message)
            time.sleep(0.2)
            
            # Disable sensors
            if args.accel:
                print("Disabling accelerometer...")
                message = create_message(ENABLE_IMU_ACCEL_COMMAND, [0])
                ser.write(message)
                time.sleep(0.2)
            
            if args.gyro:
                print("Disabling gyroscope...")
                message = create_message(ENABLE_IMU_GYRO_COMMAND, [0])
                ser.write(message)
                time.sleep(0.2)
            
            # Restore original IMU configuration
            print("Restoring original IMU configuration...")
            restore_config_data = [
                original_config['accel_pwr_mode'],
                original_config['accel_odr'],
                original_config['accel_fs'],
                original_config.get('accel_lpf', 4),  # Default to 4 if not in original config
                original_config['gyro_pwr_mode'],
                original_config['gyro_odr'],
                original_config['gyro_fs'],
                original_config.get('gyro_lpf', 4)    # Default to 4 if not in original config
            ]
            message = create_message(SET_IMU_CONFIG_COMMAND, restore_config_data)
            ser.write(message)
            ser.flush()
            time.sleep(0.2)
            
            print(f"\nLogging complete!")
            print(f"Total samples: {sample_count}")
            print(f"Output file: {args.output}")
            
    except serial.SerialException as e:
        print(f"Serial port error: {e}")
        print(f"Make sure {args.port} exists and is not in use by another program")
        sys.exit(1)
    except FileNotFoundError as e:
        # Check if it's actually a serial port issue or file issue
        error_str = str(e).lower()
        if 'tty' in error_str or args.port in error_str or 'serial' in error_str:
            print(f"Serial port {args.port} not found: {e}")
        else:
            print(f"File not found: {e}")
            print(f"Make sure the output directory exists and is writable")
        sys.exit(1)
    except Exception as e:
        print(f"Error: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)

if __name__ == '__main__':
    main()

