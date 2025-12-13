#!/usr/bin/env python3
"""
IMU Test Runner Script
Runs IMU configuration tests with settings from tests/imu.csv and generates plots

This script:
1. Reads test settings from tests/imu.csv (one test per line)
2. Sets IMU configuration for each test
3. Collects IMU data for specified duration
4. Saves data to CSV files
5. Optionally generates plots using plot_imu.py

CSV format (tests/imu.csv):
    accel_pwr_mode,accel_odr,accel_fs,accel_lpf,gyro_pwr_mode,gyro_odr,gyro_fs,gyro_lpf,enable_accel,enable_gyro,duration,port,output
    - accel_pwr_mode, gyro_pwr_mode: Power mode (0=OFF, 2=LP, 3=LN)
    - accel_odr, gyro_odr: ODR value (0x3-0xF, hex format)
    - accel_fs, gyro_fs: Full-scale range (0-4 for accel, 0-8 for gyro)
    - accel_lpf, gyro_lpf: Low-pass filter (0-7)
    - enable_accel, enable_gyro: 1 to enable, 0 to disable
    - duration: Test duration in seconds
    - port: Serial port path (optional, defaults to /dev/ttyACM0)
    - output: Output CSV filename (optional, auto-generated if not provided)

Usage:
    python imu_test.py [options]
    
Options:
    -c, --config FILE    Path to CSV config file (default: tests/imu.csv)
    -p, --port PORT       Override serial port for all tests
    -o, --output DIR      Output directory for data files (default: tests/imu)
    -v, --verbose         Show detailed output
    --no-plot            Skip plot generation
"""

import csv
import subprocess
import sys
import argparse
import time
from pathlib import Path
from datetime import datetime

# Import functions from log_imu.py
SCRIPT_DIR = Path(__file__).parent
sys.path.insert(0, str(SCRIPT_DIR))

# Import from parse_header for constants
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

import serial
import struct

def calculate_crc(prefix, length, id_val, command, data_bytes):
    """Calculate CRC for command message"""
    sum_bytes = prefix + length + id_val + command
    for byte in data_bytes[:length]:
        sum_bytes += byte
    crc = (0x100 - (sum_bytes & 0xFF)) & 0xFF
    return crc

def create_message(command, data_bytes):
    """Create a command message"""
    length = len(data_bytes)
    crc = calculate_crc(PREFIX, length, ID, command, data_bytes)
    
    message = struct.pack('B B B B', PREFIX, length, ID, command)
    if data_bytes:
        message += bytes(data_bytes)
    message += struct.pack('B', crc)
    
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
    """Read a response message from serial port"""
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

PLOT_SCRIPT = SCRIPT_DIR / 'plot_imu.py'

def run_command(cmd, verbose=False):
    """Run a command and return success status"""
    if verbose:
        print(f"Running: {' '.join(cmd)}")
    
    try:
        result = subprocess.run(
            cmd,
            check=True,
            capture_output=not verbose,
            text=True
        )
        if verbose and result.stdout:
            print(result.stdout)
        return True
    except subprocess.CalledProcessError as e:
        print(f"Error running command: {' '.join(cmd)}")
        if e.stderr:
            print(f"Error output: {e.stderr}")
        return False
    except FileNotFoundError:
        print(f"Error: Script not found: {cmd[0]}")
        return False

def read_test_config(config_file):
    """Read test configuration from CSV file"""
    tests = []
    
    try:
        with open(config_file, 'r', newline='') as f:
            reader = csv.DictReader(f)
            
            # Check required columns
            required_cols = ['accel_pwr_mode', 'accel_odr', 'accel_fs', 'accel_lpf',
                           'gyro_pwr_mode', 'gyro_odr', 'gyro_fs', 'gyro_lpf',
                           'enable_accel', 'enable_gyro', 'duration']
            for row_num, row in enumerate(reader, start=2):  # Start at 2 (header is row 1)
                # Skip empty rows
                if not any(row.values()):
                    continue
                
                # Skip comment rows (rows starting with #)
                first_value = next(iter(row.values()), '').strip() if row.values() else ''
                if first_value.startswith('#'):
                    continue
                
                # Check if all required columns are present
                missing = [col for col in required_cols if col not in row]
                if missing:
                    print(f"Warning: Row {row_num} missing columns: {missing}. Skipping.")
                    continue
                
                try:
                    # Parse ODR as hex if it's a string, otherwise as int
                    accel_odr = row['accel_odr']
                    if isinstance(accel_odr, str) and accel_odr.startswith('0x'):
                        accel_odr = int(accel_odr, 16)
                    else:
                        accel_odr = int(accel_odr)
                    
                    gyro_odr = row['gyro_odr']
                    if isinstance(gyro_odr, str) and gyro_odr.startswith('0x'):
                        gyro_odr = int(gyro_odr, 16)
                    else:
                        gyro_odr = int(gyro_odr)
                    
                    test = {
                        'accel_pwr_mode': int(row['accel_pwr_mode']),
                        'accel_odr': accel_odr,
                        'accel_fs': int(row['accel_fs']),
                        'accel_lpf': int(row['accel_lpf']),
                        'gyro_pwr_mode': int(row['gyro_pwr_mode']),
                        'gyro_odr': gyro_odr,
                        'gyro_fs': int(row['gyro_fs']),
                        'gyro_lpf': int(row['gyro_lpf']),
                        'enable_accel': int(row['enable_accel']) != 0,
                        'enable_gyro': int(row['enable_gyro']) != 0,
                        'duration': float(row['duration']),
                        'port': row.get('port', '/dev/ttyACM0').strip() or '/dev/ttyACM0',
                        'output': row.get('output', '').strip() or None
                    }
                    
                    # Validate values
                    if test['accel_pwr_mode'] not in [0, 2, 3]:
                        print(f"Warning: Row {row_num} has invalid accel_pwr_mode ({test['accel_pwr_mode']}). Skipping.")
                        continue
                    if test['gyro_pwr_mode'] not in [0, 1, 2, 3]:
                        print(f"Warning: Row {row_num} has invalid gyro_pwr_mode ({test['gyro_pwr_mode']}). Skipping.")
                        continue
                    if test['accel_odr'] < 0x3 or test['accel_odr'] > 0xF:
                        print(f"Warning: Row {row_num} has invalid accel_odr (0x{test['accel_odr']:X}). Skipping.")
                        continue
                    if test['gyro_odr'] < 0x3 or test['gyro_odr'] > 0xF:
                        print(f"Warning: Row {row_num} has invalid gyro_odr (0x{test['gyro_odr']:X}). Skipping.")
                        continue
                    if test['accel_fs'] < 0 or test['accel_fs'] > 4:
                        print(f"Warning: Row {row_num} has invalid accel_fs ({test['accel_fs']}). Skipping.")
                        continue
                    if test['gyro_fs'] < 0 or test['gyro_fs'] > 8:
                        print(f"Warning: Row {row_num} has invalid gyro_fs ({test['gyro_fs']}). Skipping.")
                        continue
                    if test['accel_lpf'] < 0 or test['accel_lpf'] > 7:
                        print(f"Warning: Row {row_num} has invalid accel_lpf ({test['accel_lpf']}). Skipping.")
                        continue
                    if test['gyro_lpf'] < 0 or test['gyro_lpf'] > 7:
                        print(f"Warning: Row {row_num} has invalid gyro_lpf ({test['gyro_lpf']}). Skipping.")
                        continue
                    if test['duration'] <= 0:
                        print(f"Warning: Row {row_num} has invalid duration ({test['duration']}). Skipping.")
                        continue
                    if not test['enable_accel'] and not test['enable_gyro']:
                        print(f"Warning: Row {row_num} has both sensors disabled. Skipping.")
                        continue
                    
                    tests.append(test)
                except (ValueError, KeyError) as e:
                    print(f"Warning: Row {row_num} has invalid data: {e}. Skipping.")
                    continue
                    
    except FileNotFoundError:
        print(f"Error: Config file not found: {config_file}")
        return []
    except Exception as e:
        print(f"Error reading config file: {e}")
        return []
    
    return tests

def run_imu_test(test, port_override=None, output_dir=None, verbose=False):
    """Run IMU test and return CSV output path"""
    port = port_override or test['port']
    
    # Generate output filename if not provided
    if test['output']:
        # Handle both relative and absolute paths
        output_path = Path(test['output'])
        if output_path.is_absolute():
            csv_file = output_path
        else:
            # If relative, use output_dir as base, or project root if output_dir is None
            if output_dir:
                csv_file = output_dir / output_path
            else:
                # Default to project root
                csv_file = SCRIPT_DIR.parent / output_path
    else:
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        if output_dir:
            csv_file = output_dir / f"imu_test_{timestamp}.csv"
        else:
            csv_file = SCRIPT_DIR.parent / 'tests' / 'imu' / f"imu_test_{timestamp}.csv"
    
    # Ensure the directory exists
    csv_file.parent.mkdir(parents=True, exist_ok=True)
    
    try:
        with serial.Serial(port, 115200, timeout=1) as ser:
            if verbose:
                print(f"Connected to {port}")
            
            # Flush any old data
            ser.reset_input_buffer()
            time.sleep(0.1)
            
            # Set IMU configuration
            if verbose:
                print("Setting IMU configuration...")
            config_data = [
                test['accel_pwr_mode'],
                test['accel_odr'],
                test['accel_fs'],
                test['accel_lpf'],
                test['gyro_pwr_mode'],
                test['gyro_odr'],
                test['gyro_fs'],
                test['gyro_lpf']
            ]
            message = create_message(SET_IMU_CONFIG_COMMAND, config_data)
            ser.write(message)
            ser.flush()
            time.sleep(0.5)
            ser.reset_input_buffer()
            
            # Enable sensors
            if test['enable_accel']:
                if verbose:
                    print("Enabling accelerometer...")
                message = create_message(ENABLE_IMU_ACCEL_COMMAND, [1])
                ser.write(message)
                time.sleep(0.5)
                ser.reset_input_buffer()
            
            if test['enable_gyro']:
                if verbose:
                    print("Enabling gyroscope...")
                message = create_message(ENABLE_IMU_GYRO_COMMAND, [1])
                ser.write(message)
                time.sleep(0.5)
                ser.reset_input_buffer()
            
            # Enable USB logging
            if verbose:
                print("Enabling IMU USB logging...")
            message = create_message(SET_IMU_USB_LOG_COMMAND, [1])
            ser.write(message)
            time.sleep(0.2)
            ser.reset_input_buffer()
            
            # Collect data
            if verbose:
                print(f"Collecting data for {test['duration']} seconds...")
            
            import csv as csv_module
            with open(csv_file, 'w', newline='') as csvfile:
                writer = csv_module.writer(csvfile)
                
                # Write header
                writer.writerow([
                    'timestamp_ms',
                    'accel_x', 'accel_y', 'accel_z',
                    'gyro_x', 'gyro_y', 'gyro_z'
                ])
                
                sample_count = 0
                start_time = time.time()
                
                try:
                    while True:
                        # Check duration limit
                        if (time.time() - start_time) >= test['duration']:
                            break
                        
                        # Read response
                        try:
                            command, data_bytes = read_response(ser, timeout=0.5, verbose=verbose)
                        except (serial.SerialException, OSError) as e:
                            if verbose:
                                print(f"Serial port error during read: {e}")
                            break
                        
                        if command == GET_IMU_DATA_COMMAND:
                            if data_bytes and len(data_bytes) >= 16:
                                # Parse IMU data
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
                                csvfile.flush()
                                
                                sample_count += 1
                
                except KeyboardInterrupt:
                    if verbose:
                        print("\nStopping data collection...")
            
            # Disable USB logging
            message = create_message(SET_IMU_USB_LOG_COMMAND, [0])
            ser.write(message)
            time.sleep(0.2)
            
            # Disable sensors
            if test['enable_accel']:
                message = create_message(ENABLE_IMU_ACCEL_COMMAND, [0])
                ser.write(message)
                time.sleep(0.2)
            
            if test['enable_gyro']:
                message = create_message(ENABLE_IMU_GYRO_COMMAND, [0])
                ser.write(message)
                time.sleep(0.2)
            
            if csv_file.exists() and sample_count > 0:
                return csv_file, sample_count
            else:
                return None, 0
                
    except serial.SerialException as e:
        print(f"Serial port error: {e}")
        return None, 0
    except Exception as e:
        print(f"Error during test: {e}")
        if verbose:
            import traceback
            traceback.print_exc()
        return None, 0

def plot_csv(csv_file, output_png, verbose=False):
    """Generate plot from CSV file"""
    cmd = [
        sys.executable,
        str(PLOT_SCRIPT),
        str(csv_file),
        '-s', str(output_png)
    ]
    
    success = run_command(cmd, verbose=verbose)
    return success

def main():
    parser = argparse.ArgumentParser(
        description='Run IMU configuration tests with settings from CSV and generate plots',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument('-c', '--config', type=str, default='tests/imu.csv',
                       help='Path to CSV config file (default: tests/imu.csv)')
    parser.add_argument('-p', '--port', type=str, default=None,
                       help='Override serial port for all tests')
    parser.add_argument('-o', '--output', type=str, default=None,
                       help='Output directory for data files (default: tests/imu)')
    parser.add_argument('-v', '--verbose', action='store_true',
                       help='Show detailed output')
    parser.add_argument('--no-plot', action='store_true',
                       help='Skip plot generation')
    
    args = parser.parse_args()
    
    # Resolve config file path
    config_file = Path(args.config)
    if not config_file.is_absolute():
        config_file = SCRIPT_DIR.parent / config_file
    
    # Resolve output directory path
    if args.output:
        output_dir = Path(args.output)
        if not output_dir.is_absolute():
            output_dir = SCRIPT_DIR.parent / output_dir
    else:
        output_dir = SCRIPT_DIR.parent / 'tests' / 'imu'
    
    # Create output directory
    output_dir.mkdir(parents=True, exist_ok=True)
    
    # Read test configurations
    print("Reading test configuration...")
    tests = read_test_config(config_file)
    
    if not tests:
        print("No valid tests found in configuration file.")
        sys.exit(1)
    
    print(f"Found {len(tests)} test(s) to run")
    print()
    
    # Run tests
    total_tests = len(tests)
    results = []
    
    for test_num, test in enumerate(tests, 1):
        print("=" * 70)
        print(f"Test {test_num}/{total_tests}")
        print("=" * 70)
        print(f"Accel: pwr={test['accel_pwr_mode']}, odr=0x{test['accel_odr']:X}, fs={test['accel_fs']}, lpf={test['accel_lpf']}, enabled={test['enable_accel']}")
        print(f"Gyro:  pwr={test['gyro_pwr_mode']}, odr=0x{test['gyro_odr']:X}, fs={test['gyro_fs']}, lpf={test['gyro_lpf']}, enabled={test['enable_gyro']}")
        print(f"Duration: {test['duration']}s")
        print(f"Port: {args.port or test['port']}")
        print(f"Output: {output_dir}")
        print()
        
        # Run test
        print(f"Running IMU test...")
        csv_file, sample_count = run_imu_test(test, port_override=args.port, 
                                              output_dir=output_dir, verbose=args.verbose)
        
        if csv_file and csv_file.exists() and sample_count > 0:
            print(f"✓ Test completed: {csv_file} ({sample_count} samples)")
            results.append({
                'test': test,
                'csv_file': csv_file,
                'sample_count': sample_count
            })
            
            # Generate plot - save in same directory as CSV file
            if not args.no_plot:
                plot_name = csv_file.stem + '.png'
                plot_path = csv_file.parent / plot_name
                
                print(f"Generating plot: {plot_path}")
                if plot_csv(csv_file, plot_path, verbose=args.verbose):
                    print(f"✓ Plot saved: {plot_path}")
                else:
                    print(f"✗ Failed to generate plot")
        else:
            print(f"✗ Test failed or no data generated")
        
        print()
    
    # Summary
    print("=" * 70)
    print("Test Summary")
    print("=" * 70)
    print(f"Total tests: {total_tests}")
    print(f"Successful: {len(results)}")
    print(f"Failed: {total_tests - len(results)}")
    print(f"Results saved in: {output_dir}")
    print("=" * 70)

if __name__ == "__main__":
    main()

