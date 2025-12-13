#!/usr/bin/env python3
"""
ADC Channel Logger
Receives ADC readings from the servo2350 board and logs a single channel to CSV file

The ADC thread automatically sends LEGS_ADC messages when enabled and USB logging is enabled.
This script automatically enables ADC USB logging at the start.
Make sure the robot is in an active mode (not SLEEP or IDLE) for ADC to work.

Usage:
    python log_adc.py <channel> <prefix> [options]
    
    channel: ADC channel number (0-17)
    prefix:  Output file prefix (filename will be <prefix>_<interval>_<avg>.csv)
    
    Options:
        -o, --output FILE      Output CSV file (overrides default naming)
        -p, --port PORT        Serial port path (default: /dev/ttyACM0)
        -m, --mode MODE        Set mode before logging (default: 1 = MODE_IDLE)
        -i, --interval MS       ADC reading interval in milliseconds (default: 10)
        -a, --average COUNT    ADC averaging count (default: 1)
        --no-header            Don't set mode automatically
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
LEGS_ADC_COMMAND = _constants['commands'].get('LEGS_ADC', 19)
SET_MODE_COMMAND = _constants['commands'].get('SET_MODE', 29)
SET_ADC_INTERVAL_COMMAND = _constants['commands'].get('SET_ADC_INTERVAL', 30)
SET_ADC_AVERAGE_COUNT_COMMAND = _constants['commands'].get('SET_ADC_AVERAGE_COUNT', 31)
SET_ADC_USB_LOG_COMMAND = _constants['commands'].get('SET_ADC_USB_LOG', 32)
MODE_IDLE = _constants['modes'].get('MODE_IDLE', 1)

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

def create_set_mode_message(mode):
    """Create a SET_MODE command message"""
    length = 1
    data = [mode]
    crc = calculate_crc(PREFIX, length, ID, SET_MODE_COMMAND, data)
    
    message = struct.pack('B B B B B B',
                          PREFIX,
                          length,
                          ID,
                          SET_MODE_COMMAND,
                          data[0],
                          crc)
    return message

def create_set_adc_interval_message(interval_ms):
    """Create a SET_ADC_INTERVAL command message"""
    length = 4  # Four bytes of data (uint32_t)
    # Pack as little-endian uint32_t
    data = list(struct.pack('<I', interval_ms))
    
    # Calculate CRC exactly like C code: prefix + length + id + command + data[0..3]
    crc = calculate_crc(PREFIX, length, ID, SET_ADC_INTERVAL_COMMAND, data)
    
    # Build final message: prefix + length + id + command + data[0..3] + crc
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
    length = 1  # One byte of data (count value)
    data = [count]
    
    # Calculate CRC exactly like C code: prefix + length + id + command + data[0]
    crc = calculate_crc(PREFIX, length, ID, SET_ADC_AVERAGE_COUNT_COMMAND, data)
    
    # Build final message: prefix + length + id + command + data + crc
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
    length = 1  # One byte of data (enable flag: 0 = disable, non-zero = enable)
    data = [1 if enable else 0]
    
    # Calculate CRC exactly like C code: prefix + length + id + command + data[0]
    crc = calculate_crc(PREFIX, length, ID, SET_ADC_USB_LOG_COMMAND, data)
    
    # Build final message: prefix + length + id + command + data + crc
    message = struct.pack('B B B B B B',
                          PREFIX,
                          length,
                          ID,
                          SET_ADC_USB_LOG_COMMAND,
                          data[0],
                          crc)
    
    return message

def create_legs_adc_message(enable):
    """Create a LEGS_ADC command message to enable/disable ADC thread"""
    length = 1  # One byte of data (enable flag: 0 = disable, non-zero = enable)
    data = [1 if enable else 0]
    
    # Calculate CRC exactly like C code: prefix + length + id + command + data[0]
    crc = calculate_crc(PREFIX, length, ID, LEGS_ADC_COMMAND, data)
    
    # Build final message: prefix + length + id + command + data + crc
    message = struct.pack('B B B B B B',
                          PREFIX,
                          length,
                          ID,
                          LEGS_ADC_COMMAND,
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
    
    # Total message size = prefix(1) + length(1) + id(1) + command(1) + data(length) + crc(1)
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
    Format: timestamp (4 bytes uint32_t) + angle0 (4 bytes float) + angle1 (4 bytes float) + ... (18 values)
    
    Returns:
        tuple: (timestamp_ms, values_list) where values_list contains float values (angles or raw ADC)
    """
    # Minimum size: timestamp (4) + at least one float (4) = 8 bytes
    if len(data_bytes) < 8:
        return None, []
    
    # Extract timestamp (4 bytes, little-endian uint32_t)
    timestamp_bytes = bytes(data_bytes[0:4])
    timestamp_ms = struct.unpack('<I', timestamp_bytes)[0]
    
    # Extract values (each 4 bytes, little-endian float) - 18 channels total
    values = []
    offset = 4
    num_channels = 18
    for i in range(num_channels):
        if offset + 4 <= len(data_bytes):
            value_bytes = bytes(data_bytes[offset:offset+4])
            value_float = struct.unpack('<f', value_bytes)[0]  # float (32-bit)
            values.append(value_float)
            offset += 4
        else:
            break
    
    return timestamp_ms, values

def main():
    parser = argparse.ArgumentParser(
        description='Log ADC channel readings to CSV file',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument('channel', type=int, help='ADC channel number (0-17)')
    parser.add_argument('prefix', type=str, help='Output file prefix')
    parser.add_argument('-o', '--output', type=str, help='Output CSV file path (overrides default naming)')
    parser.add_argument('-p', '--port', type=str, default='/dev/ttyACM0', help='Serial port path')
    parser.add_argument('-m', '--mode', type=int, default=MODE_IDLE, help='Mode to set before logging')
    parser.add_argument('-i', '--interval', type=int, default=10, help='ADC reading interval in milliseconds')
    parser.add_argument('-a', '--average', type=int, default=1, help='ADC averaging count (1-255)')
    parser.add_argument('--no-header', action='store_true', help="Don't set mode automatically")
    
    args = parser.parse_args()
    
    # Validate channel
    if args.channel < 0 or args.channel >= 18:
        print(f"Error: Channel must be between 0 and 17 (got {args.channel})")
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
        # Format: <prefix>_<interval>_<avg>.csv
        output_path = Path(f'{args.prefix}_{args.interval}_{args.average}.csv')
    
    # Configure serial port
    serial_port = args.port
    baud_rate = 115200
    timeout = 0.1
    
    print("ADC Channel Logger")
    print("=" * 60)
    print(f"Channel: {args.channel}")
    print(f"Serial port: {serial_port}")
    print(f"Output file: {output_path}")
    print(f"ADC interval: {args.interval}ms")
    print(f"ADC averaging: {args.average} samples")
    print()
    
    try:
        with serial.Serial(serial_port, baud_rate, timeout=timeout) as ser:
            print(f"Connected to {serial_port}")
            
            # Flush any old data from the serial buffer
            ser.reset_input_buffer()
            time.sleep(0.1)  # Brief pause after flushing
            
            # Set mode if requested
            if not args.no_header:
                print(f"Setting mode to {args.mode} to activate ADC thread...")
                message = create_set_mode_message(args.mode)
                ser.write(message)
                time.sleep(0.5)  # Wait for mode change
                ser.reset_input_buffer()  # Flush any responses or old data
                print("Mode set")
            
            # Configure ADC interval
            print(f"Setting ADC interval to {args.interval}ms...")
            message = create_set_adc_interval_message(args.interval)
            ser.write(message)
            time.sleep(0.2)  # Wait for command to be processed
            ser.reset_input_buffer()  # Flush any responses or old data
            print("ADC interval configured")
            
            # Configure ADC averaging
            print(f"Setting ADC averaging to {args.average} samples...")
            message = create_set_adc_average_count_message(args.average)
            ser.write(message)
            time.sleep(0.2)  # Wait for command to be processed
            ser.reset_input_buffer()  # Flush any responses or old data
            print("ADC averaging configured")
            
            # Enable ADC USB logging
            print("Enabling ADC USB logging...")
            message = create_set_adc_usb_log_message(True)
            ser.write(message)
            time.sleep(0.2)  # Wait for command to be processed
            ser.reset_input_buffer()  # Flush any responses or old data
            print("ADC USB logging enabled")
            
            # Final flush and delay to ensure all settings are applied and old data is cleared
            print("Flushing serial buffer and waiting for settings to take effect...")
            time.sleep(0.5)  # Give device time to apply all settings
            ser.reset_input_buffer()  # Final flush before starting to read
            time.sleep(0.2)  # Brief pause after final flush
            
            print()
            print("Starting ADC logging...")
            print("Press Ctrl+C to stop")
            print()
            
            # Open CSV file for writing
            csv_file = open(output_path, 'w', newline='')
            csv_writer = csv.writer(csv_file)
            
            # Write CSV header
            csv_writer.writerow(['timestamp_ms', 'channel', 'value'])
            
            # Message parsing state
            rx_buffer = bytearray()
            message_count = 0
            sample_count = 0
            
            try:
                while True:
                    # Read available data
                    if ser.in_waiting > 0:
                        new_data = ser.read(ser.in_waiting)
                        rx_buffer.extend(new_data)
                    
                    # Try to parse messages from buffer
                    while len(rx_buffer) >= 4:
                        # Look for PREFIX
                        if rx_buffer[0] != PREFIX:
                            # Skip until we find PREFIX
                            try:
                                prefix_idx = rx_buffer.index(PREFIX, 1)
                                rx_buffer = rx_buffer[prefix_idx:]
                            except ValueError:
                                # No PREFIX found, clear buffer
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
                            timestamp_ms, values = parse_adc_data(data_bytes)
                            
                            if timestamp_ms is not None and len(values) > args.channel:
                                message_count += 1
                                channel_value = values[args.channel]
                                
                                # Write to CSV
                                csv_writer.writerow([timestamp_ms, args.channel, channel_value])
                                sample_count += 1
                                
                                # Print status every 100 samples
                                if sample_count % 100 == 0:
                                    print(f"Logged {sample_count} samples (received {message_count} ADC messages)")
                    
                    # Small sleep to avoid busy waiting
                    time.sleep(0.01)
                    
            except KeyboardInterrupt:
                print()
                print(f"\nStopped logging.")
                print(f"Total samples logged: {sample_count}")
                print(f"Total ADC messages received: {message_count}")
                print(f"Data saved to: {output_path}")
            
            finally:
                csv_file.close()
                
                # Cleanup: Disable ADC thread and USB logging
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
                    
                    print("Cleanup complete")
                except Exception as e:
                    print(f"Warning: Error during cleanup: {e}")
                
    except serial.SerialException as e:
        print(f"Serial port error: {e}")
        print(f"Make sure {serial_port} exists and is not in use by another program")
        sys.exit(1)
    except FileNotFoundError:
        print(f"Serial port {serial_port} not found")
        sys.exit(1)
    except Exception as e:
        print(f"Error: {e}")
        sys.exit(1)

if __name__ == "__main__":
    main()

