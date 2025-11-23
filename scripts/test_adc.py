#!/usr/bin/env python3
"""
ADC Test Script
Receives and displays ADC readings from the servo2350 board via USB CDC ACM

The ADC thread automatically sends LEGS_ADC messages when enabled.
Make sure the robot is in an active mode (not SLEEP or IDLE) for ADC to work.

Usage:
    python test_adc.py [serial_port]
    
    serial_port: Serial port path (default: /dev/ttyACM0)
"""

import serial
import struct
import sys
import time
from datetime import datetime
from parse_header import get_message_constants

# Get constants from header file
_constants = get_message_constants()
PREFIX = _constants['PREFIX']
ID = _constants['ID']
LEGS_ADC_COMMAND = _constants['commands'].get('LEGS_ADC', 19)
SET_MODE_COMMAND = _constants['commands'].get('SET_MODE', 29)

# Mode values from header file
MODE_IDLE = _constants['modes'].get('MODE_IDLE', 1)
MODE_DELTA_POSITION = _constants['modes'].get('MODE_DELTA_POSITION', 2)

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
    Format: timestamp (4 bytes uint32_t) + value0 (2 bytes int16_t) + value1 (2 bytes int16_t) + ... (18 values)
    
    Returns:
        tuple: (timestamp_ms, values_list) where values_list contains int16_t raw ADC values
    """
    if len(data_bytes) < 6:
        return None, []
    
    # Extract timestamp (4 bytes, little-endian uint32_t)
    timestamp_bytes = bytes(data_bytes[0:4])
    timestamp_ms = struct.unpack('<I', timestamp_bytes)[0]
    
    # Extract values (each 2 bytes, little-endian int16_t) - 18 channels total
    values = []
    offset = 4
    while offset + 2 <= len(data_bytes):
        value_bytes = bytes(data_bytes[offset:offset+2])
        value_raw = struct.unpack('<h', value_bytes)[0]  # int16_t (signed short)
        values.append(value_raw)
        offset += 2
    
    return timestamp_ms, values

def main():
    # Get serial port from command line or use default
    if len(sys.argv) > 1:
        serial_port = sys.argv[1]
    else:
        serial_port = '/dev/ttyACM0'
    
    baud_rate = 115200
    timeout = 0.1  # Short timeout for responsive reading
    
    print("ADC Test Script")
    print("=" * 60)
    print(f"Serial port: {serial_port}")
    print(f"Baud rate: {baud_rate}")
    print()
    
    try:
        with serial.Serial(serial_port, baud_rate, timeout=timeout) as ser:
            print(f"Connected to {serial_port}")
            
            # Flush any old data from the serial buffer
            ser.reset_input_buffer()
            time.sleep(0.1)  # Brief pause after flushing
            
            print()
            
            # Optionally set mode to IDLE to ensure ADC thread is active
            print("Setting mode to IDLE to activate ADC thread...")
            message = create_set_mode_message(MODE_IDLE)
            ser.write(message)
            time.sleep(0.5)  # Wait for mode change
            ser.reset_input_buffer()  # Flush any responses or old data
            print("Mode set to IDLE")
            
            # Final flush and delay to ensure settings are applied and old data is cleared
            print("Flushing serial buffer and waiting for settings to take effect...")
            time.sleep(0.5)  # Give device time to apply settings
            ser.reset_input_buffer()  # Final flush before starting to read
            time.sleep(0.2)  # Brief pause after final flush
            
            print()
            print("Listening for ADC messages (LEGS_ADC)...")
            print("Press Ctrl+C to stop")
            print()
            print(f"{'Timestamp (ms)':<15} ", end='')
            for i in range(18):
                print(f"Ch{i:<3}", end=' ')
            print()
            print("-" * 150)
            
            # Message parsing state
            rx_buffer = bytearray()
            message_count = 0
            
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
                            
                            if timestamp_ms is not None:
                                message_count += 1
                                # Format output - show all 18 channels
                                value_str = " ".join(f"{v:>5}" for v in values)
                                print(f"{timestamp_ms:<15} {value_str}")
                                
                                # Also print in a more readable format every 10 messages
                                if message_count % 10 == 0:
                                    print(f"  -> Received {message_count} ADC messages (18 channels each)")
                    
                    # Small sleep to avoid busy waiting
                    time.sleep(0.01)
                    
            except KeyboardInterrupt:
                print()
                print(f"\nStopped. Received {message_count} ADC messages total.")
                
    except serial.SerialException as e:
        print(f"Serial port error: {e}")
        print(f"Make sure {serial_port} exists and is not in use by another program")
        sys.exit(1)
    except FileNotFoundError:
        print(f"Serial port {serial_port} not found")
        sys.exit(1)

if __name__ == "__main__":
    main()

