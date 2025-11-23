#!/usr/bin/env python3
"""
ADC Interval Configuration Script
Sends SET_ADC_INTERVAL command to configure ADC reading interval via USB CDC ACM

Usage:
    python set_adc_interval.py <interval_ms>
    
    interval_ms: ADC reading interval in milliseconds (minimum 1ms)
"""

import serial
import struct
import sys
from parse_header import get_message_constants

# Get constants from header file
_constants = get_message_constants()
PREFIX = _constants['PREFIX']
ID = _constants['ID']
SET_ADC_INTERVAL_COMMAND = _constants['commands'].get('SET_ADC_INTERVAL', 30)

def calculate_crc(prefix, length, id_val, command, data_bytes):
    """
    Calculate CRC for command message - matches C implementation exactly
    CRC is calculated over: prefix + length + id + command + data[0..length-1]
    """
    # Sum: prefix + length + id + command + data[0..length-1]
    sum_bytes = prefix + length + id_val + command
    for byte in data_bytes[:length]:
        sum_bytes += byte
    
    # CRC = 0x100 - (sum & 0xff) - matches C code exactly
    crc = (0x100 - (sum_bytes & 0xFF)) & 0xFF
    return crc

def create_set_adc_interval_message(interval_ms):
    """
    Create a SET_ADC_INTERVAL command message
    
    Args:
        interval_ms: uint32_t interval in milliseconds
    
    Returns:
        bytes: Packed message ready to send
    """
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

def main():
    # Check command line arguments
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(1)
    
    try:
        interval_ms = int(sys.argv[1])
    except ValueError:
        print(f"Error: '{sys.argv[1]}' is not a valid number")
        print(__doc__)
        sys.exit(1)
    
    # Validate interval range
    if interval_ms < 1:
        print(f"Error: Interval must be at least 1ms (got {interval_ms}ms)")
        print(__doc__)
        sys.exit(1)
    
    # Configure serial port
    serial_port = '/dev/ttyACM0'  # Change to your actual serial port
    baud_rate = 115200
    timeout = 1
    
    try:
        with serial.Serial(serial_port, baud_rate, timeout=timeout) as ser:
            print(f"Connected to {serial_port}")
            print(f"Sending SET_ADC_INTERVAL command: {interval_ms}ms\n")
            
            # Create and send SET_ADC_INTERVAL command
            message = create_set_adc_interval_message(interval_ms)
            ser.write(message)
            
            print(f"Sent: SET_ADC_INTERVAL interval={interval_ms}ms")
            print(f"  Message: {' '.join(f'{b:02X}' for b in message)}")
            
            # Verify message structure
            unpacked = struct.unpack('B B B B I B', message)
            print(f"  Prefix: 0x{unpacked[0]:02X}, Length: {unpacked[1]}, "
                  f"ID: 0x{unpacked[2]:02X}, Command: 0x{unpacked[3]:02X}, "
                  f"Interval: {unpacked[4]}ms, CRC: 0x{unpacked[5]:02X}")
            
            # Verify CRC
            data_bytes = list(struct.pack('<I', interval_ms))
            calculated_crc = calculate_crc(unpacked[0], unpacked[1], unpacked[2], 
                                          unpacked[3], data_bytes)
            if calculated_crc == unpacked[5]:
                print("  CRC: Valid ✓")
            else:
                print(f"  CRC: Invalid! (calculated: 0x{calculated_crc:02X}, "
                      f"received: 0x{unpacked[5]:02X})")
            
            print(f"\nADC interval configuration sent successfully!")
            print(f"ADC reading interval is now {interval_ms}ms")
                
    except serial.SerialException as e:
        print(f"Serial port error: {e}")
        print(f"Make sure {serial_port} exists and is not in use by another program")
        sys.exit(1)
    except FileNotFoundError:
        print(f"Serial port {serial_port} not found")
        sys.exit(1)

if __name__ == "__main__":
    main()

