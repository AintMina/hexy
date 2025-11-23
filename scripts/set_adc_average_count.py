#!/usr/bin/env python3
"""
ADC Average Count Configuration Script
Sends SET_ADC_AVERAGE_COUNT command to configure ADC averaging via USB CDC ACM

Usage:
    python set_adc_average_count.py <count>
    
    count: Number of samples to average (1-255, default: 1 = no averaging)
"""

import serial
import struct
import sys
from parse_header import get_message_constants

# Get constants from header file
_constants = get_message_constants()
PREFIX = _constants['PREFIX']
ID = _constants['ID']
SET_ADC_AVERAGE_COUNT_COMMAND = _constants['commands'].get('SET_ADC_AVERAGE_COUNT', 31)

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

def create_set_adc_average_count_message(count):
    """
    Create a SET_ADC_AVERAGE_COUNT command message
    
    Args:
        count: uint8_t number of samples to average (1-255)
    
    Returns:
        bytes: Packed message ready to send
    """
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

def main():
    # Check command line arguments
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(1)
    
    try:
        count = int(sys.argv[1])
    except ValueError:
        print(f"Error: '{sys.argv[1]}' is not a valid number")
        print(__doc__)
        sys.exit(1)
    
    # Validate count range
    if count < 1 or count > 255:
        print(f"Error: Count must be between 1 and 255 (got {count})")
        print(__doc__)
        sys.exit(1)
    
    # Configure serial port
    serial_port = '/dev/ttyACM0'  # Change to your actual serial port
    baud_rate = 115200
    timeout = 1
    
    try:
        with serial.Serial(serial_port, baud_rate, timeout=timeout) as ser:
            print(f"Connected to {serial_port}")
            print(f"Sending SET_ADC_AVERAGE_COUNT command: {count} samples\n")
            
            # Create and send SET_ADC_AVERAGE_COUNT command
            message = create_set_adc_average_count_message(count)
            ser.write(message)
            
            print(f"Sent: SET_ADC_AVERAGE_COUNT count={count}")
            print(f"  Message: {' '.join(f'{b:02X}' for b in message)}")
            
            # Verify message structure
            unpacked = struct.unpack('B B B B B B', message)
            print(f"  Prefix: 0x{unpacked[0]:02X}, Length: {unpacked[1]}, "
                  f"ID: 0x{unpacked[2]:02X}, Command: 0x{unpacked[3]:02X}, "
                  f"Count: {unpacked[4]}, CRC: 0x{unpacked[5]:02X}")
            
            # Verify CRC - match C implementation
            calculated_crc = calculate_crc(unpacked[0], unpacked[1], unpacked[2], 
                                          unpacked[3], [unpacked[4]])
            if calculated_crc == unpacked[5]:
                print("  CRC: Valid ✓")
            else:
                print(f"  CRC: Invalid! (calculated: 0x{calculated_crc:02X}, "
                      f"received: 0x{unpacked[5]:02X})")
            
            print(f"\nADC average count configuration sent successfully!")
            if count == 1:
                print(f"ADC averaging is disabled (1 sample per reading)")
            else:
                print(f"ADC will now average {count} samples per reading")
                
    except serial.SerialException as e:
        print(f"Serial port error: {e}")
        print(f"Make sure {serial_port} exists and is not in use by another program")
        sys.exit(1)
    except FileNotFoundError:
        print(f"Serial port {serial_port} not found")
        sys.exit(1)

if __name__ == "__main__":
    main()

