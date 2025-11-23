#!/usr/bin/env python3
"""
Mode Change Test Script
Sends SET_MODE command to change robot operating mode via USB CDC ACM

Usage:
    python change_mode.py <mode>
    
    Modes (from command_message.h):
        Use numeric values corresponding to mode_e enum
"""

import serial
import struct
import sys
from parse_header import get_message_constants

# Get constants from header file
_constants = get_message_constants()
PREFIX = _constants['PREFIX']
ID = _constants['ID']
SET_MODE_COMMAND = _constants['commands'].get('SET_MODE', 29)

# Build mode names from header file enum
MODE_NAMES = {}
for name, value in _constants['modes'].items():
    if name != 'MODE_NR_MODES':  # Skip the size enum
        MODE_NAMES[value] = name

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

def create_set_mode_message(mode):
    """
    Create a SET_MODE command message
    
    Args:
        mode: uint8_t mode value (0-5)
    
    Returns:
        bytes: Packed message ready to send
    """
    length = 1  # One byte of data (mode value)
    data = [mode]
    
    # Calculate CRC exactly like C code: prefix + length + id + command + data[0]
    crc = calculate_crc(PREFIX, length, ID, SET_MODE_COMMAND, data)
    
    # Build final message: prefix + length + id + command + data + crc
    message = struct.pack('B B B B B B',
                          PREFIX,
                          length,
                          ID,
                          SET_MODE_COMMAND,
                          data[0],
                          crc)
    
    return message

def main():
    # Check command line arguments
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(1)
    
    try:
        mode = int(sys.argv[1])
    except ValueError:
        print(f"Error: '{sys.argv[1]}' is not a valid mode number")
        print(__doc__)
        sys.exit(1)
    
    # Validate mode range
    max_mode = max(MODE_NAMES.keys()) if MODE_NAMES else 5
    if mode < 0 or mode > max_mode:
        print(f"Error: Mode must be between 0 and {max_mode} (got {mode})")
        print(__doc__)
        sys.exit(1)
    
    # Get mode name
    mode_name = MODE_NAMES.get(mode, f"UNKNOWN({mode})")
    
    # Configure serial port
    serial_port = '/dev/ttyACM0'  # Change to your actual serial port
    baud_rate = 115200
    timeout = 1
    
    try:
        with serial.Serial(serial_port, baud_rate, timeout=timeout) as ser:
            print(f"Connected to {serial_port}")
            print(f"Sending SET_MODE command: {mode} ({mode_name})\n")
            
            # Create and send SET_MODE command
            message = create_set_mode_message(mode)
            ser.write(message)
            
            print(f"Sent: SET_MODE mode={mode} ({mode_name})")
            print(f"  Message: {' '.join(f'{b:02X}' for b in message)}")
            
            # Verify message structure
            unpacked = struct.unpack('B B B B B B', message)
            print(f"  Prefix: 0x{unpacked[0]:02X}, Length: {unpacked[1]}, "
                  f"ID: 0x{unpacked[2]:02X}, Command: 0x{unpacked[3]:02X}, "
                  f"Data: 0x{unpacked[4]:02X}, CRC: 0x{unpacked[5]:02X}")
            
            # Verify CRC - match C implementation
            calculated_crc = calculate_crc(unpacked[0], unpacked[1], unpacked[2], 
                                          unpacked[3], [unpacked[4]])
            if calculated_crc == unpacked[5]:
                print("  CRC: Valid ✓")
            else:
                print(f"  CRC: Invalid! (calculated: 0x{calculated_crc:02X}, "
                      f"received: 0x{unpacked[5]:02X})")
            
            print(f"\nMode change command sent successfully!")
            print(f"Robot should now be in {mode_name} mode")
                
    except serial.SerialException as e:
        print(f"Serial port error: {e}")
        print(f"Make sure {serial_port} exists and is not in use by another program")
        sys.exit(1)
    except FileNotFoundError:
        print(f"Serial port {serial_port} not found")
        sys.exit(1)

if __name__ == "__main__":
    main()

