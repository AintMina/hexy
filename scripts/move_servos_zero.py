#!/usr/bin/env python3
"""
Move All Servos to Zero Degrees (Radians)
Sends a JOINTS command to set all 18 servos to 0 radians (center position)

Usage:
    python move_servos_zero.py [options]
    
Options:
    -p, --port PORT        Serial port path (default: /dev/ttyACM0)
    -v, --verbose          Show detailed message information
"""

import serial
import struct
import sys
import argparse
from parse_header import get_message_constants

# Get constants from header file
_constants = get_message_constants()
PREFIX = _constants['PREFIX']
ID = _constants['ID']
JOINTS_COMMAND = _constants['commands']['JOINTS']

NUM_SERVO_CHANNELS = 18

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

def main():
    parser = argparse.ArgumentParser(
        description='Move all servos to 0 radians (center position)',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument('-p', '--port', type=str, default='/dev/ttyACM0', 
                       help='Serial port path (default: /dev/ttyACM0)')
    parser.add_argument('-v', '--verbose', action='store_true',
                       help='Show detailed message information')
    
    args = parser.parse_args()
    
    # Create array of 18 zeros (0 radians for all servos)
    angles = [0.0] * NUM_SERVO_CHANNELS
    
    # Create message
    try:
        message = create_joints_message(angles)
    except ValueError as e:
        print(f"Error: {e}")
        sys.exit(1)
    
    # Configure serial port
    serial_port = args.port
    baud_rate = 115200
    timeout = 1
    
    try:
        with serial.Serial(serial_port, baud_rate, timeout=timeout) as ser:
            if args.verbose:
                print(f"Connected to {serial_port}")
                print(f"\nCommand: JOINTS ({JOINTS_COMMAND})")
                print(f"Angles: {angles}")
                print(f"Message length: {len(message)} bytes")
                print(f"Message: {' '.join(f'{b:02X}' for b in message[:20])}...")
                print()
            
            # Send message
            ser.write(message)
            ser.flush()
            
            if args.verbose:
                # Verify message structure
                unpacked = struct.unpack('B' * len(message), message)
                print(f"Message breakdown:")
                print(f"  Prefix:  0x{unpacked[0]:02X}")
                print(f"  Length:  {unpacked[1]}")
                print(f"  ID:      0x{unpacked[2]:02X}")
                print(f"  Command: 0x{unpacked[3]:02X} ({unpacked[3]})")
                print(f"  Data:    18 floats (72 bytes)")
                print(f"  CRC:     0x{unpacked[-1]:02X}")
                
                # Verify CRC
                data_bytes = list(unpacked[4:4+72])  # 72 bytes of data
                calculated_crc = calculate_crc(unpacked[0], unpacked[1], unpacked[2], 
                                              unpacked[3], data_bytes)
                if calculated_crc == unpacked[-1]:
                    print(f"  CRC: Valid ✓")
                else:
                    print(f"  CRC: Invalid! (calculated: 0x{calculated_crc:02X}, "
                          f"received: 0x{unpacked[-1]:02X})")
                
                print(f"\nCommand sent successfully!")
                print(f"All {NUM_SERVO_CHANNELS} servos set to 0.0 radians")
            else:
                print(f"✓ Moved all {NUM_SERVO_CHANNELS} servos to 0 radians")
                
    except serial.SerialException as e:
        print(f"Serial port error: {e}")
        print(f"Make sure {serial_port} exists and is not in use by another program")
        sys.exit(1)
    except FileNotFoundError:
        print(f"Serial port {serial_port} not found")
        sys.exit(1)
    except KeyboardInterrupt:
        print("\nInterrupted")
        sys.exit(1)

if __name__ == "__main__":
    main()

