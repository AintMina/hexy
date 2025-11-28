#!/usr/bin/env python3
"""
Generic Command Sender Script
Sends any command with optional data to the servo2350 board via USB CDC ACM

Usage:
    python send_command.py <command> [data...]
    
    command: Command name or number (e.g., LEGS_ADC, SET_MODE, 29, etc.)
    data:    Optional data bytes (can be decimal, hex 0xNN, or binary 0bNNNN)
    
Examples:
    # Enable ADC thread (LEGS_ADC with data[0]=1)
    python send_command.py LEGS_ADC 1
    
    # Disable ADC thread (LEGS_ADC with data[0]=0)
    python send_command.py LEGS_ADC 0
    
    # Set mode to IDLE (SET_MODE with data[0]=1)
    python send_command.py SET_MODE 1
    
    # Set ADC interval to 50ms (SET_ADC_INTERVAL with 4-byte uint32_t)
    python send_command.py SET_ADC_INTERVAL 50
    
    # Set ADC average count to 10 (SET_ADC_AVERAGE_COUNT with data[0]=10)
    python send_command.py SET_ADC_AVERAGE_COUNT 10
    
    # Toggle LED0 (LEDS with bitmask 0x01)
    python send_command.py LEDS 0x01
    
    # Send command by number
    python send_command.py 29 1  # SET_MODE with mode=1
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
COMMANDS = _constants['commands']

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

def parse_data_value(value_str):
    """Parse a data value from string (supports decimal, hex 0xNN, binary 0bNNNN, or float)"""
    value_str = value_str.strip()
    
    # Try float first
    try:
        return float(value_str)
    except ValueError:
        pass
    
    # Then try integer formats
    if value_str.startswith('0x') or value_str.startswith('0X'):
        return int(value_str, 16)
    elif value_str.startswith('0b') or value_str.startswith('0B'):
        return int(value_str, 2)
    else:
        return int(value_str)

def parse_command(command_str):
    """
    Parse command name or number
    
    Returns:
        int: Command number
    """
    # Try to find by name first
    if command_str.upper() in COMMANDS:
        return COMMANDS[command_str.upper()]
    
    # Try to parse as number
    try:
        if command_str.startswith('0x') or command_str.startswith('0X'):
            return int(command_str, 16)
        else:
            return int(command_str)
    except ValueError:
        raise ValueError(f"Unknown command: {command_str}")

def create_command_message(command, data_list):
    """Create a command message, supporting both bytes and floats"""
    # Convert data to bytes
    data_bytes = []
    for value in data_list:
        if isinstance(value, float):
            # Pack as little-endian float (4 bytes)
            data_bytes.extend(struct.pack('<f', value))
        else:
            # Pack as byte
            if value < 0 or value > 255:
                raise ValueError(f"Data value out of range (0-255): {value}")
            data_bytes.append(value & 0xFF)
    
    length = len(data_bytes)
    
    # Convert data to bytes
    data_bytes = []
    for value in data_list:
        if value < 0 or value > 255:
            raise ValueError(f"Data value out of range (0-255): {value}")
        data_bytes.append(value & 0xFF)
    
    # Calculate CRC
    crc = calculate_crc(PREFIX, length, ID, command, data_bytes)
    
    # Build message: prefix + length + id + command + data + crc
    message_format = 'B B B B'
    message_values = [PREFIX, length, ID, command]
    
    # Add data bytes
    for byte in data_bytes:
        message_format += ' B'
        message_values.append(byte)
    
    # Add CRC
    message_format += ' B'
    message_values.append(crc)
    
    message = struct.pack(message_format, *message_values)
    return message

def main():
    parser = argparse.ArgumentParser(
        description='Send a command with optional data to servo2350 board',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument('command', type=str, help='Command name or number')
    parser.add_argument('data', nargs='*', type=str, default=[], 
                       help='Data bytes (decimal, hex 0xNN, or binary 0bNNNN)')
    parser.add_argument('-p', '--port', type=str, default='/dev/ttyACM0', 
                       help='Serial port path (default: /dev/ttyACM0)')
    parser.add_argument('-v', '--verbose', action='store_true',
                       help='Show detailed message information')
    
    args = parser.parse_args()
    
    # Parse command
    try:
        command_num = parse_command(args.command)
    except ValueError as e:
        print(f"Error: {e}")
        print("\nAvailable commands:")
        for name, num in sorted(COMMANDS.items(), key=lambda x: x[1]):
            print(f"  {name}: {num}")
        sys.exit(1)
    
    # Parse data
    data_list = []
    for data_str in args.data:
        try:
            value = parse_data_value(data_str)
            data_list.append(value)
        except ValueError as e:
            print(f"Error parsing data '{data_str}': {e}")
            sys.exit(1)
    
    # Create message
    try:
        message = create_command_message(command_num, data_list)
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
                print(f"\nCommand: {args.command} ({command_num})")
                print(f"Data: {data_list} ({len(data_list)} bytes)")
                print(f"Message: {' '.join(f'{b:02X}' for b in message)}")
                print()
            
            # Send message
            ser.write(message)
            
            if args.verbose:
                # Verify message structure
                unpacked = struct.unpack('B' * len(message), message)
                print(f"Message breakdown:")
                print(f"  Prefix:  0x{unpacked[0]:02X}")
                print(f"  Length:  {unpacked[1]}")
                print(f"  ID:      0x{unpacked[2]:02X}")
                print(f"  Command: 0x{unpacked[3]:02X} ({unpacked[3]})")
                
                if len(data_list) > 0:
                    print(f"  Data:    {' '.join(f'0x{b:02X}' for b in unpacked[4:4+len(data_list)])}")
                
                print(f"  CRC:     0x{unpacked[-1]:02X}")
                
                # Verify CRC
                data_bytes = list(unpacked[4:4+len(data_list)])
                calculated_crc = calculate_crc(unpacked[0], unpacked[1], unpacked[2], 
                                              unpacked[3], data_bytes)
                if calculated_crc == unpacked[-1]:
                    print(f"  CRC: Valid ✓")
                else:
                    print(f"  CRC: Invalid! (calculated: 0x{calculated_crc:02X}, "
                          f"received: 0x{unpacked[-1]:02X})")
                
                print(f"\nCommand sent successfully!")
            else:
                # Simple output
                command_name = args.command.upper()
                if command_name in COMMANDS:
                    print(f"Sent {command_name} command")
                else:
                    print(f"Sent command {command_num}")
                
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

