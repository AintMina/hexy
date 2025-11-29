#!/usr/bin/env python3
"""
Servo Settings Management Script
Reads and writes servo angle offsets and configuration via USB CDC ACM

Usage:
    # Read all servo offsets
    python servo_settings.py read
    
    # Read single servo offset
    python servo_settings.py read --servo 5
    
    # Read leg offsets (3 servos)
    python servo_settings.py read --leg 0
    
    # Set single servo offset
    python servo_settings.py write --servo 5 --offset 0.1
    
    # Set leg offsets (3 servos)
    python servo_settings.py write --leg 0 --offsets 0.05 -0.02 0.1
    
    # Set all 18 servo offsets
    python servo_settings.py write --all 0.1 0.05 -0.02 0.0 0.1 0.05 -0.02 0.0 0.1 0.05 -0.02 0.0 0.1 0.05 -0.02 0.0 0.1 0.05 -0.02 0.0
    
    # Save offsets to flash
    python servo_settings.py save
    
    # Read servo configuration (range and pulses)
    python servo_settings.py read-config
    
    # Set servo configuration
    python servo_settings.py set-config --center 1500 --range 270
"""

import serial
import struct
import sys
import time
import argparse
from parse_header import get_message_constants

# Get constants from header file
_constants = get_message_constants()
PREFIX = _constants['PREFIX']
ID = _constants['ID']
COMMANDS = _constants['commands']

SET_SERVO_OFFSETS = COMMANDS.get('SET_SERVO_OFFSETS', 64)
GET_SERVO_OFFSETS = COMMANDS.get('GET_SERVO_OFFSETS', 65)
SAVE_SERVO_SETTINGS = COMMANDS.get('SAVE_SERVO_SETTINGS', 66)
GET_SERVO_CONFIG = COMMANDS.get('GET_SERVO_CONFIG', 71)
SET_SERVO_CONFIG = COMMANDS.get('SET_SERVO_CONFIG', 72)

NUM_SERVO_CHANNELS = 18
NUM_LEGS = 6

def calculate_crc(prefix, length, id_val, command, data_bytes):
    """Calculate CRC for command message - matches C implementation exactly"""
    sum_bytes = prefix + length + id_val + command
    for byte in data_bytes[:length]:
        sum_bytes += byte
    crc = (0x100 - (sum_bytes & 0xFF)) & 0xFF
    return crc

def create_set_offsets_message(servo_channel, count, offsets):
    """
    Create a SET_SERVO_OFFSETS command message
    
    Args:
        servo_channel: Servo channel (0-17, or 0xFF for all)
        count: Number of offsets (1, 3, or 18)
        offsets: List of float offset values
    
    Returns:
        bytes: Packed message ready to send
    """
    if len(offsets) != count:
        raise ValueError(f"Expected {count} offsets, got {len(offsets)}")
    
    length = 2 + count * 4  # servo_channel (1) + count (1) + offsets (count * 4)
    
    # Pack data: servo_channel + count + offsets as floats
    data_bytes = []
    data_bytes.append(servo_channel & 0xFF)
    data_bytes.append(count & 0xFF)
    for offset in offsets:
        data_bytes.extend(struct.pack('<f', float(offset)))
    
    # Calculate CRC
    crc = calculate_crc(PREFIX, length, ID, SET_SERVO_OFFSETS, data_bytes)
    
    # Build message: prefix + length + id + command + data + crc
    message = struct.pack('B B B B', PREFIX, length, ID, SET_SERVO_OFFSETS)
    message += bytes(data_bytes)
    message += struct.pack('B', crc)
    
    return message

def create_get_offsets_message(servo_channel, count):
    """
    Create a GET_SERVO_OFFSETS command message
    
    Args:
        servo_channel: Servo channel (0-17, or 0xFF for all)
        count: Number of offsets to get (1, 3, or 18)
    
    Returns:
        bytes: Packed message ready to send
    """
    length = 2  # servo_channel (1) + count (1)
    
    data_bytes = [servo_channel & 0xFF, count & 0xFF]
    
    # Calculate CRC
    crc = calculate_crc(PREFIX, length, ID, GET_SERVO_OFFSETS, data_bytes)
    
    # Build message: prefix + length + id + command + data + crc
    message = struct.pack('B B B B B B', PREFIX, length, ID, GET_SERVO_OFFSETS, 
                         servo_channel & 0xFF, count & 0xFF)
    message += struct.pack('B', crc)
    
    return message

def create_save_message():
    """Create a SAVE_SERVO_SETTINGS command message"""
    length = 0
    data_bytes = []
    
    # Calculate CRC
    crc = calculate_crc(PREFIX, length, ID, SAVE_SERVO_SETTINGS, data_bytes)
    
    # Build message: prefix + length + id + command + crc
    message = struct.pack('B B B B B', PREFIX, length, ID, SAVE_SERVO_SETTINGS, crc)
    
    return message

def create_get_config_message():
    """
    Create a GET_SERVO_CONFIG command message
    
    Returns:
        bytes: Packed message ready to send
    """
    length = 0
    data_bytes = []
    
    # Calculate CRC
    crc = calculate_crc(PREFIX, length, ID, GET_SERVO_CONFIG, data_bytes)
    
    # Build message: prefix + length + id + command + crc
    message = struct.pack('B B B B B', PREFIX, length, ID, GET_SERVO_CONFIG, crc)
    
    return message

def create_set_config_message(center_pulse, range_deg):
    """
    Create a SET_SERVO_CONFIG command message
    
    Args:
        center_pulse: Center pulse width in microseconds (uint32_t)
        range_deg: Servo range in degrees (float, e.g., 180, 270, 360)
    
    Returns:
        bytes: Packed message ready to send
    """
    length = 8  # center_pulse (4) + range_deg (4)
    
    # Pack data: center_pulse + range_deg
    data_bytes = []
    data_bytes.extend(struct.pack('<I', int(center_pulse)))  # uint32_t
    data_bytes.extend(struct.pack('<f', float(range_deg)))  # float
    
    # Calculate CRC
    crc = calculate_crc(PREFIX, length, ID, SET_SERVO_CONFIG, data_bytes)
    
    # Build message: prefix + length + id + command + data + crc
    message = struct.pack('B B B B', PREFIX, length, ID, SET_SERVO_CONFIG)
    message += bytes(data_bytes)
    message += struct.pack('B', crc)
    
    return message

def parse_message(data):
    """
    Parse a command message from received data
    
    Returns:
        tuple: (prefix, length, id_val, command, data_bytes, crc) or None if invalid
    """
    if len(data) < 5:  # Minimum: prefix + length + id + command + crc
        return None
    
    prefix = data[0]
    length = data[1]
    id_val = data[2]
    command = data[3]
    
    # Check prefix
    if prefix != PREFIX:
        return None
    
    # Check message length
    expected_length = 4 + length + 1  # prefix + length + id + command + data + crc
    if len(data) < expected_length:
        return None
    
    # Extract data and CRC
    data_bytes = list(data[4:4+length])
    crc = data[expected_length - 1]
    
    # Verify CRC
    calculated_crc = calculate_crc(prefix, length, id_val, command, data_bytes)
    if calculated_crc != crc:
        return None
    
    # Verify ID
    if id_val != ID:
        return None
    
    return (prefix, length, id_val, command, data_bytes, crc)

def parse_offsets_response(data_bytes):
    """
    Parse GET_SERVO_OFFSETS response
    Format: [servo_channel (1 byte)] [count (1 byte)] [offsets (count * 4 bytes as floats)]
    
    Returns:
        tuple: (servo_channel, count, offsets_list) or None if invalid
    """
    if len(data_bytes) < 2:
        return None
    
    servo_channel = data_bytes[0]
    count = data_bytes[1]
    
    expected_length = 2 + count * 4
    if len(data_bytes) < expected_length:
        return None
    
    # Extract offsets as floats
    offsets = []
    offset = 2
    for i in range(count):
        if offset + 4 > len(data_bytes):
            break
        offset_bytes = bytes(data_bytes[offset:offset+4])
        offset_value = struct.unpack('<f', offset_bytes)[0]
        offsets.append(offset_value)
        offset += 4
    
    return (servo_channel, count, offsets)

def parse_config_response(data_bytes):
    """
    Parse GET_SERVO_CONFIG response
    Format: [center_pulse (4 bytes uint32_t)] [range_deg (4 bytes float)] 
            [min_pulse (4 bytes uint32_t)] [max_pulse (4 bytes uint32_t)] 
            [max_angle (4 bytes float)]
    
    Returns:
        tuple: (center_pulse, range_deg, min_pulse, max_pulse, max_angle) or None if invalid
    """
    if len(data_bytes) < 20:
        return None
    
    # Extract values
    center_pulse = struct.unpack('<I', bytes(data_bytes[0:4]))[0]
    range_deg = struct.unpack('<f', bytes(data_bytes[4:8]))[0]
    min_pulse = struct.unpack('<I', bytes(data_bytes[8:12]))[0]
    max_pulse = struct.unpack('<I', bytes(data_bytes[12:16]))[0]
    max_angle = struct.unpack('<f', bytes(data_bytes[16:20]))[0]
    
    return (center_pulse, range_deg, min_pulse, max_pulse, max_angle)

def read_response(ser, timeout=3.0):
    """
    Read and parse a response message from serial port
    
    Returns:
        tuple: (command, data_bytes) or (None, None) if no valid message found
    """
    start_time = time.time()
    rx_buffer = bytearray()
    
    while (time.time() - start_time) < timeout:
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
                    # No PREFIX found, clear buffer and wait for more
                    if ser.in_waiting == 0 and (time.time() - start_time) > 0.5:
                        # No more data coming, give up
                        return (None, None)
                    break
            
            # Check if we have enough data for at least the header
            if len(rx_buffer) < 4:
                break
            
            length = rx_buffer[1]
            total_size = 4 + length + 1  # prefix + length + id + command + data + crc
            
            # Check if we have a complete message
            if len(rx_buffer) < total_size:
                # Not enough data yet, wait for more
                if ser.in_waiting == 0 and (time.time() - start_time) > 0.5:
                    # No more data coming, give up
                    return (None, None)
                break
            
            # We have a complete message, try to parse it
            message_data = bytes(rx_buffer[:total_size])
            parsed = parse_message(message_data)
            
            if parsed:
                # Valid message found!
                rx_buffer = rx_buffer[total_size:]  # Remove processed message
                return (parsed[3], parsed[4])  # Return command and data_bytes
            else:
                # Invalid message, skip this byte and try again
                rx_buffer = rx_buffer[1:]
        
        # Small delay to avoid busy waiting
        time.sleep(0.01)
    
    return (None, None)

def print_offsets(servo_channel, count, offsets):
    """Print offsets in a formatted way"""
    if servo_channel == 0xFF and count == 18:
        print("\nAll Servo Offsets:")
        print("=" * 50)
        for i in range(0, 18, 3):
            leg_num = i // 3
            print(f"Leg {leg_num} (Servos {i}-{i+2}):")
            for j in range(3):
                servo_idx = i + j
                print(f"  Servo {servo_idx:2d}: {offsets[servo_idx]:8.4f} rad ({offsets[servo_idx]*180/3.14159:7.2f} deg)")
            print()
    elif count == 3:
        leg_num = servo_channel // 3
        print(f"\nLeg {leg_num} Offsets (Servos {servo_channel}-{servo_channel+2}):")
        print("=" * 50)
        for i, offset in enumerate(offsets):
            servo_idx = servo_channel + i
            print(f"  Servo {servo_idx:2d}: {offset:8.4f} rad ({offset*180/3.14159:7.2f} deg)")
    else:
        print(f"\nServo {servo_channel} Offset:")
        print("=" * 50)
        print(f"  Offset: {offsets[0]:8.4f} rad ({offsets[0]*180/3.14159:7.2f} deg)")

def cmd_read(args):
    """Handle read command"""
    if args.servo is not None:
        servo_channel = args.servo
        count = 1
        print(f"Reading offset for servo {servo_channel}...")
    elif args.leg is not None:
        if args.leg >= NUM_LEGS:
            print(f"Error: Leg number must be 0-{NUM_LEGS-1}")
            sys.exit(1)
        servo_channel = args.leg * 3
        count = 3
        print(f"Reading offsets for leg {args.leg} (servos {servo_channel}-{servo_channel+2})...")
    else:
        servo_channel = 0xFF
        count = 18
        print("Reading all servo offsets...")
    
    message = create_get_offsets_message(servo_channel, count)
    
    try:
        with serial.Serial(args.port, 115200, timeout=3) as ser:
            ser.reset_input_buffer()
            
            if args.verbose:
                print(f"Sending GET_SERVO_OFFSETS command...")
                print(f"  Servo channel: {servo_channel}, Count: {count}")
            
            ser.write(message)
            ser.flush()  # Ensure message is sent immediately
            
            if args.verbose:
                print(f"Sent message ({len(message)} bytes): {' '.join(f'{b:02X}' for b in message[:20])}...")
                print("Waiting for response...")
            
            # Give device time to process and send response
            time.sleep(0.2)
            
            # Read response with extended timeout for first read
            command, data_bytes = read_response(ser, timeout=3.0)
            
            if args.verbose:
                if command is not None:
                    print(f"✓ Received command: {command} (expected: {GET_SERVO_OFFSETS})")
                    print(f"  Data length: {len(data_bytes) if data_bytes else 0} bytes")
                    if data_bytes:
                        print(f"  First 20 bytes: {' '.join(f'{b:02X}' for b in data_bytes[:20])}")
                else:
                    print("✗ No response received")
                    # Try to read any available data for debugging
                    if ser.in_waiting > 0:
                        debug_data = ser.read(ser.in_waiting)
                        print(f"  Available data ({len(debug_data)} bytes): {' '.join(f'{b:02X}' for b in debug_data[:min(50, len(debug_data))])}")
                        # Try to parse it manually
                        if len(debug_data) >= 5:
                            print(f"  Attempting to parse...")
                            parsed = parse_message(debug_data)
                            if parsed:
                                print(f"  Parsed: command={parsed[3]}, data_len={len(parsed[4])}")
                    else:
                        print("  No data available in serial buffer")
                        # Wait a bit more and check again
                        time.sleep(0.2)
                        if ser.in_waiting > 0:
                            debug_data = ser.read(ser.in_waiting)
                            print(f"  After additional wait, received ({len(debug_data)} bytes): {' '.join(f'{b:02X}' for b in debug_data[:min(50, len(debug_data))])}")
            
            if command == GET_SERVO_OFFSETS and data_bytes:
                parsed = parse_offsets_response(data_bytes)
                if parsed:
                    resp_channel, resp_count, offsets = parsed
                    print_offsets(resp_channel, resp_count, offsets)
                else:
                    print("Error: Failed to parse response")
                    if args.verbose:
                        print(f"Data bytes ({len(data_bytes)}): {data_bytes[:min(50, len(data_bytes))]}")
                        print(f"  Hex: {' '.join(f'{b:02X}' for b in data_bytes[:min(50, len(data_bytes))])}")
                    sys.exit(1)
            elif command is not None:
                # Received a different command - might be an error or unexpected response
                print(f"Error: Received unexpected command {command} (expected {GET_SERVO_OFFSETS})")
                if args.verbose:
                    print(f"Data bytes: {data_bytes[:20] if data_bytes and len(data_bytes) >= 20 else data_bytes}")
                sys.exit(1)
            else:
                print("Error: No valid response received")
                if args.verbose:
                    print(f"Received command: {command}, data length: {len(data_bytes) if data_bytes else 0}")
                    if ser.in_waiting > 0:
                        remaining = ser.read(ser.in_waiting)
                        print(f"Remaining data in buffer ({len(remaining)} bytes): {' '.join(f'{b:02X}' for b in remaining[:min(50, len(remaining))])}")
                sys.exit(1)
                
    except serial.SerialException as e:
        print(f"Serial port error: {e}")
        sys.exit(1)
    except KeyboardInterrupt:
        print("\nInterrupted")
        sys.exit(1)

def cmd_write(args):
    """Handle write command"""
    if args.servo is not None:
        if args.offset is None:
            print("Error: --offset required when using --servo")
            sys.exit(1)
        servo_channel = args.servo
        count = 1
        offsets = [args.offset]
        print(f"Setting offset for servo {servo_channel} to {args.offset} rad...")
    elif args.leg is not None:
        if args.offsets is None or len(args.offsets) != 3:
            print("Error: --offsets requires exactly 3 values when using --leg")
            sys.exit(1)
        if args.leg >= NUM_LEGS:
            print(f"Error: Leg number must be 0-{NUM_LEGS-1}")
            sys.exit(1)
        servo_channel = args.leg * 3
        count = 3
        offsets = args.offsets
        print(f"Setting offsets for leg {args.leg} (servos {servo_channel}-{servo_channel+2})...")
    elif args.all:
        if len(args.all) != 18:
            print("Error: --all requires exactly 18 offset values")
            sys.exit(1)
        servo_channel = 0xFF
        count = 18
        offsets = args.all
        print("Setting all 18 servo offsets...")
    else:
        print("Error: Must specify --servo, --leg, or --all")
        sys.exit(1)
    
    message = create_set_offsets_message(servo_channel, count, offsets)
    
    try:
        with serial.Serial(args.port, 115200, timeout=2) as ser:
            ser.reset_input_buffer()
            ser.write(message)
            time.sleep(0.1)  # Give device time to process
            
            print("✓ Offsets set successfully")
            
            if args.verbose:
                print(f"\nSent message:")
                print(f"  Servo channel: {servo_channel}")
                print(f"  Count: {count}")
                print(f"  Offsets: {offsets}")
                
    except serial.SerialException as e:
        print(f"Serial port error: {e}")
        sys.exit(1)
    except KeyboardInterrupt:
        print("\nInterrupted")
        sys.exit(1)

def cmd_save(args):
    """Handle save command"""
    message = create_save_message()
    
    try:
        with serial.Serial(args.port, 115200, timeout=2) as ser:
            ser.reset_input_buffer()
            ser.write(message)
            time.sleep(0.1)  # Give device time to process
            
            print("✓ Servo offsets saved to flash")
                
    except serial.SerialException as e:
        print(f"Serial port error: {e}")
        sys.exit(1)
    except KeyboardInterrupt:
        print("\nInterrupted")
        sys.exit(1)

def cmd_read_config(args):
    """Handle read-config command"""
    print("Reading servo configuration...")
    
    message = create_get_config_message()
    
    try:
        with serial.Serial(args.port, 115200, timeout=3) as ser:
            ser.reset_input_buffer()
            
            if args.verbose:
                print(f"Sending GET_SERVO_CONFIG command...")
            
            ser.write(message)
            ser.flush()
            
            if args.verbose:
                print(f"Sent message ({len(message)} bytes): {' '.join(f'{b:02X}' for b in message)}")
                print("Waiting for response...")
            
            time.sleep(0.2)
            
            command, data_bytes = read_response(ser, timeout=3.0)
            
            if command == GET_SERVO_CONFIG and data_bytes:
                parsed = parse_config_response(data_bytes)
                if parsed:
                    center_pulse, range_deg, min_pulse, max_pulse, max_angle = parsed
                    min_angle = -max_angle  # Calculate min from max (symmetric)
                    print("\nServo Configuration:")
                    print("=" * 50)
                    print(f"Center Pulse:  {center_pulse:4d} μs")
                    print(f"Range:        {range_deg:6.1f} deg")
                    print(f"Max Angle:    {max_angle:8.4f} rad ({max_angle*180/3.14159:7.2f} deg)")
                    print(f"Min Angle:    {min_angle:8.4f} rad ({min_angle*180/3.14159:7.2f} deg)")
                    print(f"Min Pulse:    {min_pulse:4d} μs")
                    print(f"Max Pulse:    {max_pulse:4d} μs")
                    print(f"Pulse Range:  {max_pulse - min_pulse:4d} μs")
                else:
                    print("Error: Failed to parse response")
                    if args.verbose:
                        print(f"Data bytes ({len(data_bytes)}): {data_bytes[:min(50, len(data_bytes))]}")
                    sys.exit(1)
            elif command is not None:
                print(f"Error: Received unexpected command {command} (expected {GET_SERVO_CONFIG})")
                sys.exit(1)
            else:
                print("Error: No valid response received")
                sys.exit(1)
                
    except serial.SerialException as e:
        print(f"Serial port error: {e}")
        sys.exit(1)
    except KeyboardInterrupt:
        print("\nInterrupted")
        sys.exit(1)

def cmd_set_config(args):
    """Handle set-config command"""
    if args.center is None or args.range is None:
        print("Error: --center and --range are required")
        sys.exit(1)
    
    center_pulse = int(args.center)
    range_deg = float(args.range)
    
    if range_deg <= 0.0 or range_deg > 360.0:
        print("Error: range must be between 0 and 360 degrees")
        sys.exit(1)
    
    max_angle_deg = range_deg / 2.0
    min_angle_deg = -max_angle_deg
    
    print(f"Setting servo configuration...")
    print(f"  Center Pulse: {center_pulse} μs")
    print(f"  Range: {range_deg:.1f} deg (±{max_angle_deg:.1f} deg)")
    
    message = create_set_config_message(center_pulse, range_deg)
    
    try:
        with serial.Serial(args.port, 115200, timeout=2) as ser:
            ser.reset_input_buffer()
            ser.write(message)
            time.sleep(0.1)  # Give device time to process
            
            print("✓ Servo configuration set successfully")
            
            if args.verbose:
                print(f"\nSent message:")
                print(f"  Center pulse: {center_pulse}")
                print(f"  Max angle: {max_angle}")
                print(f"  Min angle: {min_angle}")
                
    except serial.SerialException as e:
        print(f"Serial port error: {e}")
        sys.exit(1)
    except KeyboardInterrupt:
        print("\nInterrupted")
        sys.exit(1)

def main():
    parser = argparse.ArgumentParser(
        description='Manage servo angle offsets and configuration',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument('-p', '--port', type=str, default='/dev/ttyACM0',
                       help='Serial port path (default: /dev/ttyACM0)')
    parser.add_argument('-v', '--verbose', action='store_true',
                       help='Show detailed information')
    
    subparsers = parser.add_subparsers(dest='command', help='Command to execute')
    
    # Read command
    read_parser = subparsers.add_parser('read', help='Read servo offsets')
    read_group = read_parser.add_mutually_exclusive_group()
    read_group.add_argument('--servo', type=int, metavar='N',
                          help='Read offset for servo N (0-17)')
    read_group.add_argument('--leg', type=int, metavar='N',
                          help='Read offsets for leg N (0-5)')
    
    # Write command
    write_parser = subparsers.add_parser('write', help='Set servo offsets')
    write_group = write_parser.add_mutually_exclusive_group(required=True)
    write_group.add_argument('--servo', type=int, metavar='N',
                           help='Set offset for servo N (0-17)')
    write_group.add_argument('--leg', type=int, metavar='N',
                           help='Set offsets for leg N (0-5)')
    write_group.add_argument('--all', type=float, nargs=18, metavar='OFFSET',
                           help='Set all 18 servo offsets')
    write_parser.add_argument('--offset', type=float,
                            help='Offset value in radians (for --servo)')
    write_parser.add_argument('--offsets', type=float, nargs=3, metavar='OFFSET',
                            help='Three offset values in radians (for --leg)')
    
    # Save command
    save_parser = subparsers.add_parser('save', help='Save offsets to flash')
    
    # Read config command
    read_config_parser = subparsers.add_parser('read-config', help='Read servo configuration (range and pulses)')
    
    # Set config command
    set_config_parser = subparsers.add_parser('set-config', help='Set servo configuration')
    set_config_parser.add_argument('--center', type=int, metavar='PULSE',
                                  help='Center pulse width in microseconds (e.g., 1500)')
    set_config_parser.add_argument('--range', type=float, metavar='DEGREES',
                                  help='Servo range in degrees (e.g., 180, 270, 360)')
    
    args = parser.parse_args()
    
    if args.command == 'read':
        cmd_read(args)
    elif args.command == 'write':
        cmd_write(args)
    elif args.command == 'save':
        cmd_save(args)
    elif args.command == 'read-config':
        cmd_read_config(args)
    elif args.command == 'set-config':
        cmd_set_config(args)
    else:
        parser.print_help()
        sys.exit(1)

if __name__ == "__main__":
    main()

