#!/usr/bin/env python3
"""
Servo Sweep Script
Sweeps specified servo(s) from minimum to maximum angle and back via USB CDC ACM

The servos sweep from -2.356 radians (-135 degrees) to +2.356 radians (+135 degrees),
which corresponds to 500us to 2500us pulse width. 0 radians is the center position.

Usage:
    # Sweep a single servo
    python sweep_servos.py --servo 5
    
    # Sweep multiple servos
    python sweep_servos.py --servos 0 1 2
    
    # Sweep with custom range and speed
    python sweep_servos.py --servo 5 --range -1.0 1.0 --speed 5
    
    # Sweep for a specific number of cycles
    python sweep_servos.py --servos 0 1 2 --cycles 3

Options:
    -p, --port PORT        Serial port path (default: /dev/ttyACM0)
    -s, --servo CH         Single servo channel to sweep (0-17)
    --servos CH1 CH2 ...   Multiple servo channels to sweep (0-17)
    --speed SPEED          Sweep speed in steps per second (default: 10)
    -r, --range MIN MAX    Angle range in radians (default: -2.356 to 2.356)
    -c, --cycles CYCLES    Number of complete sweep cycles (0 = infinite, default: 0)
    --hold-angle ANGLE     Angle to hold non-sweeping servos at (default: 0.0)
    -v, --verbose          Show detailed information
"""

import serial
import struct
import sys
import time
import argparse
import math
from parse_header import get_message_constants

# Get constants from header file
_constants = get_message_constants()
PREFIX = _constants['PREFIX']
ID = _constants['ID']
JOINTS_COMMAND = _constants['commands']['JOINTS']
NUM_SERVO_CHANNELS = 18

# Servo angle range (radians)
SERVO_MIN_ANGLE_RAD = -2.356  # -135 degrees
SERVO_MAX_ANGLE_RAD = 2.356   # +135 degrees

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
        description='Sweep specified servo(s) from min to max angle and back',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument('-p', '--port', type=str, default='/dev/ttyACM0',
                       help='Serial port path (default: /dev/ttyACM0)')
    parser.add_argument('-s', '--servo', type=int, metavar='CH',
                       help='Single servo channel to sweep (0-17)')
    parser.add_argument('--servos', type=int, nargs='+', metavar='CH',
                       help='Multiple servo channels to sweep (0-17)')
    parser.add_argument('--speed', type=float, default=10.0,
                       help='Sweep speed in steps per second (default: 10)')
    parser.add_argument('-r', '--range', nargs=2, type=float,
                       metavar=('MIN', 'MAX'),
                       default=[SERVO_MIN_ANGLE_RAD, SERVO_MAX_ANGLE_RAD],
                       help=f'Angle range in radians (default: {SERVO_MIN_ANGLE_RAD} to {SERVO_MAX_ANGLE_RAD})')
    parser.add_argument('-c', '--cycles', type=int, default=0,
                       help='Number of complete sweep cycles (0 = infinite, default: 0)')
    parser.add_argument('--hold-angle', type=float, default=0.0,
                       help='Angle to hold non-sweeping servos at in radians (default: 0.0)')
    parser.add_argument('-v', '--verbose', action='store_true',
                       help='Show detailed information')
    
    args = parser.parse_args()
    
    # Determine which servos to sweep
    if args.servo is not None and args.servos is not None:
        print("Error: Cannot specify both --servo and --servos")
        sys.exit(1)
    
    if args.servo is not None:
        servo_channels = [args.servo]
    elif args.servos is not None:
        servo_channels = args.servos
    else:
        print("Error: Must specify either --servo or --servos")
        sys.exit(1)
    
    # Validate servo channels
    for ch in servo_channels:
        if ch < 0 or ch >= NUM_SERVO_CHANNELS:
            print(f"Error: Servo channel {ch} is out of range (0-{NUM_SERVO_CHANNELS-1})")
            sys.exit(1)
    
    # Remove duplicates while preserving order
    servo_channels = list(dict.fromkeys(servo_channels))
    
    min_angle = args.range[0]
    max_angle = args.range[1]
    
    if min_angle >= max_angle:
        print(f"Error: MIN angle ({min_angle}) must be less than MAX angle ({max_angle})")
        sys.exit(1)
    
    # Calculate step size based on speed
    # For smooth sweeping, we'll use a reasonable step size
    step_size = (max_angle - min_angle) / 100.0  # 100 steps per sweep direction
    step_delay = 1.0 / args.speed  # Delay between steps
    
    # Configure serial port
    serial_port = args.port
    baud_rate = 115200
    timeout = 1
    
    try:
        with serial.Serial(serial_port, baud_rate, timeout=timeout) as ser:
            if args.verbose:
                print(f"Connected to {serial_port}")
                print(f"Sweep configuration:")
                print(f"  Servos to sweep: {servo_channels}")
                print(f"  Angle range: {min_angle:.3f} to {max_angle:.3f} radians")
                print(f"  Step size: {step_size:.4f} radians")
                print(f"  Step delay: {step_delay:.3f} seconds")
                print(f"  Hold angle (other servos): {args.hold_angle:.3f} radians")
                print(f"  Cycles: {'infinite' if args.cycles == 0 else args.cycles}")
                print()
            
            print(f"Sweeping servo(s) {servo_channels}...")
            print("Press Ctrl+C to stop")
            print()
            
            cycle_count = 0
            try:
                while True:
                    # Sweep forward: min to max
                    if args.verbose:
                        print(f"Cycle {cycle_count + 1}: Sweeping forward (min to max)...")
                    
                    angle = min_angle
                    while angle <= max_angle:
                        # Create array of 18 angles
                        # Set sweeping servos to current angle, others to hold angle
                        angles = [args.hold_angle] * NUM_SERVO_CHANNELS
                        for ch in servo_channels:
                            angles[ch] = angle
                        
                        # Create and send message
                        message = create_joints_message(angles)
                        ser.write(message)
                        
                        if args.verbose:
                            angle_str = ', '.join([f"{angles[ch]:.3f}" for ch in servo_channels])
                            print(f"  Servos {servo_channels}: {angle_str} rad ({math.degrees(angle):.1f}°)")
                        
                        angle += step_size
                        time.sleep(step_delay)
                    
                    # Sweep backward: max to min
                    if args.verbose:
                        print(f"Cycle {cycle_count + 1}: Sweeping backward (max to min)...")
                    
                    angle = max_angle
                    while angle >= min_angle:
                        # Create array of 18 angles
                        # Set sweeping servos to current angle, others to hold angle
                        angles = [args.hold_angle] * NUM_SERVO_CHANNELS
                        for ch in servo_channels:
                            angles[ch] = angle
                        
                        # Create and send message
                        message = create_joints_message(angles)
                        ser.write(message)
                        
                        if args.verbose:
                            angle_str = ', '.join([f"{angles[ch]:.3f}" for ch in servo_channels])
                            print(f"  Servos {servo_channels}: {angle_str} rad ({math.degrees(angle):.1f}°)")
                        
                        angle -= step_size
                        time.sleep(step_delay)
                    
                    cycle_count += 1
                    
                    # Check if we've completed the requested number of cycles
                    if args.cycles > 0 and cycle_count >= args.cycles:
                        break
                    
                    if not args.verbose:
                        print(f"Completed cycle {cycle_count}")
                    
            except KeyboardInterrupt:
                print()
                print(f"\nStopped after {cycle_count} cycle(s)")
                
                # Return swept servos to center position (or hold angle)
                print(f"Returning swept servos to {args.hold_angle:.3f} radians...")
                angles = [args.hold_angle] * NUM_SERVO_CHANNELS
                message = create_joints_message(angles)
                ser.write(message)
                time.sleep(0.1)
                print("Done")
                
    except serial.SerialException as e:
        print(f"Serial port error: {e}")
        print(f"Make sure {serial_port} exists and is not in use by another program")
        sys.exit(1)
    except FileNotFoundError:
        print(f"Serial port {serial_port} not found")
        sys.exit(1)

if __name__ == "__main__":
    main()


