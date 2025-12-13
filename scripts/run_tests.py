#!/usr/bin/env python3
"""
Test Runner Script
Runs position and sweep tests with settings from log.csv and generates plots

This script:
1. Reads test settings from log.csv (one test per line)
2. Runs position_test_log_ram.py for each test
3. Runs sweep_log_ram.py for each test
4. Generates plots using plot_ram_log.py
5. Saves plots in {output}/{interval}ms/ folder structure (default: logs/micro/{interval}ms/)

CSV format (log.csv):
    interval,step,delay,speed,average,range_min,range_max,cycles,port,channel
    - interval: ADC reading interval in milliseconds
    - step: Step size in radians (for position test)
    - delay: Delay at each position in milliseconds (for position test)
    - speed: Sweep speed in steps per second (for sweep test)
    - average: ADC averaging count (1-255)
    - range_min: Minimum angle in radians
    - range_max: Maximum angle in radians
    - cycles: Number of complete cycles
    - port: Serial port path (optional, defaults to /dev/ttyACM0)
    - channel: Channel number(s) to test/plot (0-17, optional, comma-separated for multiple, defaults to all)

Usage:
    python run_tests.py [options]
    
Options:
    -c, --config FILE    Path to CSV config file (default: log.csv)
    -p, --port PORT       Override serial port for all tests
    -o, --output DIR      Output directory for plots (default: logs/micro)
    -v, --verbose         Show detailed output
    -s, --skip-position   Skip position tests
    -w, --skip-sweep      Skip sweep tests
"""

import csv
import subprocess
import sys
import argparse
from pathlib import Path
from datetime import datetime

# Script paths (relative to this script's directory)
SCRIPT_DIR = Path(__file__).parent
POSITION_SCRIPT = SCRIPT_DIR / 'position_test_log_ram.py'
SWEEP_SCRIPT = SCRIPT_DIR / 'sweep_log_ram.py'
PLOT_SCRIPT = SCRIPT_DIR / 'plot_ram_log.py'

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
            required_cols = ['interval', 'step', 'delay', 'speed', 'average', 
                           'range_min', 'range_max', 'cycles']
            for row_num, row in enumerate(reader, start=2):  # Start at 2 (header is row 1)
                # Check if all required columns are present
                missing = [col for col in required_cols if col not in row]
                if missing:
                    print(f"Warning: Row {row_num} missing columns: {missing}. Skipping.")
                    continue
                
                # Skip empty rows
                if not any(row.values()):
                    continue
                
                try:
                    test = {
                        'interval': int(row['interval']),
                        'step': float(row['step']),
                        'delay': int(row['delay']),
                        'speed': float(row['speed']),
                        'average': int(row['average']),
                        'range_min': float(row['range_min']),
                        'range_max': float(row['range_max']),
                        'cycles': int(row['cycles']),
                        'port': row.get('port', '/dev/ttyACM0').strip() or '/dev/ttyACM0',
                        'channel': row.get('channel', '').strip() or None
                    }
                    
                    # Validate channel if provided
                    if test['channel']:
                        try:
                            # Parse comma-separated channels
                            channels = [int(c.strip()) for c in test['channel'].split(',')]
                            if any(c < 0 or c > 17 for c in channels):
                                print(f"Warning: Row {row_num} has invalid channel numbers (must be 0-17). Skipping.")
                                continue
                            test['channel'] = ','.join(str(c) for c in channels)  # Normalize format
                        except ValueError:
                            print(f"Warning: Row {row_num} has invalid channel format. Skipping.")
                            continue
                    
                    # Validate values
                    if test['interval'] < 1:
                        print(f"Warning: Row {row_num} has invalid interval ({test['interval']}). Skipping.")
                        continue
                    if test['average'] < 1 or test['average'] > 255:
                        print(f"Warning: Row {row_num} has invalid average ({test['average']}). Skipping.")
                        continue
                    if test['range_min'] >= test['range_max']:
                        print(f"Warning: Row {row_num} has invalid range. Skipping.")
                        continue
                    if test['step'] <= 0:
                        print(f"Warning: Row {row_num} has invalid step ({test['step']}). Skipping.")
                        continue
                    if test['delay'] < 0:
                        print(f"Warning: Row {row_num} has invalid delay ({test['delay']}). Skipping.")
                        continue
                    if test['speed'] <= 0:
                        print(f"Warning: Row {row_num} has invalid speed ({test['speed']}). Skipping.")
                        continue
                    if test['cycles'] < 1:
                        print(f"Warning: Row {row_num} has invalid cycles ({test['cycles']}). Skipping.")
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

def run_position_test(test, port_override=None, verbose=False):
    """Run position test and return CSV output path"""
    port = port_override or test['port']
    
    # Create temporary CSV filename
    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    csv_file = SCRIPT_DIR / f'position_test_{timestamp}.csv'
    
    cmd = [
        sys.executable,
        str(POSITION_SCRIPT),
        '-p', port,
        '-i', str(test['interval']),
        '-a', str(test['average']),
        '-s', str(test['step']),
        '-d', str(test['delay']),
        '-r', str(test['range_min']), str(test['range_max']),
        '-c', str(test['cycles']),
        '-o', str(csv_file)
    ]
    
    if verbose:
        cmd.append('-v')
    
    success = run_command(cmd, verbose=verbose)
    
    if success and csv_file.exists():
        return csv_file
    else:
        return None

def run_sweep_test(test, port_override=None, verbose=False):
    """Run sweep test and return CSV output path"""
    port = port_override or test['port']
    
    # Create temporary CSV filename
    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    csv_file = SCRIPT_DIR / f'sweep_test_{timestamp}.csv'
    
    cmd = [
        sys.executable,
        str(SWEEP_SCRIPT),
        '-p', port,
        '-i', str(test['interval']),
        '-a', str(test['average']),
        '-s', str(test['speed']),
        '-r', str(test['range_min']), str(test['range_max']),
        '-c', str(test['cycles']),
        '-o', str(csv_file)
    ]
    
    if verbose:
        cmd.append('-v')
    
    success = run_command(cmd, verbose=verbose)
    
    if success and csv_file.exists():
        return csv_file
    else:
        return None

def plot_csv(csv_file, output_png, channel=None, verbose=False):
    """Generate plot from CSV file"""
    cmd = [
        sys.executable,
        str(PLOT_SCRIPT),
        str(csv_file),
        '-s', str(output_png)
    ]
    
    # Add channel filter if specified
    if channel:
        cmd.extend(['-c', channel])
    
    success = run_command(cmd, verbose=verbose)
    return success

def main():
    parser = argparse.ArgumentParser(
        description='Run position and sweep tests with settings from CSV and generate plots',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument('-c', '--config', type=str, default='log.csv',
                       help='Path to CSV config file (default: log.csv)')
    parser.add_argument('-p', '--port', type=str, default=None,
                       help='Override serial port for all tests')
    parser.add_argument('-o', '--output', type=str, default=None,
                       help='Output directory for plots (default: logs/micro)')
    parser.add_argument('-v', '--verbose', action='store_true',
                       help='Show detailed output')
    parser.add_argument('-s', '--skip-position', action='store_true',
                       help='Skip position tests')
    parser.add_argument('-w', '--skip-sweep', action='store_true',
                       help='Skip sweep tests')
    
    args = parser.parse_args()
    
    # Resolve config file path
    config_file = Path(args.config)
    if not config_file.is_absolute():
        config_file = SCRIPT_DIR / config_file
    
    # Resolve output directory path
    if args.output:
        logs_dir = Path(args.output)
        if not logs_dir.is_absolute():
            logs_dir = SCRIPT_DIR.parent / logs_dir
    else:
        logs_dir = SCRIPT_DIR.parent / 'logs' / 'micro'
    
    # Read test configurations
    print("Reading test configuration...")
    tests = read_test_config(config_file)
    
    if not tests:
        print("No valid tests found in configuration file.")
        sys.exit(1)
    
    print(f"Found {len(tests)} test(s) to run")
    print()
    
    # Create logs directory structure
    logs_dir.mkdir(parents=True, exist_ok=True)
    
    # Run tests
    total_tests = len(tests)
    for test_num, test in enumerate(tests, 1):
        print("=" * 70)
        print(f"Test {test_num}/{total_tests}")
        print("=" * 70)
        print(f"Interval: {test['interval']}ms")
        print(f"Step: {test['step']} rad")
        print(f"Delay: {test['delay']}ms")
        print(f"Speed: {test['speed']} steps/s")
        print(f"Average: {test['average']} samples")
        print(f"Range: {test['range_min']:.3f} to {test['range_max']:.3f} rad")
        print(f"Cycles: {test['cycles']}")
        print(f"Channel: {test['channel'] if test['channel'] else 'all'}")
        print(f"Port: {args.port or test['port']}")
        print(f"Output: {logs_dir}")
        print()
        
        # Create folder for this interval
        interval_dir = logs_dir / f"{test['interval']}ms"
        interval_dir.mkdir(parents=True, exist_ok=True)
        
        # Run position test
        if not args.skip_position:
            print(f"Running position test...")
            position_csv = run_position_test(test, port_override=args.port, verbose=args.verbose)
            
            if position_csv and position_csv.exists():
                # Generate plot filename: position-{step}-{delay}-ch{channel}.png
                channel_suffix = f"-ch{test['channel']}" if test['channel'] else ""
                plot_name = f"position-{test['step']}-{test['delay']}{channel_suffix}.png"
                plot_path = interval_dir / plot_name
                
                print(f"Generating plot: {plot_path}")
                if plot_csv(position_csv, plot_path, channel=test['channel'], verbose=args.verbose):
                    print(f"✓ Position test completed: {plot_path}")
                else:
                    print(f"✗ Failed to generate plot for position test")
                
                # Clean up temporary CSV
                try:
                    position_csv.unlink()
                except:
                    pass
            else:
                print(f"✗ Position test failed or no data generated")
        else:
            print("Skipping position test (--skip-position)")
        
        print()
        
        # Run sweep test
        if not args.skip_sweep:
            print(f"Running sweep test...")
            sweep_csv = run_sweep_test(test, port_override=args.port, verbose=args.verbose)
            
            if sweep_csv and sweep_csv.exists():
                # Generate plot filename: sweep-{speed}-ch{channel}.png
                channel_suffix = f"-ch{test['channel']}" if test['channel'] else ""
                plot_name = f"sweep-{test['speed']}{channel_suffix}.png"
                plot_path = interval_dir / plot_name
                
                print(f"Generating plot: {plot_path}")
                if plot_csv(sweep_csv, plot_path, channel=test['channel'], verbose=args.verbose):
                    print(f"✓ Sweep test completed: {plot_path}")
                else:
                    print(f"✗ Failed to generate plot for sweep test")
                
                # Clean up temporary CSV
                try:
                    sweep_csv.unlink()
                except:
                    pass
            else:
                print(f"✗ Sweep test failed or no data generated")
        else:
            print("Skipping sweep test (--skip-sweep)")
        
        print()
    
    print("=" * 70)
    print("All tests completed!")
    print(f"Results saved in: {logs_dir}")
    print("=" * 70)

if __name__ == "__main__":
    main()

