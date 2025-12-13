#!/usr/bin/env python3
"""
RAM Log Data Visualizer
Plots ADC values and servo angles from RAM log CSV file with dark mode theme

Usage:
    python plot_ram_log.py <csv_file> [options]
    
    Options:
        -s, --save FIGURE    Save plot to file instead of displaying
        -t, --title TITLE    Custom plot title
        -w, --width WIDTH    Figure width in inches (default: 14)
        -h, --height HEIGHT  Figure height in inches (default: 8)
        -c, --channels LIST  Comma-separated list of channels to plot (0-17, default: all)
        -a, --adc-only       Plot only ADC values
        -p, --servo-only     Plot only servo angles
        -v, --verbose        Show detailed data analysis
"""

import matplotlib.pyplot as plt
import pandas as pd
import numpy as np
import argparse
import sys
from pathlib import Path

# Set dark theme style
plt.style.use('dark_background')

def plot_ram_log_data(csv_file, save_path=None, title=None, figsize=(14, 8), 
                     channels=None, plot_adc=True, plot_servo=True,
                     verbose=False):
    """
    Plot RAM log data from CSV file
    
    Args:
        csv_file: Path to CSV file
        save_path: Optional path to save figure (if None, displays interactively)
        title: Optional custom title
        figsize: Figure size tuple (width, height) in inches
        channels: List of channel numbers to plot (None = all)
        plot_adc: If True, plot ADC values
        plot_servo: If True, plot servo angles
        verbose: If True, show detailed analysis
    """
    # Read CSV file
    try:
        df = pd.read_csv(csv_file)
    except FileNotFoundError:
        print(f"Error: File not found: {csv_file}")
        sys.exit(1)
    except Exception as e:
        print(f"Error reading CSV file: {e}")
        sys.exit(1)
    
    # Validate required columns
    required_cols = ['index', 'timestamp_ms']
    missing_cols = [col for col in required_cols if col not in df.columns]
    if missing_cols:
        print(f"Error: Missing required columns: {missing_cols}")
        sys.exit(1)
    
    # Check for ADC and servo columns
    adc_cols = [col for col in df.columns if col.startswith('adc_value_')]
    servo_cols = [col for col in df.columns if col.startswith('servo_angle_')]
    
    if not adc_cols and plot_adc:
        print("Warning: No ADC value columns found.")
        plot_adc = False
    if not servo_cols and plot_servo:
        print("Warning: No servo angle columns found.")
        plot_servo = False
    
    if not plot_adc and not plot_servo:
        print("Error: Nothing to plot (both ADC and servo plotting disabled)")
        sys.exit(1)
    
    # Parse channel numbers
    available_adc_channels = []
    for col in adc_cols:
        try:
            channel_num = int(col.replace('adc_value_', ''))
            available_adc_channels.append(channel_num)
        except ValueError:
            continue
    
    available_servo_channels = []
    for col in servo_cols:
        try:
            channel_num = int(col.replace('servo_angle_', ''))
            available_servo_channels.append(channel_num)
        except ValueError:
            continue
    
    available_adc_channels.sort()
    available_servo_channels.sort()
    
    # Filter channels if specified
    if channels is not None:
        channels = [int(c) for c in channels]
        available_adc_channels = [c for c in available_adc_channels if c in channels]
        available_servo_channels = [c for c in available_servo_channels if c in channels]
        if not available_adc_channels and not available_servo_channels:
            print(f"Error: None of the specified channels are available")
            sys.exit(1)
    
    # Convert timestamp to relative time in seconds
    start_time = df['timestamp_ms'].iloc[0]
    df['time_relative'] = (df['timestamp_ms'] - start_time) / 1000.0
    
    # Verbose data analysis
    if verbose:
        print("\n" + "="*70)
        print("DATA ANALYSIS")
        print("="*70)
        
        total_samples = len(df)
        duration = df['time_relative'].iloc[-1]
        sample_rate = total_samples / duration if duration > 0 else 0
        
        print(f"\nOverall Statistics:")
        print(f"  Total samples: {total_samples}")
        print(f"  Duration: {duration:.2f} s")
        print(f"  Sample rate: {sample_rate:.1f} Hz")
        
        if plot_adc and available_adc_channels:
            print(f"\nADC Values (radians):")
            print(f"{'Channel':<10} {'Mean':<12} {'Std':<12} {'Min':<12} {'Max':<12} {'Range':<12}")
            print("-" * 70)
            
            for channel in available_adc_channels:
                col_name = f'adc_value_{channel}'
                if col_name in df.columns:
                    adc_data = df[col_name].dropna()
                    if len(adc_data) > 0:
                        mean_val = adc_data.mean()
                        std_val = adc_data.std()
                        min_val = adc_data.min()
                        max_val = adc_data.max()
                        range_val = max_val - min_val
                        print(f"Ch{channel:<8} {mean_val:>10.4f}  {std_val:>10.4f}  {min_val:>10.4f}  {max_val:>10.4f}  {range_val:>10.4f}")
        
        if plot_servo and available_servo_channels:
            print(f"\nServo Angles (radians):")
            print(f"{'Channel':<10} {'Mean':<12} {'Std':<12} {'Min':<12} {'Max':<12} {'Range':<12}")
            print("-" * 70)
            
            for channel in available_servo_channels:
                col_name = f'servo_angle_{channel}'
                if col_name in df.columns:
                    servo_data = df[col_name].dropna()
                    if len(servo_data) > 0:
                        mean_val = servo_data.mean()
                        std_val = servo_data.std()
                        min_val = servo_data.min()
                        max_val = servo_data.max()
                        range_val = max_val - min_val
                        print(f"Ch{channel:<8} {mean_val:>10.4f}  {std_val:>10.4f}  {min_val:>10.4f}  {max_val:>10.4f}  {range_val:>10.4f}")
        
        # Correlation between ADC and servo angles
        if plot_adc and plot_servo and available_adc_channels and available_servo_channels:
            print(f"\nADC vs Servo Correlation:")
            print(f"{'Channel':<10} {'Correlation':<12}")
            print("-" * 70)
            
            for channel in available_adc_channels:
                if channel in available_servo_channels:
                    adc_col = f'adc_value_{channel}'
                    servo_col = f'servo_angle_{channel}'
                    
                    if adc_col in df.columns and servo_col in df.columns:
                        # Get valid data (both ADC and servo have values)
                        valid_mask = df[adc_col].notna() & df[servo_col].notna()
                        if valid_mask.sum() > 10:
                            adc_data = df.loc[valid_mask, adc_col].values
                            servo_data = df.loc[valid_mask, servo_col].values
                            
                            if len(adc_data) > 1 and len(servo_data) > 1:
                                correlation = np.corrcoef(adc_data, servo_data)[0, 1]
                                if not np.isnan(correlation):
                                    print(f"Ch{channel:<8} {correlation:>10.4f}")
        
        print("="*70 + "\n")
    
    # Create figure with dark theme
    fig, ax = plt.subplots(figsize=figsize, facecolor='#1e1e1e')
    ax.set_facecolor('#1e1e1e')
    
    # Color palette for channels
    colors = plt.cm.tab20(np.linspace(0, 1, 20))
    
    # Plot ADC values
    if plot_adc:
        for i, channel in enumerate(available_adc_channels):
            col_name = f'adc_value_{channel}'
            if col_name in df.columns:
                adc_data = df[col_name]
                valid_mask = adc_data.notna()
                
                ax.plot(df.loc[valid_mask, 'time_relative'], 
                       adc_data.loc[valid_mask],
                       color=colors[i % len(colors)], 
                       linewidth=1.5, alpha=0.8, 
                       label=f'ADC Ch{channel}', linestyle='-')
    
    # Plot servo angles
    if plot_servo:
        for i, channel in enumerate(available_servo_channels):
            col_name = f'servo_angle_{channel}'
            if col_name in df.columns:
                servo_data = df[col_name]
                valid_mask = servo_data.notna()
                
                # Use different line style for servo angles
                linestyle = '--' if plot_adc else '-'
                color_idx = (i + len(available_adc_channels)) % len(colors) if plot_adc else i
                
                ax.plot(df.loc[valid_mask, 'time_relative'], 
                       servo_data.loc[valid_mask],
                       color=colors[color_idx % len(colors)], 
                       linewidth=1.5, alpha=0.8, 
                       label=f'Servo Ch{channel}', linestyle=linestyle)
    
    # Customize plot
    ax.set_ylabel('Angle (radians)', color='#ffffff', fontsize=12, fontweight='bold')
    ax.set_xlabel('Time (seconds)', color='#ffffff', fontsize=12, fontweight='bold')
    
    # Set title
    if title:
        ax.set_title(title, color='#ffffff', fontsize=14, fontweight='bold', pad=20)
    else:
        csv_name = Path(csv_file).stem
        plot_types = []
        if plot_adc:
            plot_types.append("ADC")
        if plot_servo:
            plot_types.append("Servo")
        plot_type_str = " & ".join(plot_types)
        ax.set_title(f'RAM Log Data - {plot_type_str} - {csv_name}', 
                    color='#ffffff', fontsize=14, fontweight='bold', pad=20)
    
    # Customize grid
    ax.grid(True, color='#333333', linestyle='--', linewidth=0.5, alpha=0.5)
    ax.set_axisbelow(True)
    
    # Customize spines (plot borders)
    for spine in ax.spines.values():
        spine.set_color('#555555')
        spine.set_linewidth(1)
    
    # Customize ticks
    ax.tick_params(colors='#cccccc', labelsize=10)
    
    # Calculate statistics
    duration = df['time_relative'].iloc[-1]
    sample_count = len(df)
    sample_rate = sample_count / duration if duration > 0 else 0
    
    stats_lines = [
        f'Samples: {sample_count}',
        f'Duration: {duration:.2f} s',
        f'Rate: {sample_rate:.1f} Hz',
    ]
    
    if plot_adc and available_adc_channels:
        stats_lines.append('')
        stats_lines.append('ADC Values:')
        # Show first few channels in stats box
        max_stats_lines = 5
        for i, channel in enumerate(available_adc_channels[:max_stats_lines]):
            col_name = f'adc_value_{channel}'
            if col_name in df.columns:
                adc_data = df[col_name].dropna()
                if len(adc_data) > 0:
                    mean_val = adc_data.mean()
                    std_val = adc_data.std()
                    stats_lines.append(f'  Ch{channel}: {mean_val:.3f}±{std_val:.3f} rad')
        if len(available_adc_channels) > max_stats_lines:
            stats_lines.append(f'  ... ({len(available_adc_channels) - max_stats_lines} more)')
    
    if plot_servo and available_servo_channels:
        stats_lines.append('')
        stats_lines.append('Servo Angles:')
        # Show first few channels in stats box
        max_stats_lines = 5
        for i, channel in enumerate(available_servo_channels[:max_stats_lines]):
            col_name = f'servo_angle_{channel}'
            if col_name in df.columns:
                servo_data = df[col_name].dropna()
                if len(servo_data) > 0:
                    mean_val = servo_data.mean()
                    std_val = servo_data.std()
                    stats_lines.append(f'  Ch{channel}: {mean_val:.3f}±{std_val:.3f} rad')
        if len(available_servo_channels) > max_stats_lines:
            stats_lines.append(f'  ... ({len(available_servo_channels) - max_stats_lines} more)')
    
    stats_text = '\n'.join(stats_lines)
    
    # Add text box with statistics
    text_box = ax.text(0.02, 0.98, stats_text,
                      transform=ax.transAxes,
                      fontsize=8,
                      verticalalignment='top',
                      bbox=dict(boxstyle='round', facecolor='#2d2d2d', 
                               edgecolor='#555555', alpha=0.8, pad=1),
                      color='#ffffff',
                      family='monospace')
    
    # Add legend (compact, but may need to be outside if too many channels)
    total_channels = len(available_adc_channels) + len(available_servo_channels)
    if total_channels <= 10:
        ax.legend(loc='upper right', facecolor='#2d2d2d', 
                 edgecolor='#555555', labelcolor='#ffffff', framealpha=0.8,
                 fontsize=8, handlelength=1.5, handletextpad=0.5, 
                 borderpad=0.5, columnspacing=1.0, ncol=1)
    else:
        # Too many channels, put legend outside or use compact format
        ax.legend(loc='center left', bbox_to_anchor=(1.02, 0.5),
                 facecolor='#2d2d2d', edgecolor='#555555', labelcolor='#ffffff', 
                 framealpha=0.8, fontsize=7, handlelength=1.0, handletextpad=0.3,
                 borderpad=0.3, columnspacing=0.5, ncol=1)
    
    # Tight layout
    plt.tight_layout()
    
    # Save or show
    if save_path:
        plt.savefig(save_path, facecolor='#1e1e1e', dpi=150, bbox_inches='tight')
        print(f"Plot saved to: {save_path}")
    else:
        plt.show()

def main():
    parser = argparse.ArgumentParser(
        description='Visualize RAM log data (ADC values and servo angles) from CSV file',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument('csv_file', type=str, help='CSV file to plot')
    parser.add_argument('-s', '--save', type=str, help='Save plot to file instead of displaying')
    parser.add_argument('-t', '--title', type=str, help='Custom plot title')
    parser.add_argument('-w', '--width', type=float, default=14, help='Figure width in inches')
    parser.add_argument('--height', type=float, default=8, help='Figure height in inches')
    parser.add_argument('-c', '--channels', type=str, 
                       help='Comma-separated list of channels to plot (0-17, default: all)')
    parser.add_argument('-a', '--adc-only', action='store_true',
                       help='Plot only ADC values')
    parser.add_argument('-p', '--servo-only', action='store_true',
                       help='Plot only servo angles')
    parser.add_argument('-v', '--verbose', action='store_true',
                       help='Show detailed data analysis')
    
    args = parser.parse_args()
    
    # Validate CSV file exists
    csv_path = Path(args.csv_file)
    if not csv_path.exists():
        print(f"Error: CSV file not found: {args.csv_file}")
        sys.exit(1)
    
    # Parse channels if provided
    channels = None
    if args.channels:
        try:
            channels = [int(c.strip()) for c in args.channels.split(',')]
            # Validate channel numbers
            if any(c < 0 or c > 17 for c in channels):
                print("Error: Channel numbers must be between 0 and 17")
                sys.exit(1)
        except ValueError:
            print("Error: Invalid channel list format. Use comma-separated numbers (e.g., '0,1,2')")
            sys.exit(1)
    
    # Determine what to plot
    plot_adc = not args.servo_only
    plot_servo = not args.adc_only
    
    # Create figure size tuple
    figsize = (args.width, args.height)
    
    # Plot the data
    plot_ram_log_data(args.csv_file, args.save, args.title, figsize, 
                     channels, plot_adc, plot_servo, args.verbose)

if __name__ == "__main__":
    main()

