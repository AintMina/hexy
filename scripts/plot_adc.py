#!/usr/bin/env python3
"""
ADC Data Visualizer
Plots ADC channel data from CSV file with dark mode theme

Usage:
    python plot_adc.py <csv_file> [options]
    
    Options:
        -s, --save FIGURE    Save plot to file instead of displaying
        -t, --title TITLE    Custom plot title
        -w, --width WIDTH    Figure width in inches (default: 12)
        -h, --height HEIGHT  Figure height in inches (default: 6)
"""

import matplotlib.pyplot as plt
import matplotlib.dates as mdates
import pandas as pd
import argparse
import sys
from pathlib import Path
from datetime import datetime, timedelta

# Set dark theme style
plt.style.use('dark_background')

def plot_adc_data(csv_file, save_path=None, title=None, figsize=(12, 6)):
    """
    Plot ADC data from CSV file
    
    Args:
        csv_file: Path to CSV file
        save_path: Optional path to save figure (if None, displays interactively)
        title: Optional custom title
        figsize: Figure size tuple (width, height) in inches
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
    required_cols = ['timestamp_ms', 'channel', 'value_raw']
    missing_cols = [col for col in required_cols if col not in df.columns]
    if missing_cols:
        print(f"Error: Missing required columns: {missing_cols}")
        sys.exit(1)
    
    # Get channel number (should be same for all rows)
    channel = df['channel'].iloc[0]
    
    # Convert timestamp from milliseconds to datetime
    # Use first timestamp as reference (assuming it's relative time from device start)
    start_time = df['timestamp_ms'].iloc[0]
    df['time_relative'] = (df['timestamp_ms'] - start_time) / 1000.0  # Convert to seconds
    
    # Debug: Analyze timestamp accuracy
    print("\n" + "="*60)
    print("TIMESTAMP ACCURACY DEBUG")
    print("="*60)
    
    # Calculate time intervals between consecutive samples (in milliseconds)
    if len(df) > 1:
        intervals_ms = df['timestamp_ms'].diff().dropna()
        
        # Statistics on intervals
        mean_interval = intervals_ms.mean()
        std_interval = intervals_ms.std()
        min_interval = intervals_ms.min()
        max_interval = intervals_ms.max()
        median_interval = intervals_ms.median()
        
        # Calculate jitter (deviation from mean)
        jitter = intervals_ms - mean_interval
        max_jitter = jitter.abs().max()
        jitter_std = jitter.std()
        
        # Expected sample rate based on mean interval
        expected_rate = 1000.0 / mean_interval if mean_interval > 0 else 0
        
        print(f"Total samples: {len(df)}")
        print(f"First timestamp: {start_time} ms")
        print(f"Last timestamp: {df['timestamp_ms'].iloc[-1]} ms")
        print(f"Total duration: {df['time_relative'].iloc[-1]:.3f} s")
        print(f"\nInterval Statistics (ms):")
        print(f"  Mean:   {mean_interval:.3f} ms")
        print(f"  Median: {median_interval:.3f} ms")
        print(f"  Std:    {std_interval:.3f} ms")
        print(f"  Min:    {min_interval:.3f} ms")
        print(f"  Max:    {max_interval:.3f} ms")
        print(f"  Range:  {max_interval - min_interval:.3f} ms")
        print(f"\nJitter Analysis:")
        print(f"  Max deviation from mean: ±{max_jitter:.3f} ms")
        print(f"  Jitter std dev:         {jitter_std:.3f} ms")
        print(f"  Coefficient of variation: {(std_interval/mean_interval*100):.2f}%")
        print(f"\nDerived Metrics:")
        print(f"  Expected sample rate: {expected_rate:.2f} Hz")
        print(f"  Actual sample rate:   {len(df) / df['time_relative'].iloc[-1]:.2f} Hz")
        
        # Check for missing samples (gaps larger than 2x mean interval)
        large_gaps = intervals_ms[intervals_ms > 2 * mean_interval]
        if len(large_gaps) > 0:
            print(f"\nWarning: Found {len(large_gaps)} potential missing samples")
            print(f"   (intervals > 2x mean: {large_gaps.min():.3f} - {large_gaps.max():.3f} ms)")
        
        # Check for duplicate timestamps
        duplicate_timestamps = intervals_ms[intervals_ms == 0]
        if len(duplicate_timestamps) > 0:
            print(f"\nWarning: Found {len(duplicate_timestamps)} duplicate timestamps")
        
        # Show first few intervals for inspection
        print(f"\nFirst 10 intervals (ms):")
        for i, interval in enumerate(intervals_ms.head(10)):
            print(f"  Sample {i+1}->{i+2}: {interval:.3f} ms")
    else:
        print("Not enough samples for timestamp analysis (need at least 2)")
    
    print("="*60 + "\n")
    
    # Create figure with dark theme
    fig, ax = plt.subplots(figsize=figsize, facecolor='#1e1e1e')
    ax.set_facecolor('#1e1e1e')
    
    # Plot ADC values
    ax.plot(df['time_relative'], df['value_raw'], 
            color='#00d9ff', linewidth=1.5, alpha=0.9, label=f'Channel {channel}')
    
    # Customize plot
    ax.set_xlabel('Time (seconds)', color='#ffffff', fontsize=12, fontweight='bold')
    ax.set_ylabel('ADC Value (raw)', color='#ffffff', fontsize=12, fontweight='bold')
    
    # Set title
    if title:
        ax.set_title(title, color='#ffffff', fontsize=14, fontweight='bold', pad=20)
    else:
        csv_name = Path(csv_file).stem
        ax.set_title(f'ADC Channel {channel} - {csv_name}', 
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
    
    # Add statistics text box
    mean_val = df['value_raw'].mean()
    std_val = df['value_raw'].std()
    min_val = df['value_raw'].min()
    max_val = df['value_raw'].max()
    duration = df['time_relative'].iloc[-1]
    sample_count = len(df)
    sample_rate = sample_count / duration if duration > 0 else 0
    
    stats_text = (f'Samples: {sample_count}\n'
                 f'Duration: {duration:.2f} s\n'
                 f'Rate: {sample_rate:.1f} Hz\n'
                 f'Mean: {mean_val:.1f}\n'
                 f'Std: {std_val:.1f}\n'
                 f'Min: {min_val}\n'
                 f'Max: {max_val}')
    
    # Add text box with statistics
    text_box = ax.text(0.02, 0.98, stats_text,
                      transform=ax.transAxes,
                      fontsize=8,
                      verticalalignment='top',
                      bbox=dict(boxstyle='round', facecolor='#2d2d2d', 
                               edgecolor='#555555', alpha=0.8, pad=1),
                      color='#ffffff',
                      family='monospace')
    
    # Add legend (compact)
    ax.legend(loc='upper right', facecolor='#2d2d2d', 
             edgecolor='#555555', labelcolor='#ffffff', framealpha=0.8,
             fontsize=9, handlelength=1.5, handletextpad=0.5, 
             borderpad=0.5, columnspacing=1.0)
    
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
        description='Visualize ADC channel data from CSV file',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument('csv_file', type=str, help='CSV file to plot')
    parser.add_argument('-s', '--save', type=str, help='Save plot to file instead of displaying')
    parser.add_argument('-t', '--title', type=str, help='Custom plot title')
    parser.add_argument('-w', '--width', type=float, default=12, help='Figure width in inches')
    parser.add_argument('--height', type=float, default=6, help='Figure height in inches')
    
    args = parser.parse_args()
    
    # Validate CSV file exists
    csv_path = Path(args.csv_file)
    if not csv_path.exists():
        print(f"Error: CSV file not found: {args.csv_file}")
        sys.exit(1)
    
    # Create figure size tuple
    figsize = (args.width, args.height)
    
    # Plot the data
    plot_adc_data(args.csv_file, args.save, args.title, figsize)

if __name__ == "__main__":
    main()

