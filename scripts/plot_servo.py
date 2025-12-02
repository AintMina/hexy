#!/usr/bin/env python3
"""
Servo Data Visualizer
Plots servo commanded and feedback angles from CSV file with dark mode theme

Usage:
    python plot_servo.py <csv_file> [options]
    
    Options:
        -s, --save FIGURE    Save plot to file instead of displaying
        -t, --title TITLE    Custom plot title
        -w, --width WIDTH    Figure width in inches (default: 14)
        -h, --height HEIGHT  Figure height in inches (default: 8)
        -c, --channels LIST  Comma-separated list of channels to plot (0-17, default: all)
        -e, --error          Plot error (commanded - feedback) instead of angles
        -v, --verbose        Show detailed data flow analysis
        --no-commanded        Don't plot commanded angle
        --no-feedback        Don't plot feedback angles
"""

import matplotlib.pyplot as plt
import pandas as pd
import numpy as np
import argparse
import sys
from pathlib import Path

# Set dark theme style
plt.style.use('dark_background')

def plot_servo_data(csv_file, save_path=None, title=None, figsize=(14, 8), 
                   channels=None, plot_error=False, plot_commanded=True, plot_feedback=True,
                   verbose=False):
    """
    Plot servo data from CSV file
    
    Args:
        csv_file: Path to CSV file
        save_path: Optional path to save figure (if None, displays interactively)
        title: Optional custom title
        figsize: Figure size tuple (width, height) in inches
        channels: List of channel numbers to plot (None = all)
        plot_error: If True, plot error (commanded - feedback) instead of angles
        plot_commanded: If True, plot commanded angle
        plot_feedback: If True, plot feedback angles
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
    
    # Validate required columns (support both old timestamp_ms and new sample_number)
    if 'sample_number' in df.columns:
        time_col = 'sample_number'
    elif 'timestamp_ms' in df.columns:
        time_col = 'timestamp_ms'
    else:
        print("Error: Missing required column: 'sample_number' or 'timestamp_ms'")
        sys.exit(1)
    
    required_cols = ['commanded_angle']
    missing_cols = [col for col in required_cols if col not in df.columns]
    if missing_cols:
        print(f"Error: Missing required columns: {missing_cols}")
        sys.exit(1)
    
    # Check for feedback columns
    feedback_cols = [col for col in df.columns if col.startswith('feedback_angle_')]
    if not feedback_cols and plot_feedback:
        print("Warning: No feedback angle columns found. Only plotting commanded angle.")
        plot_feedback = False
    
    # Parse channel numbers from feedback columns
    available_channels = []
    for col in feedback_cols:
        try:
            channel_num = int(col.replace('feedback_angle_', ''))
            available_channels.append(channel_num)
        except ValueError:
            continue
    
    available_channels.sort()
    
    # Filter channels if specified
    if channels is not None:
        channels = [int(c) for c in channels]
        available_channels = [c for c in available_channels if c in channels]
        if not available_channels:
            print(f"Error: None of the specified channels are available")
            print(f"Available channels: {available_channels}")
            sys.exit(1)
    
    # Convert to relative time
    if time_col == 'sample_number':
        # Sample number is already a counter, use it directly as time index
        df['time_relative'] = df[time_col] * 0.1  # Assume ~100ms per sample (adjust if needed)
    else:
        # Convert timestamp from milliseconds to relative time in seconds
        start_time = df[time_col].iloc[0]
        df['time_relative'] = (df[time_col] - start_time) / 1000.0
    
    # Remove rows with NaN feedback if plotting feedback
    if plot_feedback:
        # Check which feedback columns have valid data
        valid_feedback = df[feedback_cols].notna().any(axis=1)
        if not valid_feedback.all():
            print(f"Warning: Found {len(df) - valid_feedback.sum()} rows with NaN feedback values")
    
    # Verbose data flow analysis
    if verbose and plot_feedback and plot_commanded and available_channels:
        print("\n" + "="*70)
        print("DATA FLOW ANALYSIS")
        print("="*70)
        
        # Overall statistics
        total_samples = len(df)
        samples_with_feedback = valid_feedback.sum() if plot_feedback else 0
        feedback_coverage = (samples_with_feedback / total_samples * 100) if total_samples > 0 else 0
        
        print(f"\nOverall Data Flow:")
        print(f"  Total samples: {total_samples}")
        print(f"  Samples with feedback: {samples_with_feedback} ({feedback_coverage:.1f}% coverage)")
        print(f"  Samples without feedback: {total_samples - samples_with_feedback}")
        
        # Per-channel analysis
        print(f"\nPer-Channel Analysis:")
        print(f"{'Channel':<10} {'Coverage':<12} {'Correlation':<12} {'RMS Error':<12} {'Max Error':<12} {'Mean Delay':<12}")
        print("-" * 70)
        
        for channel in available_channels:
            col_name = f'feedback_angle_{channel}'
            if col_name not in df.columns:
                continue
            
            # Coverage
            channel_valid = df[col_name].notna()
            channel_coverage = (channel_valid.sum() / total_samples * 100) if total_samples > 0 else 0
            
            # Get valid data for correlation and error analysis
            valid_mask = channel_valid & df['commanded_angle'].notna()
            if valid_mask.sum() < 10:  # Need at least 10 samples for meaningful stats
                print(f"Ch{channel:<8} {channel_coverage:>6.1f}%     {'N/A':<12} {'N/A':<12} {'N/A':<12} {'N/A':<12}")
                continue
            
            cmd_data = df.loc[valid_mask, 'commanded_angle'].values
            fb_data = df.loc[valid_mask, col_name].values
            
            # Correlation
            if len(cmd_data) > 1 and len(fb_data) > 1:
                correlation = np.corrcoef(cmd_data, fb_data)[0, 1]
                if np.isnan(correlation):
                    correlation = 0.0
            else:
                correlation = 0.0
            
            # Error statistics
            error = cmd_data - fb_data
            rms_error = np.sqrt(np.mean(error**2))
            max_error = np.abs(error).max()
            
            # Estimate delay using cross-correlation
            # Simple approach: find the shift that minimizes mean squared error
            estimated_delay_samples = 0
            estimated_delay_ms = 0.0
            
            if len(cmd_data) > 20:  # Need enough samples for delay estimation
                # Try shifts from -10 to +10 samples
                best_shift = 0
                best_mse = np.inf
                max_shift = min(10, len(cmd_data) // 4)
                
                for shift in range(-max_shift, max_shift + 1):
                    if shift == 0:
                        shifted_cmd = cmd_data
                        shifted_fb = fb_data
                    elif shift > 0:
                        if len(cmd_data) > shift:
                            shifted_cmd = cmd_data[:-shift]
                            shifted_fb = fb_data[shift:]
                        else:
                            continue
                    else:  # shift < 0
                        if len(fb_data) > abs(shift):
                            shifted_cmd = cmd_data[abs(shift):]
                            shifted_fb = fb_data[:-abs(shift)] if abs(shift) > 0 else fb_data
                        else:
                            continue
                    
                    if len(shifted_cmd) != len(shifted_fb) or len(shifted_cmd) < 5:
                        continue
                    
                    mse = np.mean((shifted_cmd - shifted_fb)**2)
                    if mse < best_mse:
                        best_mse = mse
                        best_shift = shift
                
                # best_shift > 0 means feedback needs to be shifted forward (delayed) to match command
                # best_shift < 0 means feedback needs to be shifted backward (advanced) to match command
                # So estimated_delay_samples = best_shift (positive means feedback is delayed)
                estimated_delay_samples = best_shift
                
                # Convert to milliseconds
                if time_col == 'sample_number':
                    # Estimate based on typical sample rate
                    estimated_delay_ms = estimated_delay_samples * 100.0  # Assuming ~100ms per sample
                else:
                    # Use actual time differences - calculate average time per sample
                    time_data = df.loc[valid_mask, time_col].values
                    if len(time_data) > 1:
                        avg_time_per_sample = (time_data[-1] - time_data[0]) / (len(time_data) - 1)
                        estimated_delay_ms = estimated_delay_samples * avg_time_per_sample
                    else:
                        estimated_delay_ms = 0.0
            
            print(f"Ch{channel:<8} {channel_coverage:>6.1f}%     {correlation:>10.4f}  {rms_error:>10.4f}  {max_error:>10.4f}  {estimated_delay_ms:>8.1f}ms")
        
        # Summary statistics
        print(f"\nSummary Statistics:")
        all_correlations = []
        all_rms_errors = []
        all_max_errors = []
        all_delays = []
        
        for channel in available_channels:
            col_name = f'feedback_angle_{channel}'
            if col_name not in df.columns:
                continue
            
            valid_mask = df[col_name].notna() & df['commanded_angle'].notna()
            if valid_mask.sum() < 10:
                continue
            
            cmd_data = df.loc[valid_mask, 'commanded_angle'].values
            fb_data = df.loc[valid_mask, col_name].values
            
            if len(cmd_data) > 1 and len(fb_data) > 1:
                corr = np.corrcoef(cmd_data, fb_data)[0, 1]
                if not np.isnan(corr):
                    all_correlations.append(corr)
            
            error = cmd_data - fb_data
            all_rms_errors.append(np.sqrt(np.mean(error**2)))
            all_max_errors.append(np.abs(error).max())
        
        if all_correlations:
            print(f"  Average correlation: {np.mean(all_correlations):.4f} (std: {np.std(all_correlations):.4f})")
        if all_rms_errors:
            print(f"  Average RMS error: {np.mean(all_rms_errors):.4f} rad (std: {np.std(all_rms_errors):.4f})")
        if all_max_errors:
            print(f"  Average max error: {np.mean(all_max_errors):.4f} rad (std: {np.std(all_max_errors):.4f})")
        
        print("="*70 + "\n")
    
    # Create figure with dark theme
    fig, ax = plt.subplots(figsize=figsize, facecolor='#1e1e1e')
    ax.set_facecolor('#1e1e1e')
    
    # Color palette for feedback channels
    colors = plt.cm.tab20(np.linspace(0, 1, 20))
    
    # Plot commanded angle
    if plot_commanded and not plot_error:
        ax.plot(df['time_relative'], df['commanded_angle'], 
                color='#00ff00', linewidth=2.0, alpha=0.9, 
                label='Commanded', linestyle='-', zorder=10)
    
    # Plot feedback angles
    if plot_feedback:
        for i, channel in enumerate(available_channels):
            col_name = f'feedback_angle_{channel}'
            if col_name in df.columns:
                feedback_data = df[col_name]
                valid_mask = feedback_data.notna()
                
                if plot_error:
                    # Plot error (commanded - feedback)
                    if plot_commanded:
                        error = df['commanded_angle'] - feedback_data
                        error_valid = error.notna()
                        ax.plot(df.loc[error_valid, 'time_relative'], 
                               error.loc[error_valid],
                               color=colors[i % len(colors)], 
                               linewidth=1.5, alpha=0.8, 
                               label=f'Error Ch{channel}', linestyle='-')
                else:
                    # Plot feedback angle
                    ax.plot(df.loc[valid_mask, 'time_relative'], 
                           feedback_data.loc[valid_mask],
                           color=colors[i % len(colors)], 
                           linewidth=1.5, alpha=0.8, 
                           label=f'Feedback Ch{channel}', linestyle='-')
    
    # Customize plot
    if plot_error:
        ax.set_ylabel('Angle Error (radians)', color='#ffffff', fontsize=12, fontweight='bold')
        ax.axhline(y=0, color='#666666', linestyle=':', linewidth=1, alpha=0.5)
    else:
        ax.set_ylabel('Angle (radians)', color='#ffffff', fontsize=12, fontweight='bold')
    
    ax.set_xlabel('Time (seconds)', color='#ffffff', fontsize=12, fontweight='bold')
    
    # Set title
    if title:
        ax.set_title(title, color='#ffffff', fontsize=14, fontweight='bold', pad=20)
    else:
        csv_name = Path(csv_file).stem
        plot_type = "Error" if plot_error else "Angles"
        ax.set_title(f'Servo {plot_type} - {csv_name}', 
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
    
    if plot_commanded:
        cmd_mean = df['commanded_angle'].mean()
        cmd_std = df['commanded_angle'].std()
        cmd_min = df['commanded_angle'].min()
        cmd_max = df['commanded_angle'].max()
        stats_lines.extend([
            f'',
            f'Commanded:',
            f'  Mean: {cmd_mean:.3f} rad',
            f'  Std: {cmd_std:.3f} rad',
            f'  Range: [{cmd_min:.3f}, {cmd_max:.3f}] rad',
        ])
    
    if plot_feedback and available_channels:
        # Calculate statistics for feedback channels
        feedback_stats = []
        for channel in available_channels:
            col_name = f'feedback_angle_{channel}'
            if col_name in df.columns:
                feedback_data = df[col_name].dropna()
                if len(feedback_data) > 0:
                    fb_mean = feedback_data.mean()
                    fb_std = feedback_data.std()
                    fb_min = feedback_data.min()
                    fb_max = feedback_data.max()
                    
                    if plot_error and plot_commanded:
                        # Calculate error statistics
                        error = (df['commanded_angle'] - df[col_name]).dropna()
                        if len(error) > 0:
                            err_mean = error.mean()
                            err_std = error.std()
                            err_max = error.abs().max()
                            feedback_stats.append(
                                f'Ch{channel}: err={err_mean:.3f}±{err_std:.3f}, max={err_max:.3f}'
                            )
                    else:
                        feedback_stats.append(
                            f'Ch{channel}: {fb_mean:.3f}±{fb_std:.3f} rad'
                        )
        
        if feedback_stats:
            stats_lines.append('')
            stats_lines.append('Feedback:')
            # Show first few channels in stats box (to avoid overflow)
            max_stats_lines = 5
            for stat in feedback_stats[:max_stats_lines]:
                stats_lines.append(f'  {stat}')
            if len(feedback_stats) > max_stats_lines:
                stats_lines.append(f'  ... ({len(feedback_stats) - max_stats_lines} more)')
    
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
    if len(available_channels) <= 10 or not plot_feedback:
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
        description='Visualize servo commanded and feedback angles from CSV file',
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
    parser.add_argument('-e', '--error', action='store_true',
                       help='Plot error (commanded - feedback) instead of angles')
    parser.add_argument('-v', '--verbose', action='store_true',
                       help='Show detailed data flow analysis')
    parser.add_argument('--no-commanded', action='store_true',
                       help="Don't plot commanded angle")
    parser.add_argument('--no-feedback', action='store_true',
                       help="Don't plot feedback angles")
    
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
    
    # Create figure size tuple
    figsize = (args.width, args.height)
    
    # Plot the data
    plot_servo_data(args.csv_file, args.save, args.title, figsize, 
                   channels, args.error, not args.no_commanded, not args.no_feedback,
                   args.verbose)

if __name__ == "__main__":
    main()

