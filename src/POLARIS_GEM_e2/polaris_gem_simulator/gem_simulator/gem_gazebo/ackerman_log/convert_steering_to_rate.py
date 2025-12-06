#!/usr/bin/env python3

"""
Convert Ackermann CSV files from steering angle to steering rate
Reads CSV files with steering angles and outputs new CSV with steering rates

Input columns:
  timestamp, actual_velocity, actual_steering, prev_actual_velocity, prev_actual_steering,
  cmd_velocity, cmd_steering, prev_cmd_velocity, prev_cmd_steering

Output columns:
  timestamp, actual_velocity, actual_steering_rate, prev_actual_velocity, prev_actual_steering_rate,
  cmd_velocity, cmd_steering_rate, prev_cmd_velocity, prev_cmd_steering_rate
"""

import os
import sys
import numpy as np
import pandas as pd
from pathlib import Path


def convert_steering_to_rate(input_file, output_file=None):
    """
    Convert steering angles to steering rates in CSV file
    
    Parameters
    ----------
    input_file : str
        Path to input CSV file with steering angles
    output_file : str, optional
        Path to output CSV file. If None, will append '_rate' to input filename
    """
    # Read CSV file
    print(f"Reading: {input_file}")
    df = pd.read_csv(input_file)
    
    # Check if file has correct columns
    required_cols = ['timestamp', 'actual_velocity', 'actual_steering', 
                     'prev_actual_velocity', 'prev_actual_steering',
                     'cmd_velocity', 'cmd_steering', 
                     'prev_cmd_velocity', 'prev_cmd_steering']
    
    if not all(col in df.columns for col in required_cols):
        print(f"ERROR: Input file missing required columns!")
        print(f"Expected: {required_cols}")
        print(f"Found: {df.columns.tolist()}")
        return False
    
    # Create new dataframe with rate columns
    df_rate = pd.DataFrame()
    df_rate['timestamp'] = df['timestamp']
    df_rate['actual_velocity'] = df['actual_velocity']
    df_rate['prev_actual_velocity'] = df['prev_actual_velocity']
    df_rate['cmd_velocity'] = df['cmd_velocity']
    df_rate['prev_cmd_velocity'] = df['prev_cmd_velocity']
    
    # Calculate actual steering rate
    # steering_rate[i] = (steering[i] - steering[i-1]) / (timestamp[i] - timestamp[i-1])
    actual_steering_rate = np.zeros(len(df))
    prev_actual_steering_rate = np.zeros(len(df))
    cmd_steering_rate = np.zeros(len(df))
    prev_cmd_steering_rate = np.zeros(len(df))
    
    # For first row, rate is 0
    actual_steering_rate[0] = 0.0
    prev_actual_steering_rate[0] = 0.0
    cmd_steering_rate[0] = 0.0
    prev_cmd_steering_rate[0] = 0.0
    
    # Calculate rates for remaining rows
    for i in range(1, len(df)):
        dt = df['timestamp'].iloc[i] - df['timestamp'].iloc[i-1]
        
        if dt > 0.001:  # Avoid division by zero
            # Actual steering rate: change in actual_steering
            actual_steering_rate[i] = (df['actual_steering'].iloc[i] - 
                                       df['actual_steering'].iloc[i-1]) / dt
            
            # Previous actual steering rate: change in prev_actual_steering
            prev_actual_steering_rate[i] = (df['prev_actual_steering'].iloc[i] - 
                                           df['prev_actual_steering'].iloc[i-1]) / dt
            
            # Command steering rate: change in cmd_steering
            cmd_steering_rate[i] = (df['cmd_steering'].iloc[i] - 
                                   df['cmd_steering'].iloc[i-1]) / dt
            
            # Previous command steering rate: change in prev_cmd_steering
            prev_cmd_steering_rate[i] = (df['prev_cmd_steering'].iloc[i] - 
                                        df['prev_cmd_steering'].iloc[i-1]) / dt
        else:
            # If dt is too small, keep previous rate or 0
            actual_steering_rate[i] = actual_steering_rate[i-1] if i > 0 else 0.0
            prev_actual_steering_rate[i] = prev_actual_steering_rate[i-1] if i > 0 else 0.0
            cmd_steering_rate[i] = cmd_steering_rate[i-1] if i > 0 else 0.0
            prev_cmd_steering_rate[i] = prev_cmd_steering_rate[i-1] if i > 0 else 0.0
    
    # Add rate columns to dataframe
    df_rate['actual_steering_rate'] = actual_steering_rate
    df_rate['prev_actual_steering_rate'] = prev_actual_steering_rate
    df_rate['cmd_steering_rate'] = cmd_steering_rate
    df_rate['prev_cmd_steering_rate'] = prev_cmd_steering_rate
    
    # Reorder columns to match expected format
    df_rate = df_rate[['timestamp', 'actual_velocity', 'actual_steering_rate',
                       'prev_actual_velocity', 'prev_actual_steering_rate',
                       'cmd_velocity', 'cmd_steering_rate',
                       'prev_cmd_velocity', 'prev_cmd_steering_rate']]
    
    # Generate output filename if not provided
    if output_file is None:
        input_path = Path(input_file)
        output_file = str(input_path.parent / f"rate_{input_path.name}")
    
    # Save to CSV
    df_rate.to_csv(output_file, index=False)
    print(f"Saved: {output_file}")
    print(f"  Rows: {len(df_rate)}")
    print(f"  Actual steering rate range: [{np.rad2deg(actual_steering_rate.min()):.2f}, {np.rad2deg(actual_steering_rate.max()):.2f}] deg/s")
    print(f"  Command steering rate range: [{np.rad2deg(cmd_steering_rate.min()):.2f}, {np.rad2deg(cmd_steering_rate.max()):.2f}] deg/s")
    
    return True


def convert_directory(directory_path, pattern="*.csv"):
    """
    Convert all CSV files in a directory
    
    Parameters
    ----------
    directory_path : str
        Path to directory containing CSV files
    pattern : str
        Glob pattern for matching CSV files (default: "*.csv")
    """
    directory = Path(directory_path)
    
    if not directory.exists():
        print(f"ERROR: Directory not found: {directory_path}")
        return
    
    # Find all CSV files matching pattern (but exclude those already with 'rate_' prefix)
    csv_files = [f for f in directory.glob(pattern) if not f.name.startswith('rate_')]
    
    if not csv_files:
        print(f"No CSV files found in: {directory_path}")
        return
    
    print(f"Found {len(csv_files)} CSV file(s) to convert\n")
    
    success_count = 0
    for csv_file in csv_files:
        print(f"\n{'='*60}")
        if convert_steering_to_rate(str(csv_file)):
            success_count += 1
    
    print(f"\n{'='*60}")
    print(f"Conversion complete: {success_count}/{len(csv_files)} files converted successfully")


def main():
    """Main function"""
    if len(sys.argv) < 2:
        print("Usage:")
        print("  python convert_steering_to_rate.py <input_file.csv>")
        print("  python convert_steering_to_rate.py <directory_path>")
        print("\nExamples:")
        print("  python convert_steering_to_rate.py ackerman_data_manual_2025-12-04.csv")
        print("  python convert_steering_to_rate.py /path/to/ackerman_log/")
        sys.exit(1)
    
    input_path = sys.argv[1]
    
    # Check if input is a file or directory
    path = Path(input_path)
    
    if path.is_file():
        # Convert single file
        convert_steering_to_rate(input_path)
    elif path.is_dir():
        # Convert all CSV files in directory
        convert_directory(input_path)
    else:
        print(f"ERROR: Path not found: {input_path}")
        sys.exit(1)


if __name__ == '__main__':
    main()
