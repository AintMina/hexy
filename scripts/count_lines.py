#!/usr/bin/env python3
"""
Count lines of code in .c, .h, and .py files in the project.
"""

import os
from pathlib import Path
from collections import defaultdict

def count_lines_in_file(file_path):
    """Count lines in a file."""
    try:
        with open(file_path, 'r', encoding='utf-8', errors='ignore') as f:
            return len(f.readlines())
    except Exception as e:
        print(f"Error reading {file_path}: {e}")
        return 0

def find_and_count_files(root_dir, extensions):
    """Find all files with given extensions and count their lines."""
    root_path = Path(root_dir)
    file_counts = defaultdict(int)
    file_list = defaultdict(list)
    
    # Walk through directory tree
    for ext in extensions:
        pattern = f"**/*{ext}"
        for file_path in root_path.glob(pattern):
            # Skip files in build directory and other common ignore patterns
            if 'build' in file_path.parts or '.git' in file_path.parts:
                continue
            
            lines = count_lines_in_file(file_path)
            file_counts[ext] += lines
            file_list[ext].append((file_path, lines))
    
    return file_counts, file_list

def main():
    # Get project root (parent of scripts directory)
    script_dir = Path(__file__).parent
    project_root = script_dir.parent
    
    # File extensions to count
    extensions = ['.c', '.h', '.py']
    
    print(f"Counting lines of code in {project_root}")
    print("=" * 60)
    
    file_counts, file_list = find_and_count_files(project_root, extensions)
    
    total_lines = 0
    
    # Print results by file type
    for ext in extensions:
        count = file_counts[ext]
        total_lines += count
        file_count = len(file_list[ext])
        print(f"\n{ext.upper()} files:")
        print(f"  Files: {file_count}")
        print(f"  Lines: {count:,}")
        
        # Optionally list individual files (uncomment if needed)
        # for file_path, lines in sorted(file_list[ext]):
        #     rel_path = file_path.relative_to(project_root)
        #     print(f"    {rel_path}: {lines:,} lines")
    
    print("\n" + "=" * 60)
    print(f"TOTAL LINES: {total_lines:,}")
    print("=" * 60)

if __name__ == "__main__":
    main()

