#!/usr/bin/env python3
"""
Header Parser Utility
Parses C header files to extract constants and enum values for use in Python test scripts
"""

import re
import os
from pathlib import Path


def parse_define(line):
    """Parse a #define directive and return (name, value) or None"""
    # Match: #define NAME value or #define NAME 0xvalue
    match = re.match(r'#define\s+(\w+)\s+(0x[0-9a-fA-F]+|\d+)', line)
    if match:
        name = match.group(1)
        value_str = match.group(2)
        # Convert hex or decimal to int
        if value_str.startswith('0x'):
            value = int(value_str, 16)
        else:
            value = int(value_str)
        return name, value
    return None


def parse_enum(lines, start_idx):
    """
    Parse an enum definition starting at start_idx
    Returns: (enum_dict, next_idx) where enum_dict maps names to values
    """
    enum_dict = {}
    idx = start_idx
    enum_value = 0
    
    # Find the opening brace
    while idx < len(lines):
        if '{' in lines[idx]:
            idx += 1
            break
        idx += 1
    
    # Parse enum entries
    in_block_comment = False
    while idx < len(lines):
        line = lines[idx].strip()
        
        # Check for closing brace
        if '}' in line:
            # Remove closing brace and anything after it
            line = line.split('}')[0].strip()
            if not line:
                break
        
        # Handle block comments
        if '/*' in line:
            in_block_comment = True
            # Check if comment ends on same line
            if '*/' in line:
                in_block_comment = False
                # Remove comment part
                line = re.sub(r'/\*.*?\*/', '', line).strip()
            else:
                # Comment continues, skip this line
                idx += 1
                continue
        elif in_block_comment:
            # Still in block comment
            if '*/' in line:
                in_block_comment = False
            idx += 1
            continue
        
        # Skip empty lines and line comments
        if not line or line.startswith('//'):
            idx += 1
            continue
        
        # Remove inline comments (both // and /* */)
        line = re.sub(r'//.*$', '', line)
        line = re.sub(r'/\*.*?\*/', '', line)
        line = line.strip()
        
        if not line:
            idx += 1
            continue
        
        # Parse enum entry: NAME or NAME = VALUE or NAME,
        match = re.match(r'(\w+)(?:\s*=\s*(\d+))?\s*,?', line)
        if match:
            name = match.group(1)
            if match.group(2):
                enum_value = int(match.group(2))
            enum_dict[name] = enum_value
            enum_value += 1
        
        idx += 1
    
    return enum_dict, idx + 1


def parse_header_file(header_path):
    """
    Parse a C header file and extract constants and enums
    
    Returns:
        dict: Dictionary with 'defines' and 'enums' keys
    """
    defines = {}
    enums = {}
    
    with open(header_path, 'r') as f:
        lines = f.readlines()
    
    idx = 0
    while idx < len(lines):
        line = lines[idx].strip()
        
        # Parse #define directives
        if line.startswith('#define'):
            result = parse_define(line)
            if result:
                name, value = result
                defines[name] = value
        
        # Parse enum definitions
        elif line.startswith('enum'):
            # Extract enum name
            enum_match = re.match(r'enum\s+(\w+)\s*', line)
            enum_name = enum_match.group(1) if enum_match else None
            
            enum_dict, next_idx = parse_enum(lines, idx)
            if enum_dict:
                if enum_name:
                    enums[enum_name] = enum_dict
                else:
                    # Anonymous enum, merge into defines
                    defines.update(enum_dict)
            idx = next_idx - 1  # -1 because loop will increment
        
        idx += 1
    
    return {'defines': defines, 'enums': enums}


def get_message_constants(project_root=None):
    """
    Parse command_message.h and return a dictionary of constants
    
    Args:
        project_root: Path to project root (default: auto-detect from this file)
    
    Returns:
        dict: Dictionary with PREFIX, ID, commands enum, and modes enum
    """
    if project_root is None:
        # Auto-detect project root (parent of tests/ directory)
        project_root = Path(__file__).parent.parent
    
    header_path = project_root / 'include' / 'command_message.h'
    
    if not header_path.exists():
        raise FileNotFoundError(f"Header file not found: {header_path}")
    
    parsed = parse_header_file(header_path)
    
    # Extract the values we need
    result = {
        'PREFIX': parsed['defines'].get('PREFIX', 0x69),
        'ID': parsed['defines'].get('ID', 0x00),
    }
    
    # Extract commands enum
    if 'commands_e' in parsed['enums']:
        result['commands'] = parsed['enums']['commands_e']
    else:
        # Fallback if enum parsing failed
        result['commands'] = {}
    
    # Extract modes enum
    if 'mode_e' in parsed['enums']:
        result['modes'] = parsed['enums']['mode_e']
    else:
        # Fallback if enum parsing failed
        result['modes'] = {}
    
    return result


if __name__ == '__main__':
    # Test the parser
    constants = get_message_constants()
    print("Parsed constants:")
    print(f"  PREFIX: 0x{constants['PREFIX']:02X}")
    print(f"  ID: 0x{constants['ID']:02X}")
    print("\nCommands enum:")
    for name, value in constants['commands'].items():
        print(f"  {name}: {value}")
    print("\nModes enum:")
    for name, value in constants['modes'].items():
        print(f"  {name}: {value}")

