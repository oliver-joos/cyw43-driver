#!/usr/bin/env python3
"""Convert CYW43 firmware .h header files to raw binary .bin files.

Usage:
    python3 tools/convert_fw.py <output_dir> <wifi_combined.h> <nvram.h> <bt_firmware.h>

The tool parses existing .h header files (produced by xxd -i) and produces
raw binary .bin files ready for deployment to the filesystem on a board.

Output files:
    wifi_fw.bin  - WiFi firmware (raw binary)
    clm.bin      - CLM blob (raw binary)
    nvram.bin    - NVRAM configuration content (raw bytes)
    bt_fw.bin    - Bluetooth firmware (raw binary)

The C runtime loader expects these as raw binary with no headers or magic bytes.
"""

import argparse
import os
import re
import subprocess
import sys

ARRAY_NAME_REGEX = re.compile(
    r'(?:static\s+)?const.*?\b(\w+)\s*\[\d*\].*?CYW43_RESOURCE_ATTRIBUTE\s*=\s*(.*?)(?=\n(?:static\s+)?const|\Z)',
    re.DOTALL
)

ESCAPES = {'\\': 92, 'n': 10, 't': 9, 'r': 13, '0': 0, '"': 34}


def parse_hex_array(content, name_substring=None):
    """Parse a hex byte array whose name contains the given substring (case-insensitive).

    If name_substring is None, returns the first found array.
    Raises ValueError if no matching array is found.
    """
    for name, block in ARRAY_NAME_REGEX.findall(content):
        if name_substring is None or name_substring.lower() in name.lower():
            if block.strip().startswith('{'):
                return bytes(int(v, 16) for v in re.findall(r'0x([0-9a-fA-F]{2})', block))
    raise ValueError(f"No array found containing '{name_substring}'")


def decode_string_literals(content):
    """Decode C string literals like "str\\x00" into raw bytes."""
    strings = re.findall(r'"([^"]*)"', content)
    result = bytearray()
    for s in strings:
        i = 0
        while i < len(s):
            if s[i] == '\\' and i + 1 < len(s):
                next_char = s[i + 1]
                if next_char == 'x' and i + 3 < len(s):
                    hex_str = s[i + 2:i + 4]
                    try:
                        result.append(int(hex_str, 16))
                        i += 4
                        continue
                    except ValueError:
                        pass
                elif next_char == '\\':
                    result.append(ord('\\'))
                    i += 2
                    continue
                elif next_char == 'n':
                    result.append(ord('\n'))
                    i += 2
                    continue
                elif next_char == 't':
                    result.append(ord('\t'))
                    i += 2
                    continue
                elif next_char == '"':
                    result.append(ord('"'))
                    i += 2
                    continue
                elif next_char == '0':
                    result.append(0)
                    i += 2
                    continue
            result.append(ord(s[i]))
            i += 1
    return bytes(result)


def expand_macros(content):
    """Expand #define macros in content using gcc or manual replacement."""
    # Try gcc preprocessing via stdin
    try:
        proc = subprocess.run(
            ['gcc', '-E', '-P', '-'],
            input=content, capture_output=True, text=True, timeout=30
        )
        if proc.returncode == 0:
            return proc.stdout
    except (FileNotFoundError, subprocess.TimeoutExpired):
        pass

    # Find remaining #define macros
    defines = {}
    for m in re.finditer(r'#define\s+(\w+)\s+(.+?)$', content, re.MULTILINE):
        defines[m.group(1)] = m.group(2).strip()

    # Replace macro names manually (longer first to avoid partial replacements)
    for name, value in sorted(defines.items(), key=lambda x: len(x[0]), reverse=True):
        content = re.sub(r'\b' + re.escape(name) + r'\b', lambda m: value, content)  # pylint: disable=cell-var-from-loop
    return re.sub(r'^#define.*$', '', content, flags=re.MULTILINE)


def parse_nvram(content, name_substring=None):
    """Parse NVRAM file with string literals and optional macro expansion.

    Assumes exactly one array; uses name_substring (case-insensitive) to find it,
    then parses all string literals from that section.
    Raises ValueError if no matching array is found.
    """
    expanded = expand_macros(content)

    names = [n for n, _ in ARRAY_NAME_REGEX.findall(expanded) if name_substring.lower() in n.lower()]
    if not names:
        raise ValueError(f"No array found containing '{name_substring}'")

    return decode_string_literals(expanded[expanded.find(names[0]):])


def convert_firmware(h_path, output_path, parser_func, name_substring):
    """Convert a single .h file to binary using the given parser."""
    with open(h_path, 'r', encoding='utf-8') as f:
        content = f.read()

    data = parser_func(content, name_substring)

    with open(output_path, 'wb') as f:
        f.write(data)

    return os.path.getsize(output_path)


def main():
    """Main entry point for the firmware converter."""
    parser = argparse.ArgumentParser(
        description='Convert CYW43 firmware .h header files to raw binary .bin files.'
    )
    parser.add_argument('output_dir', help='Directory to write .bin output files')
    parser.add_argument('wifi_combined_h', help='WiFi+CLM combined firmware header (.h)')
    parser.add_argument('nvram_h', help='NVRAM configuration header (.h)')
    parser.add_argument('bt_firmware_h', help='Bluetooth firmware header (.h)')

    args = parser.parse_args()

    os.makedirs(args.output_dir, exist_ok=True)

    files = [
        (args.wifi_combined_h, 'wifi_fw.bin', parse_hex_array, '_firmware'),
        (args.wifi_combined_h, 'clm.bin', parse_hex_array, '_clm'),
        (args.nvram_h, 'nvram.bin', parse_nvram, '_nvram'),
        (args.bt_firmware_h, 'bt_fw.bin', parse_hex_array, '_btfw'),
    ]

    print(f'Converting firmware headers to {args.output_dir}/')
    print()

    total = 0
    for h_path, bin_name, parser_func, name_substring in files:
        out_path = os.path.join(args.output_dir, bin_name)
        try:
            size = convert_firmware(h_path, out_path, parser_func, name_substring)
            total += size
            print(f'  {bin_name}: {size} bytes ({size / 1024:.1f} KB)')
        except Exception as e:
            print(f'  ERROR converting {h_path}: {e}', file=sys.stderr)
            sys.exit(1)

    print()
    print(f'Total: {total} bytes ({total / 1024:.1f} KB)')


if __name__ == '__main__':
    main()
