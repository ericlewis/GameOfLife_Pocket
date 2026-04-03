#!/usr/bin/env python3
import sys
REVERSE_TABLE = bytes(int(f'{b:08b}'[::-1], 2) for b in range(256))
def main():
    with open(sys.argv[1], 'rb') as f: data = f.read()
    with open(sys.argv[2], 'wb') as f: f.write(data.translate(REVERSE_TABLE))
    print(f"Reversed {len(data)} bytes")
if __name__ == '__main__': main()
