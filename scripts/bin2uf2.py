#!/usr/bin/env python3
"""Convert a raw ARM .bin (linked at 0x1000) to a UF2 image."""
import struct
import sys

UF2_MAGIC_START0 = 0x0A324655
UF2_MAGIC_START1 = 0x9E5D5157
UF2_MAGIC_END    = 0x0AB16F30
UF2_FLAG_FAMILY  = 0x00002000

def convert(bin_path, uf2_path, base_addr=0x1000, family_id=0xADA52840):
    with open(bin_path, 'rb') as f:
        data = f.read()
    num_blocks = (len(data) + 255) // 256
    out = bytearray()
    for block_no in range(num_blocks):
        chunk = data[block_no * 256 : (block_no + 1) * 256]
        chunk = chunk.ljust(256, b'\x00')
        hdr = struct.pack(
            '<8I',
            UF2_MAGIC_START0,
            UF2_MAGIC_START1,
            UF2_FLAG_FAMILY,
            base_addr + block_no * 256,
            256,
            block_no,
            num_blocks,
            family_id,
        )
        block = hdr + chunk + b'\x00' * (476 - 256) + struct.pack('<I', UF2_MAGIC_END)
        assert len(block) == 512
        out += block
    with open(uf2_path, 'wb') as f:
        f.write(out)
    print(f"Wrote {uf2_path} ({num_blocks} blocks, base=0x{base_addr:x}, family=0x{family_id:08x})")

if __name__ == '__main__':
    if len(sys.argv) < 3:
        sys.exit("Usage: bin2uf2.py <input.bin> <output.uf2> [base_hex] [family_hex]")
    base = int(sys.argv[3], 16) if len(sys.argv) > 3 else 0x1000
    fam  = int(sys.argv[4], 16) if len(sys.argv) > 4 else 0xADA52840
    convert(sys.argv[1], sys.argv[2], base, fam)
