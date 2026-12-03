"""Cross-check: does the UF2's flash payload match the linker's .bin byte-for-byte?

Extracts the 256-byte payload of each RP2350_ARM_S data block (in block_no
order), concatenates them, and compares the leading len(bin) bytes against
the .bin produced by objcopy. This proves the UF2 carries exactly the
firmware the linker emitted.

Usage: python uf2_verify_bin.py <file.uf2> <file.bin>
"""
import struct
import sys

if len(sys.argv) < 3:
    print(__doc__)
    sys.exit(2)

uf2 = open(sys.argv[1], "rb").read()
binf = open(sys.argv[2], "rb").read()

nblocks = len(uf2) // 512
data_blocks = []
for idx in range(nblocks):
    b = uf2[idx * 512:(idx + 1) * 512]
    (m0, m1, flags, addr, plen, bno, nblk, fam) = struct.unpack_from("<8I", b, 0)
    if fam == 0xE48BFF59:  # RP2350_ARM_S
        data_blocks.append((bno, addr, plen, b))

data_blocks.sort(key=lambda t: t[0])
payload = b"".join(t[3][0x20:0x20 + 256] for t in data_blocks)

print(f"UF2 data payload: {len(payload)} bytes  ({len(data_blocks)} blocks)")
print(f"linker .bin     : {len(binf)} bytes")
print(f"first addr      : 0x{data_blocks[0][1]:08x}")
print(f"last addr       : 0x{data_blocks[-1][1]:08x} + {data_blocks[-1][2]}")

n = min(len(payload), len(binf))
match = payload[:n] == binf[:n]
print(f"first {n} bytes match: {match}")

if not match:
    # find first mismatch
    for i in range(n):
        if payload[i] != binf[i]:
            print(f"  first diff at offset 0x{i:06x}: uf2=0x{payload[i]:02x} bin=0x{binf[i]:02x}")
            break
    sys.exit(1)

# the .bin should be a prefix of the payload (last block zero-padded)
tail_ok = (len(binf) <= len(payload)) and all(x == 0 for x in payload[len(binf):])
print(f".bin is clean prefix (tail zero-padded): {tail_ok}")
sys.exit(0 if (match and tail_ok) else 1)
