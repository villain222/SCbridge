"""UF2 inspector for the Raspberry Pi Pico-native UF2 format (RP2040/RP2350).

Authoritative layout from pico_sdk src/common/boot_uf2_headers/include/boot/uf2.h:

    struct uf2_block {              // 512 bytes
        uint32_t magic_start0;   // 0x00  0x0A324655
        uint32_t magic_start1;   // 0x04  0x9E5D5157
        uint32_t flags;          // 0x08
        uint32_t target_addr;    // 0x0C  absolute flash address
        uint32_t payload_size;   // 0x10  <= 256
        uint32_t block_no;       // 0x14  index of this block in the file
        uint32_t num_blocks;     // 0x18  total number of data blocks
        uint32_t file_size;      // 0x1C  = family ID
        uint8_t  data[476];      // 0x20  data[0..255] = page payload
        uint32_t magic_end;      // 0x1FC 0x0AB16F30
    };

    flags:
        0x0001 UF2_FLAG_NOT_MAIN_FLASH
        0x1000 UF2_FLAG_FILE_CONTAINER
        0x2000 UF2_FLAG_FAMILY_ID_PRESENT   -> file_size is a family ID
        0x4000 UF2_FLAG_MD5_PRESENT
        0x8000 UF2_FLAG_EXTENSION_FLAGS_PRESENT -> data[256] is an extension

    family IDs (RP2xxx):
        0xE48BFF56 RP2040
        0xE48BFF57 ABSOLUTE   (RP2350-E10 "absolute block" header)
        0xE48BFF58 DATA
        0xE48BFF59 RP2350_ARM_S
        0xE48BFF5A RP2350_RISCV
        0xE48BFF5B RP2350_ARM_NS

    extensions:
        data[256] (u32) == 0x9957E304  UF2_EXTENSION_RP2_IGNORE_BLOCK

NOTE: this is NOT Adafruit's 8-field format (magic1 0x9E57A16A), and the
payload starts at 0x20. The 476-byte data region is NOT required to be zero
after the 256-byte payload: byte 256 may carry an extension and the reserved
region 260..475 is expected to be zero.

Usage: python uf2_inspect.py <file.uf2>
"""
import struct
import sys

MAGIC_START0 = 0x0A324655
MAGIC_START1 = 0x9E5D5157
MAGIC_END = 0x0AB16F30

FLAG_NOT_MAIN_FLASH = 0x0001
FLAG_FILE_CONTAINER = 0x1000
FLAG_FAMILY_ID = 0x2000
FLAG_MD5 = 0x4000
FLAG_EXT = 0x8000

FAMILIES = {
    0xE48BFF56: "RP2040",
    0xE48BFF57: "ABSOLUTE",
    0xE48BFF58: "DATA",
    0xE48BFF59: "RP2350_ARM_S",
    0xE48BFF5A: "RP2350_RISCV",
    0xE48BFF5B: "RP2350_ARM_NS",
}
ABS_FAMILY_ID = 0xE48BFF57
EXT_IGNORE_BLOCK = 0x9957E304

HDR = struct.Struct("<8I")
BLOCK = 512


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    path = sys.argv[1]
    with open(path, "rb") as f:
        data = f.read()
    if len(data) % BLOCK != 0:
        print(f"NOT a multiple of 512: {len(data)} bytes")
        return 1
    nblocks = len(data) // BLOCK
    print(f"file: {len(data)} bytes, {nblocks} blocks of 512")

    bad = 0
    data_blocks = []  # (target_addr, payload_size, block_no)
    abs_blocks = 0
    families = set()

    for idx in range(nblocks):
        b = data[idx * BLOCK:(idx + 1) * BLOCK]
        (m0, m1, flags, addr, plen, bno, nblk, fam) = HDR.unpack_from(b, 0)
        magic_end = struct.unpack_from("<I", b, 0x1FC)[0]

        problems = []
        if m0 != MAGIC_START0:
            problems.append(f"magic_start0=0x{m0:08x}")
        if m1 != MAGIC_START1:
            problems.append(f"magic_start1=0x{m1:08x}")
        if magic_end != MAGIC_END:
            problems.append(f"magic_end=0x{magic_end:08x}")
        if plen > 256:
            problems.append(f"payload_size={plen} > 256")

        # extension byte (only meaningful if the ext flag is set)
        ext = struct.unpack_from("<I", b, 0x20 + 256)[0]
        if (flags & FLAG_EXT) and ext != EXT_IGNORE_BLOCK:
            problems.append(f"ext=0x{ext:08x} (expected 0x9957e304)")

        # reserved region after the (optional) extension must be zero:
        # data[260..475] = offsets 0x20+260 .. 0x1FB
        reserved = b[0x20 + 260:0x1FC]
        if any(reserved):
            problems.append(f"reserved region non-zero ({sum(reserved)} bytes)")

        is_abs = (fam == ABS_FAMILY_ID) and (flags & FLAG_EXT)
        if is_abs:
            abs_blocks += 1
        elif (flags & FLAG_FAMILY_ID):
            families.add(fam)
            if plen:
                data_blocks.append((addr, plen, bno))

        if problems:
            bad += 1
            print(f"block[{idx:3d}]: PROBLEM: {', '.join(problems)}")
        elif idx < 3 or idx >= nblocks - 1:
            fam_name = FAMILIES.get(fam, f"0x{fam:08x}")
            print(
                f"block[{idx:3d}]: addr=0x{addr:08x} plen={plen} "
                f"bno={bno} nblk={nblk} family={fam_name} "
                f"{'ABS/IGNORE' if is_abs else 'data'}"
            )

    # validate the data-block flash span (contiguity + coverage)
    if data_blocks:
        data_blocks.sort(key=lambda t: t[0])
        covered = 0
        span_ok = True
        prev_end = None
        for a, p, _b in data_blocks:
            if prev_end is not None and a != prev_end:
                span_ok = False
                print(f"  GAP: expected next block at 0x{prev_end:08x}, found 0x{a:08x}")
            covered += p
            prev_end = a + p
        fam_names = ",".join(FAMILIES.get(f, f"0x{f:08x}") for f in sorted(families))
        print(
            f"data blocks: {len(data_blocks)}  abs/ignore: {abs_blocks}  "
            f"families: {fam_names}"
        )
        print(
            f"flash span: 0x{data_blocks[0][0]:08x}..0x{prev_end:08x} "
            f"contiguous={span_ok} covered={covered} bytes"
        )

    print(f"blocks with problems: {bad}/{nblocks}")
    return 0 if bad == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
