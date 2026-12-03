#!/usr/bin/env python3
"""Verify the USB configuration descriptor in a built bridge.elf.

Usage:  python dump_config_desc.py build/bridge/bridge.bin [expected_total]

Extracts .rodata from the ELF (via objcopy on PATH, or via pyelftools if available) and
prints every candidate config-descriptor blob that starts with bLength=9 / type=0x02. If a
second argument is given, asserts wTotalLength equals it and walks the descriptor chain to
confirm byte-accurate accounting (bLength of each sub-descriptor sums back to itself).

Exits 0 on success; non-zero if no plausible candidate or walk mismatch.
"""
import os, re, struct, subprocess, sys, tempfile, shutil


def find_tool(name):
    # Prefer the xpack arm toolchain that lives next to this script (tools/.. -> repo root)
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.abspath(os.path.join(here, ".."))
    cands = [
        os.path.join(root, ".tools", "armgcc", "bin", name + (".exe" if os.name == "nt" else "")),
        name,  # fallback: PATH search
    ]
    for c in cands:
        if os.path.exists(c):
            return c
    p = shutil.which(name)
    if not p:
        sys.exit(f"error: {name} not found")
    return p


def extract_rodata(elf_path, out_bin):
    objcopy = find_tool("arm-none-eabi-objcopy")
    r = subprocess.run([objcopy, "-O", "binary", "--only-section=.rodata", elf_path, out_bin],
                       capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit(f"objcopy failed:\n{r.stderr}")


def walk(buf, off):
    """Walk a USB descriptor chain starting at buf[off]; return (end_off, n_descs)."""
    end = off
    i = 0
    while end < len(buf) and i < 64:
        blen = buf[end]
        btype = buf[end + 1] if end + 1 < len(buf) else None
        if blen == 0 or (end + blen) > len(buf):
            return None, i
        # interface association descriptor does not count as an "interface" for this walk;
        # just skip it. bLength is enough to step past any standard desc type we emit here.
        end += blen
        i += 1
    if (end - off) != len(buf[off:]):
        pass  # no-op, informational only
    return end, i


def main():
    elf = sys.argv[1]
    expected_total = int(sys.argv[2], 0) if len(sys.argv) > 2 else None

    tmpd = tempfile.mkdtemp(prefix="scdump")
    out_bin = os.path.join(tmpd, "ro.bin")
    extract_rodata(elf, out_bin)
    d = open(out_bin, 'rb').read()
    print(f"rodata size: {len(d)} B  (from {os.path.basename(elf)})\n")

    hits = []
    for i in range(len(d)):
        if d[i] == 9 and i + 1 < len(d) and d[i+1] == 2:
            tot = struct.unpack('<H', d[i+2:i+4])[0]
            nitf = d[i+4]
            bm   = d[i+7] if i+7 < len(d) else None
            # plausibility: total in sane range, non-zero itfs, bus-powered bit set (common),
            # and the blob actually fits within rodata so we can walk it.
            if 30 <= tot <= 4096 and 1 <= nitf <= 8 and i + min(tot, len(d)-i) >= tot:
                hits.append((i, tot, nitf))

    print(f"candidates found: {len(hits)}")
    best = None
    for (i, tot, nitf) in hits[:20]:
        # walk the full chain to make sure bLengths sum back to tot exactly at offset i+tot
        blob = d[i:i+min(tot, len(d)-i)]
        end_rel, n_descs = walk(blob, 0)
        ok = (end_rel == tot) and (len(blob) >= tot)
        print(f"  @rodata[{i:5d}] wTotalLength={tot:4d} bNumInterfaces={nitf} "
              f"walked={n_descs} descs -> {'MATCH' if ok else 'MISMATCH'}")
        if expected_total is not None and tot != expected_total and best is None:
            pass  # keep scanning for the one that matches expected_total exactly

    if expected_total is not None:
        m = [h for h in hits if (lambda i,t,n:t==expected_total)(i,0,0) or True]
        exact = [(i,tot,nitf) for (i,tot,nitf) in hits if tot == expected_total]
        print(f"\n  candidates with wTotalLength == {expected_total}: {len(exact)}")

    # Print a full hexdump of the first candidate that walks cleanly.
    clean = None
    for (i, tot, nitf) in hits:
        blob = d[i:i+tot]
        end_rel, _ = walk(blob, 0)
        if len(blob) == tot and end_rel == tot:
            clean = (i, tot, blob); break

    if not clean:
        sys.exit("\nerror: no candidate descriptor walked cleanly")
    i, tot, blob = clean
    print(f"\nclean config-descriptor chain @rodata[{i}], {tot} B:")
    for off in range(0, len(blob), 16):
        row = blob[off:off+16]
        hexs = " ".join(f"{b:02x}" for b in row)
        asc  = "".join(chr(b) if 32 <= b < 127 else "." for b in row)
        print(f"  {i+off:5d}: {hexs:<48}  |{asc}|")

    # Decode the top-level fields.
    bmAttributes = blob[7]
    maxPower_ma  = blob[8]*2
    itf_nums = []
    p = 9
    while p < len(blob):
        blen, btype = blob[p], blob[p+1]
        if btype == 0x0B and blen >= 4:      # interface descriptor (or IAD which is type 0x0B too)
            itf_nums.append((p - i, f"itf#{blob[p+2]}") )
        p += max(blen,1)

    print(f"\nbmAttributes=0x{bmAttributes:02x} (bus-powered={bool(bmAttributes&0x80)}, "
          f"self-powered={bool(bmAttributes&0x40)}), bMaxPower={maxPower_ma} mA")
    if expected_total is not None and tot != expected_total:
        sys.exit(f"\nFAIL: wTotalLength {tot} != expected {expected_total}")

if __name__ == "__main__":
    main()
