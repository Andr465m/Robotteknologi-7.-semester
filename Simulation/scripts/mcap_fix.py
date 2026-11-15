#!/usr/bin/env python3
"""Repair a rosbag (MCAP) that was cut off before the recorder closed it
("Malformed MCAP file" in Foxglove). Standard library only, no ROS.

    python3 scripts/mcap_fix.py logs/experiments/<time>          # every *.mcap below the folder
    python3 scripts/mcap_fix.py bag_X_0.mcap

An MCAP file is: magic, records (opcode u8, length u64, content), data end,
summary, footer, magic. A recorder that is killed leaves the records but no
data end, summary and footer, and the last record is often half written. This
keeps every complete record, drops the half-written one (a few seconds of data
at most) and closes the file with a data end record (no CRC), a footer without
summary and the magic. The result is a valid, unindexed MCAP: Foxglove and
other readers read it from start to end. The original is kept as *.mcap.broken.
"""
import os
import struct
import sys

MAGIC = b'\x89MCAP0\r\n'
OP_FOOTER, OP_DATA_END = 0x02, 0x0F
KNOWN = set(range(0x01, 0x10))


def complete_end(path):
    """Byte offset after the last complete record, number of records, and whether
    the file is already closed (has a footer)."""
    size = os.path.getsize(path)
    with open(path, 'rb') as f:
        if f.read(8) != MAGIC:
            raise ValueError('not an MCAP file (no magic)')
        pos, count = 8, 0
        while pos + 9 <= size:
            f.seek(pos)
            opcode, length = struct.unpack('<BQ', f.read(9))
            if opcode not in KNOWN or pos + 9 + length > size:
                break                              # half-written (or garbage) record
            if opcode == OP_FOOTER:
                return pos, count, True
            pos += 9 + length
            count += 1
        return pos, count, False


def fix(path):
    end, count, closed = complete_end(path)
    if closed:
        print(f'{path}: already complete, nothing to do')
        return
    size = os.path.getsize(path)
    out = path + '.fixing'
    with open(path, 'rb') as src, open(out, 'wb') as dst:
        left = end
        while left:
            block = src.read(min(left, 64 << 20))
            dst.write(block)
            left -= len(block)
        dst.write(struct.pack('<BQI', OP_DATA_END, 4, 0))          # data section CRC 0 = not computed
        dst.write(struct.pack('<BQQQI', OP_FOOTER, 20, 0, 0, 0))    # no summary section
        dst.write(MAGIC)
    # check: the repaired file must parse to its footer
    if complete_end(out)[2] is not True:
        os.remove(out)
        raise RuntimeError(f'{path}: repair did not produce a valid file')
    os.replace(path, path + '.broken')
    os.replace(out, path)
    print(f'{path}: repaired, {count} records kept, {(size - end) / 1e6:.1f} MB of a half-written '
          f'record dropped (original: {os.path.basename(path)}.broken)')


def main():
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    target = sys.argv[1]
    paths = [target] if os.path.isfile(target) else sorted(
        os.path.join(d, n) for d, _, names in os.walk(target) for n in names if n.endswith('.mcap'))
    if not paths:
        raise SystemExit(f'no .mcap files in {target}')
    for p in paths:
        fix(p)


if __name__ == '__main__':
    main()
