#!/usr/bin/env python3
"""Compare two audit streams, including step zero and the requested last step."""

import argparse
import gzip
import io
import struct

HEADER = struct.Struct("<4sQQ")  # domain, completed step, payload bytes
DOMAINS = b"CALL BANK EVNT NEWS BLST MOVE PART BOND WORK SKY_ CELL SAVE".split()


def domains(step):
    yield b"PWA1"
    if step == 0:
        yield b"MATL"
    yield from DOMAINS


def read(stream, size, where):
    data = stream.read(size)
    if len(data) != size:
        raise ValueError(f"{where} truncated, got {len(data)} of {size} bytes")
    return data


def length(stream, step, domain, where):
    tag, number, size = HEADER.unpack(read(stream, HEADER.size, where))
    if (number, tag) != (step, domain):
        raise ValueError(f"{where} found step {number} {tag!r}")
    if (not size and tag != b"CALL") or (tag == b"BANK" and size != 4):
        raise ValueError(f"{where} invalid length {size}")
    return size


def compare(a, b, steps):
    for step in range(steps + 1):
        for tag in domains(step):
            where = f"step {step} {tag.decode()}"
            size = length(a, step, tag, where + " baseline")
            other = length(b, step, tag, where + " candidate")
            if size != other:
                raise ValueError(f"{where} lengths {size} and {other}")
            for start in range(0, size, 1 << 20):
                count = min(size - start, 1 << 20)
                x, y = read(a, count, where + " baseline"), read(b, count, where + " candidate")
                if x != y:
                    k = next(i for i, (u, v) in enumerate(zip(x, y)) if u != v)
                    raise ValueError(f"{where} byte {start + k} differs, {x[k]:02x} vs {y[k]:02x}")
    if a.read(1) or b.read(1):
        raise ValueError(f"extra bytes after step {steps}")


def self_test():
    # Synthetic payloads exercise framing and byte equality independently of the writer.
    # MOVE is a vector count, id, position, quaternion, velocity and spin, all little endian.
    motion = bytearray(struct.pack("<QI13f", 1, 8, *([0.] * 6 + [1.] + [0.] * 6)))
    changed = motion.copy()
    changed[8 + 4 + 7 * 4] ^= 1
    # Two fronts on opposite sides of a 32 m tile edge, in visit_blast_queue order.
    fronts = [struct.pack("<I6f", 1, x, 2., 3., 50., 1., 49.) for x in (31.9, 32.1)]
    queue = struct.pack("<QQ", 0, 14) + b"".join(fronts)
    missing = struct.pack("<QQ", 0, 7) + fronts[0]

    def frame(step, **changes):
        row = dict(CALL=b"take give", BANK=bytes(4), EVNT=b"snap thud", MOVE=motion, BLST=queue)
        row.update(changes)
        frame = bytearray()
        for tag in domains(step):
            data = row.get(tag.decode(), b"x")
            frame.extend(HEADER.pack(tag, step, len(data)))
            frame.extend(data)
        return frame

    a, b, c = map(frame, range(3))
    full = a + b + c
    compare(io.BytesIO(full), io.BytesIO(full), 2)
    bad = [a + b, a + c, a + b + b + c, full[:-1], full + c, a + c + b]
    for change in [dict(CALL=b"give"), dict(CALL=b"give take"), dict(EVNT=b"thud snap"),
                   dict(MOVE=changed), dict(BLST=missing), dict(BANK=struct.pack("<f", -0.))]:
        bad.append(a + frame(1, **change) + c)
    for left, right in [(full, item) for item in bad] + [(a + b, a + b)]:
        try:
            compare(io.BytesIO(left), io.BytesIO(right), 2)
        except ValueError:
            continue
        raise AssertionError("accepted a damaged stream")
    print(f"Accepted the control, rejected {len(bad) + 1} damaged streams.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--steps", type=int, help="last expected step, independent of both files")
    parser.add_argument("files", nargs="*", help="baseline and candidate, raw or .gz")
    args = parser.parse_args()
    if args.self_test:
        self_test()
        if not args.files:
            return
    if len(args.files) != 2 or args.steps is None or args.steps < 0:
        parser.error("supply --steps N and two files")

    def opened(path):
        return (gzip.open if path.endswith(".gz") else open)(path, "rb")

    try:
        with opened(args.files[0]) as a, opened(args.files[1]) as b:
            compare(a, b, args.steps)
    except (ValueError, EOFError, OSError) as error:
        parser.exit(1, f"{error}\n")
    print(f"All recorded bytes match for steps 0 through {args.steps}.")


if __name__ == "__main__":
    main()
