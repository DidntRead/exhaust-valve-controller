#!/usr/bin/env python3
"""Find the CAN bytes/bits that change exactly at your MARKs (e.g. the drive select mode).

Record a candump log with the sniffer firmware (tools/capture.py) like this:
  1. Start in one mode (say Comfort). Wait ~10 s.
  2. Press BOOT (or type a label such as "dynamic" in capture.py), then switch the car to the next mode.
  3. Wait ~10 s. Repeat for every mode, and go round twice if you can (Comfort, Auto, Dynamic,
     Comfort, Auto, Dynamic). Change nothing else while recording.

Each MARK starts a new segment. A good candidate is a group of bits that stays constant inside every
segment but differs between segments, changes at (nearly) every MARK, and gives the same value each
time the same label comes back. Frames within --guard seconds of a MARK are ignored, so it doesn't
matter whether you press BOOT just before or just after switching.

Usage:
  python find_signal.py captures/can-20261214-153000.log
  python find_signal.py log.log --start-label comfort --guard 2 --top 30 --id 3C0 --id 5F0

Only the Python standard library is needed. Works on any candump-format log, including logs from
Linux candump -l; add "# MARK <n> <seconds> [label]" lines yourself if they lack marks.
"""

import argparse
import bisect
import re
import sys
from collections import defaultdict

FRAME_RE = re.compile(r"^\((\d+(?:\.\d+)?)\)\s+\S+\s+([0-9A-Fa-f]{1,8})#([0-9A-Fa-f]*)\s*$")
MARK_RE = re.compile(r"^#\s*MARK\s+(\d+)\s+(\d+(?:\.\d+)?)\s*(.*)$")


def parse_log(path):
    frames = []  # (t, id_str, data_bytes)
    marks = []   # (t, label or None)
    with open(path, encoding="ascii", errors="replace") as f:
        for raw in f:
            line = raw.strip()
            m = FRAME_RE.match(line)
            if m:
                data = m.group(3)
                if len(data) % 2:
                    continue
                cid = m.group(2).upper()
                cid = cid.zfill(3) if len(cid) <= 3 else cid.zfill(8)
                frames.append((float(m.group(1)), cid, bytes.fromhex(data)))
                continue
            m = MARK_RE.match(line)
            if m:
                marks.append((float(m.group(2)), m.group(3).strip() or None))
    frames.sort(key=lambda fr: fr[0])
    marks.sort(key=lambda mk: mk[0])
    return frames, marks


def bit_ranges(mask):
    bits = [b for b in range(8) if mask >> b & 1]
    out, start = [], None
    for i, b in enumerate(bits):
        if start is None:
            start = b
        if i + 1 == len(bits) or bits[i + 1] != b + 1:
            out.append(f"{start}" if start == b else f"{start}-{b}")
            start = None
    return ",".join(out)


def analyze(frames, marks, guard, only_ids, start_label="start"):
    bounds = [t for t, _ in marks]
    nseg = len(bounds) + 1
    labels = [start_label] + [lab if lab else f"mark{i + 1}" for i, (_, lab) in enumerate(marks)]

    # (id, byte) -> per segment [or, and, count]
    acc = defaultdict(lambda: [[0, 0xFF, 0] for _ in range(nseg)])
    seg_frames = [0] * nseg
    for t, cid, data in frames:
        if only_ids and cid.lstrip("0") not in only_ids:
            continue
        seg = bisect.bisect_right(bounds, t)
        if seg < len(bounds) and bounds[seg] - t < guard:
            continue  # just before the next mark
        if seg > 0 and t - bounds[seg - 1] < guard:
            continue  # just after the previous mark
        seg_frames[seg] += 1
        for b, v in enumerate(data):
            s = acc[(cid, b)][seg]
            s[0] |= v
            s[1] &= v
            s[2] += 1

    results = []
    for (cid, b), segs in acc.items():
        present = [s for s in segs if s[2] > 0]
        if len(present) < nseg:
            continue  # ID missing from a segment: can't compare
        stable = 0xFF
        for s_or, s_and, _ in segs:
            stable &= ~(s_or ^ s_and) & 0xFF   # bits constant inside this segment
        if not stable:
            continue
        values = [s_and & stable for _, s_and, _ in segs]
        diff = 0
        for v in values[1:]:
            diff |= v ^ values[0]
        if not diff:
            continue
        values = [v & diff for v in values]
        changes = sum(1 for i in range(1, nseg) if values[i] != values[i - 1])

        by_label = defaultdict(set)
        for lab, v in zip(labels, values):
            by_label[lab].add(v)
        repeated = [lab for lab in by_label if labels.count(lab) > 1]
        consistent = all(len(by_label[lab]) == 1 for lab in repeated) if repeated else None
        distinct = len({next(iter(vs)) for vs in by_label.values() if len(vs) == 1})

        results.append({
            "id": cid, "byte": b, "mask": diff, "values": values, "changes": changes,
            "consistent": consistent, "distinct": distinct,
        })

    def rank(r):
        return (
            r["changes"],
            1 if r["consistent"] else 0 if r["consistent"] is None else -1,
            r["distinct"],
            -bin(r["mask"]).count("1"),
        )

    results.sort(key=rank, reverse=True)
    return labels, seg_frames, results


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("log", help="candump-format log with # MARK lines")
    ap.add_argument("--guard", type=float, default=3.0,
                    help="ignore frames this many seconds before and after each MARK (default 3)")
    ap.add_argument("--top", type=int, default=20, help="number of candidates to show (default 20)")
    ap.add_argument("--start-label", default="start", metavar="LABEL",
                    help="name of the mode before the first MARK, e.g. comfort (enables the same-label check)")
    ap.add_argument("--id", action="append", default=[], metavar="HEX",
                    help="only look at this CAN ID (repeatable)")
    args = ap.parse_args()

    frames, marks = parse_log(args.log)
    if not frames:
        sys.exit("no candump frames found in the log")
    if not marks:
        sys.exit("no '# MARK' lines found: press BOOT (or type a label in capture.py) at each change")

    only_ids = {i.upper().lstrip("0") or "0" for i in args.id}
    labels, seg_frames, results = analyze(frames, marks, args.guard, only_ids, args.start_label)

    t0, t1 = frames[0][0], frames[-1][0]
    print(f"{len(frames)} frames, {len({f[1] for f in frames})} IDs, {t1 - t0:.1f} s, {len(marks)} marks")
    bounds = [t0] + [t for t, _ in marks] + [t1]
    for i, lab in enumerate(labels):
        dur = bounds[i + 1] - bounds[i]
        warn = "  <- shorter than 2x guard, mostly ignored" if dur < 2 * args.guard + 1 else ""
        print(f"  segment {i}: {lab:<14} {dur:6.1f} s  {seg_frames[i]:7d} frames used{warn}")
    print()

    if not results:
        print("No bits change only at the marks. Try a smaller --guard, longer segments, or check that the")
        print("change you made is visible on this bus (it may be on another CAN bus behind the gateway).")
        return

    nmarks = len(marks)
    print(f"Top candidates (bits constant within each segment, different between segments):")
    print(f"{'ID':>8} byte  bits  {'mask':>4}  changes  same-label  values per segment")
    for r in results[: args.top]:
        cons = {True: "yes", False: "NO", None: "-"}[r["consistent"]]
        vals = " | ".join(f"{v:02X}" for v in r["values"])
        print(f"{r['id']:>8}  b{r['byte']}  {bit_ranges(r['mask']):>5}  0x{r['mask']:02X}  {r['changes']:>3}/{nmarks:<3}"
              f"  {cons:^10}  {vals}")
    print()
    print("Best signals change at every mark and show 'yes' when a mode repeats. Confirm a candidate live with")
    print("the firmware: 'only <ID>' in candump mode, while you switch modes again.")


if __name__ == "__main__":
    main()
