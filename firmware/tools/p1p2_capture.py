#!/usr/bin/env python3
"""Receive the daikin_p1p2 UDP packet stream and append it to daily log files.

    python3 tools/p1p2_capture.py                 # listen on UDP 5140, write ./captures/
    python3 tools/p1p2_capture.py --echo          # also print each line
    python3 tools/p1p2_capture.py --dir ~/p1p2 --port 5140

Each line in captures/YYYY-MM-DD.log is the device's line prefixed with the
receiver's local wall-clock time:

    2026-01-31T14:03:22.123 000123 12345.678 25.104 49-53 OK 40 00 10 01 81 ...
    <wall clock>            seq    t_ms      gap_ms wmin-max status hex...

Lines starting with '#' after the timestamp are comments: periodic counter
snapshots from the device ('# stats ...'), and, from this script, device
reboots and sequence gaps (lost UDP datagrams).

Standard library only; runs on anything with Python 3.8+ (laptop, NAS, HA host).
"""

import argparse
import datetime as dt
import os
import socket
import sys


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", type=int, default=5140)
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--dir", default="captures")
    ap.add_argument("--echo", action="store_true", help="also print lines to stdout")
    args = ap.parse_args()

    os.makedirs(args.dir, exist_ok=True)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((args.bind, args.port))
    print(f"listening on udp/{args.port}, writing to {os.path.abspath(args.dir)}/", file=sys.stderr)

    cur_day = None
    out = None
    last_seq = {}  # per source IP

    def write(ts: dt.datetime, text: str) -> None:
        nonlocal cur_day, out
        day = ts.date()
        if day != cur_day:
            if out:
                out.close()
            out = open(os.path.join(args.dir, f"{day.isoformat()}.log"), "a", buffering=1)
            cur_day = day
        line = f"{ts.isoformat(timespec='milliseconds')} {text}"
        out.write(line + "\n")
        if args.echo:
            print(line)

    try:
        while True:
            data, (src, _) = sock.recvfrom(2048)
            now = dt.datetime.now()
            for text in data.decode("ascii", "replace").splitlines():
                if not text:
                    continue
                if not text.startswith("#"):
                    try:
                        seq = int(text.split(" ", 1)[0])
                    except ValueError:
                        seq = None
                    prev = last_seq.get(src)
                    if seq is not None and prev is not None:
                        if seq < prev:
                            write(now, f"# device {src} restarted (seq {prev} -> {seq})")
                        elif seq > prev + 1:
                            write(now, f"# lost {seq - prev - 1} datagram(s) from {src}")
                    if seq is not None:
                        last_seq[src] = seq
                write(now, text)
    except KeyboardInterrupt:
        pass
    finally:
        if out:
            out.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
