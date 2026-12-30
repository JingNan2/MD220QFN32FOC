# -*- coding: utf-8 -*-
"""Direct SWD read/write CLI (no web server needed).
Usage:
  py swd_cli.py read name1 name2 ...
  py swd_cli.py write name1=val1 name2=val2 ...
  py swd_cli.py watch names_csv duration_s [period_s]
"""
import os
import struct
import sys
import time

from axf_symbols import parse_dwarf_symbols
from jlink_io import JLinkLowLevel

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_AXf = os.path.abspath(os.path.join(HERE, "..", "..", "MDK-ARM", "Objects", "HallFOC_MD220.axf"))


class SwdSession:
    def __init__(self, axf_path=DEFAULT_AXf):
        self.syms = parse_dwarf_symbols(axf_path)
        self.jl = JLinkLowLevel()
        self.jl.open()

    def close(self):
        self.jl.close()

    def read_one(self, name):
        s = self.syms.get(name)
        if not s:
            raise KeyError("unknown symbol: " + name)
        raw = self.jl.read(s["addr"], s["size"])
        if s.get("float"):
            return struct.unpack("<f" if s["size"] == 4 else "<d", raw)[0]
        return int.from_bytes(raw, "little", signed=s["signed"])

    def write_one(self, name, value):
        s = self.syms.get(name)
        if not s:
            raise KeyError("unknown symbol: " + name)
        if s.get("float"):
            data = struct.pack("<f", float(value))
        else:
            size = s["size"]
            v = int(round(float(value)))
            lo = -(1 << (size * 8 - 1)) if s["signed"] else 0
            hi = (1 << (size * 8 - 1)) - 1 if s["signed"] else (1 << (size * 8)) - 1
            v = max(lo, min(hi, v))
            data = v.to_bytes(size, "little", signed=s["signed"])
        self.jl.write(s["addr"], data)
        return self.read_one(name)

    def read_many(self, names):
        return {n: self.read_one(n) for n in names}


if __name__ == "__main__":
    cmd = sys.argv[1]
    sess = SwdSession()
    try:
        if cmd == "read":
            print(sess.read_many(sys.argv[2:]))
        elif cmd == "write":
            out = {}
            for kv in sys.argv[2:]:
                k, v = kv.split("=", 1)
                out[k] = sess.write_one(k, float(v))
            print(out)
        elif cmd == "watch":
            names = sys.argv[2].split(",")
            dur = float(sys.argv[3])
            period = float(sys.argv[4]) if len(sys.argv) > 4 else 0.2
            t0 = time.time()
            while time.time() - t0 < dur:
                vals = sess.read_many(names)
                vals["_t"] = round(time.time() - t0, 3)
                print(vals, flush=True)
                time.sleep(period)
    finally:
        sess.close()
