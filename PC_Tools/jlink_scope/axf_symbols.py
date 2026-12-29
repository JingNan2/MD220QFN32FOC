# -*- coding: utf-8 -*-
"""Extract variable symbols (address, size, signedness, struct member offsets)
from a Keil .axf ELF file's DWARF info via ARMCC `fromelf -g`.

Read-only host-side parsing; target firmware is never modified.
"""
import os
import re
import shutil
import subprocess
import tempfile

DEFAULT_FROMELF = r"D:\Soft\Keil\Keil_v5\ARM\ARMCC\bin\fromelf.exe"

RE_DIE = re.compile(r"^\s*([0-9a-fA-F]+):\s+(\d+)\s+=\s+0x[0-9a-fA-F]+\s+\((DW_TAG_\w+)\)")
RE_NULL = re.compile(r"^\s*([0-9a-fA-F]+):\s+(0)\s+null")
RE_ATTR = re.compile(r"^\s+[0-9a-fA-F]+:\s+(DW_AT_\w+)\s+(.*)$")


def find_fromelf():
    env_p = os.environ.get("FROMELF_EXE")
    if env_p and os.path.isfile(env_p):
        return env_p
    on_path = shutil.which("fromelf.exe") or shutil.which("fromelf")
    if on_path and os.path.isfile(on_path):
        return on_path
    if os.path.isfile(DEFAULT_FROMELF):
        return DEFAULT_FROMELF
    for base in (r"D:\Soft\Keil", r"C:\Keil_v5", r"D:\Keil_v5",
                 r"C:\Program Files (x86)\Keil", r"C:\Program Files\Arm\Keil"):
        for root, _dirs, files in os.walk(base) if os.path.isdir(base) else []:
            if "fromelf.exe" in files:
                return os.path.join(root, "fromelf.exe")
    raise FileNotFoundError("找不到 ARMCC fromelf.exe，请检查 Keil 安装路径或设置环境变量 FROMELF_EXE")


def _to_int(val):
    val = val.strip()
    # take first number token (hex or decimal)
    tok = val.split()[0].rstrip(",")
    return int(tok, 0)


def _parse_member_offset(val):
    m = re.search(r"DW_OP_plus_uconst\s+(0x[0-9a-fA-F]+|\d+)", val)
    if m:
        return int(m.group(1), 0)
    nums = re.findall(r"0x[0-9a-fA-F]+|\d+", val)
    return int(nums[-1], 0) if nums else 0


def parse_dwarf_symbols(axf_path, ram_lo=0x20000000, ram_hi=0x20001000, fromelf=None, include_flash=False):
    """Return dict {symbol_path: {'addr', 'size', 'signed', 'type'}} for scalars in RAM."""
    fromelf = fromelf or find_fromelf()
    fd, tmp = tempfile.mkstemp(suffix=".dwarf.txt")
    os.close(fd)
    try:
        r = subprocess.run([fromelf, "-g", "-o", tmp, axf_path],
                           capture_output=True, text=True, timeout=60)
        if r.returncode != 0 or not os.path.isfile(tmp) or os.path.getsize(tmp) == 0:
            # Fallback: capture stdout directly when writing -o temp file is blocked (e.g. rc=5).
            r2 = subprocess.run([fromelf, "-g", axf_path],
                                capture_output=True, text=True, timeout=60)
            if r2.returncode == 0 and r2.stdout:
                with open(tmp, "w", encoding="utf-8") as fw:
                    fw.write(r2.stdout)
            else:
                detail = "[fromelf=%s, rc=%s/%s, tmp=%s] " % (fromelf, r.returncode, r2.returncode, tmp)
                raise RuntimeError("fromelf -g 失败: " + detail + (r.stderr or r.stdout or "")[:400])
        with open(tmp, encoding="utf-8", errors="ignore") as f:
            lines = f.read().splitlines()
    finally:
        try:
            os.remove(tmp)
        except OSError:
            pass

    dies = {}
    roots = []
    stack = []  # list of [tag_col, die_dict]

    for line in lines:
        mn = RE_NULL.match(line)
        if mn:
            ncol = mn.start(2)
            while stack and stack[-1][0] >= ncol:
                stack.pop()
            continue
        md = RE_DIE.match(line)
        if md:
            off = int(md.group(1), 16)
            tag_col = md.start(2)
            tag = md.group(3)
            node = {"off": off, "tag": tag, "attrs": {}, "children": []}
            while stack and stack[-1][0] >= tag_col:
                stack.pop()
            if stack:
                stack[-1][1]["children"].append(node)
            else:
                roots.append(node)
            stack.append([tag_col, node])
            dies[off] = node
            continue
        ma = RE_ATTR.match(line)
        if ma and stack:
            key, val = ma.group(1), ma.group(2).strip()
            node = stack[-1][1]
            attrs = node["attrs"]
            if key == "DW_AT_name":
                # strip possible trailing comments
                attrs["name"] = val
            elif key == "DW_AT_type":
                hexes = re.findall(r"0x[0-9a-fA-F]+", val)
                if hexes:
                    attrs["type"] = int(hexes[-1], 16)
            elif key == "DW_AT_byte_size":
                try:
                    attrs["byte_size"] = _to_int(val)
                except ValueError:
                    pass
            elif key == "DW_AT_encoding":
                attrs["encoding"] = val.split()[0]
            elif key == "DW_AT_location":
                m = re.search(r"DW_OP_addr\s+(0x[0-9a-fA-F]+)", val)
                if m:
                    attrs["addr"] = int(m.group(1), 16)
            elif key == "DW_AT_data_member_location":
                attrs["member_off"] = _parse_member_offset(val)
            elif key == "DW_AT_upper_bound":
                try:
                    attrs["upper_bound"] = _to_int(val)
                except ValueError:
                    pass

    # Type resolution with memoization. Result: (kind, info)
    # kinds: ('int', size, signed, name), ('float', size, name),
    #        ('struct', members, size, name), ('array', elem, count), ('ptr',), None
    type_cache = {}

    def resolve_type(t_off, depth=0):
        if t_off in type_cache:
            return type_cache[t_off]
        if t_off not in dies or depth > 20:
            return None
        d = dies[t_off]
        tag = d["tag"]
        a = d["attrs"]
        res = None
        if tag in ("DW_TAG_typedef", "DW_TAG_const_type", "DW_TAG_volatile_type", "DW_TAG_restrict_type"):
            inner = resolve_type(a.get("type"), depth + 1)
            if inner and tag == "DW_TAG_typedef" and "name" in a and inner[0] in ("int", "float"):
                res = (inner[0], inner[1], inner[2], a["name"]) if inner[0] == "int" else (inner[0], inner[1], inner[2])
            else:
                res = inner
            if inner and inner[0] == "int" and tag != "DW_TAG_typedef":
                res = inner
            # keep original type name from base when typedef not applied:
            if inner and inner[0] == "int":
                res = (inner[0], inner[1], inner[2], a.get("name", inner[3]))
        elif tag == "DW_TAG_base_type":
            enc = a.get("encoding", "DW_ATE_unsigned")
            size = a.get("byte_size", 4)
            if "float" in enc:
                res = ("float", size, True, a.get("name", "float"))
            else:
                signed = enc in ("DW_ATE_signed", "DW_ATE_signed_char")
                res = ("int", size, signed, a.get("name", "int"))
        elif tag in ("DW_TAG_structure_type", "DW_TAG_union_type"):
            members = []
            for c in d["children"]:
                if c["tag"] == "DW_TAG_member":
                    members.append((c["attrs"].get("name", ""), c["attrs"].get("member_off", 0), c["attrs"].get("type")))
            res = ("struct", members, a.get("byte_size", 0), a.get("name", ""))
        elif tag == "DW_TAG_array_type":
            cnt = 1
            for c in d["children"]:
                if c["tag"] == "DW_TAG_subrange_type":
                    ub = c["attrs"].get("upper_bound")
                    if ub is not None:
                        cnt = ub + 1
                        break
            res = ("array", a.get("type"), cnt)
        elif tag == "DW_TAG_pointer_type":
            res = ("ptr",)
        type_cache[t_off] = res
        return res

    out = {}

    def expand(name, base_addr, t_off, depth):
        if depth > 5 or len(out) > 60000:
            return
        t = resolve_type(t_off)
        if t is None:
            return
        if t[0] == "int":
            out[name] = {"addr": base_addr, "size": t[1], "signed": t[2], "type": t[3]}
        elif t[0] == "float":
            out[name] = {"addr": base_addr, "size": t[1], "signed": True, "type": t[2], "float": True}
        elif t[0] == "struct":
            members = t[1]
            # anonymous union/struct member with empty name: inline its members
            for mname, moff, mtype in members:
                mt = resolve_type(mtype)
                if not mname and mt and mt[0] == "struct":
                    for sub in mt[1]:
                        expand("%s.%s" % (name, sub[0]), base_addr + moff + sub[1], sub[2], depth + 1)
                elif mname:
                    expand("%s.%s" % (name, mname), base_addr + moff, mtype, depth + 1)
        elif t[0] == "array":
            et, cnt = t[1], t[2]
            etr = resolve_type(et)
            if etr and etr[0] in ("int", "float") and cnt > 64 and base_addr != 0:
                # large bulk buffer (e.g. snapshot array): expose base symbol only,
                # never expand thousands of elements or stream it as one scalar
                out[name] = {"addr": base_addr, "size": int(etr[1]) * int(cnt),
                             "signed": etr[2], "type": etr[3],
                             "is_array": True, "count": int(cnt), "elem_size": int(etr[1])}
            elif etr and etr[0] in ("int", "float") and 1 <= cnt <= 64:
                sz = etr[1]
                for i in range(cnt):
                    expand("%s[%d]" % (name, i), base_addr + i * sz, et, depth + 1)
            elif etr and etr[0] == "struct" and 1 <= cnt <= 16:
                # expand first few array-of-struct elements up to depth limit
                for i in range(min(cnt, 8)):
                    expand("%s[%d]" % (name, i), base_addr + i * etr[2], et, depth + 1)

    hi_limit = ram_hi if not include_flash else 0x08008000
    for node in _iter_all_dies(roots):
        if node["tag"] != "DW_TAG_variable":
            continue
        a = node["attrs"]
        if "addr" not in a or "name" not in a:
            continue
        addr = a["addr"]
        if not (ram_lo <= addr < ram_hi):
            continue
        name = a["name"]
        if name in out and isinstance(out[name], dict):
            continue  # already resolved this global
        if name.startswith("__") or name in ("Stack_Mem", "Heap_Mem"):
            continue
        expand(name, addr, a.get("type"), 0)

    return dict(sorted(out.items()))


def _iter_all_dies(roots):
    stack = list(roots)
    while stack:
        n = stack.pop()
        yield n
        stack.extend(reversed(n["children"]))


if __name__ == "__main__":
    import sys, time
    axf = sys.argv[1] if len(sys.argv) > 1 else r"..\..\MDK-ARM\Objects\HallFOC_MD220.axf"
    t0 = time.perf_counter()
    syms = parse_dwarf_symbols(axf)
    print("parsed %d scalar symbols in %.2fs" % (len(syms), time.perf_counter() - t0))
    for k in ("spd_ref", "run_req", "g_il.iq", "g_il.id", "g_il.iq_ref", "g_il.uq_q15",
              "g_spd.speed_fb_rpm", "g_board.udc_raw", "g_board.iu", "g_board.iv"):
        print(" ", k, syms.get(k))
