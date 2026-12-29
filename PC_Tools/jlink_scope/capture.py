# -*- coding: utf-8 -*-
r"""命令行非侵入抓数工具（不开 GUI，无需鼠标操作，直接保存带精确时间戳的 CSV）。

示例：
  C:\Python312\python.exe capture.py --preset currents --seconds 5 --out cur.csv
  C:\Python312\python.exe capture.py --vars g_il.iq,g_il.iq_ref,g_board.iu --rate 800 --seconds 10 --out a.csv
"""
import argparse
import csv
import os
import sys
import time

from axf_symbols import parse_dwarf_symbols
from jlink_io import ScopeWorker, find_jlink_dll

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_AXf = os.path.normpath(os.path.join(HERE, "..", "..", "MDK-ARM", "Objects", "HallFOC_MD220.axf"))

PRESETS = {
    "currents": ["g_il.id", "g_il.id_ref", "g_il.iq", "g_il.iq_ref"],
    "phase": ["g_board.iu", "g_board.iv"],
    "speed": ["g_spd.speed_fb_rpm", "spd_ref", "g_il.iq"],
    "voltage": ["g_il.ud_q15", "g_il.uq_q15"],
}


def main():
    ap = argparse.ArgumentParser(description="JLinkScope 非侵入命令行抓数（不改固件、不暂停CPU）")
    ap.add_argument("--axf", default=DEFAULT_AXf, help=".axf 文件路径")
    ap.add_argument("--vars", default="", help="逗号分隔变量名（如 g_il.iq,g_il.iq_ref）")
    ap.add_argument("--preset", default="", choices=[""] + list(PRESETS.keys()), help="内置通道预设")
    ap.add_argument("--rate", type=int, default=0, help="目标采样率 Hz，0=自动按通道内存布局选择")
    ap.add_argument("--seconds", type=float, default=10.0, help="采集时长（秒），<=0 表示 Ctrl+C 停止")
    ap.add_argument("--speed", type=int, default=8000, help="SWD 时钟 kHz（默认 8000）")
    ap.add_argument("--out", default="", help="输出 CSV 路径（默认 jscope_时间戳.csv）")
    ap.add_argument("--set", action="append", default=[], help="采集前写入变量，格式 name=value，可多次使用")
    args = ap.parse_args()

    syms = parse_dwarf_symbols(args.axf)
    if args.vars:
        names = [v.strip() for v in args.vars.split(",") if v.strip()]
    elif args.preset:
        names = [n for n in PRESETS[args.preset] if n in syms]
    else:
        names = [n for n in PRESETS["currents"] if n in syms]

    missing = [n for n in names if n not in syms]
    if missing or not names:
        print("未在 AXF 中找到变量: %s" % missing)
        sys.exit(2)

    out = args.out or ("jscope_%s.csv" % time.strftime("%Y%m%d_%H%M%S"))

    w = ScopeWorker()
    w.start()
    try:
        sn = w.submit(w.connect_jlink, find_jlink_dll(), "Cortex-M0", args.speed, "SWD").result(timeout=20)
        print("已连接 J-Link SN=%s（非侵入后台读取，不复位 MCU）" % sn)

        for kv in args.set:
            k, v = kv.split("=", 1)
            rb = w.submit(w.write_var, k.strip(), float(v), syms).result(timeout=5)
            print("写入 %s = %s -> 读回 %s" % (k, v, rb))

        hz_set, desc = w.submit(w.start_sampling, names, syms, args.rate, None).result(timeout=5)
        print("通道: %s\n采样: %.0f Hz (%s)\n输出: %s\n开始采集..." % (", ".join(names), hz_set, desc, out))

        f = open(out, "w", newline="", encoding="utf-8-sig")
        wr = csv.writer(f)
        wr.writerow(["t_s", "seq"] + names)
        count = 0
        t0 = time.time()
        t_flush = t0
        try:
            while True:
                if args.seconds > 0 and time.time() - t0 >= args.seconds:
                    break
                time.sleep(0.02)
                batch = []
                while not w.sample_q.empty():
                    msg = w.sample_q.get_nowait()
                    if msg[0] == "live":
                        batch.extend(msg[1])
                for seq, t_rel, vals in batch:
                    wr.writerow(["%.6f" % t_rel, seq] + list(vals))
                    count += 1
                if time.time() - t_flush >= 1.0:
                    f.flush()
                    t_flush = time.time()
                    st = w.stats
                    print("  t=%.1fs  点数=%d  实测=%.1f Hz  抖动=%.3f ms  超拍=%d  丢弃=%d" % (
                        time.time() - t0, count, st.get("rate_actual", 0), st.get("jitter_ms", 0),
                        st.get("overruns", 0), st.get("dropped_q", 0)), flush=True)
        except KeyboardInterrupt:
            print("\n用户中断，保存已采集数据...")
        finally:
            f.flush()
            f.close()
            w.submit(w.stop_sampling).result(timeout=5)

        st = w.stats
        print("完成：共 %d 点已写入 %s（实测 %.1f Hz，超拍 %d，队列丢弃 %d）" % (
            count, out, st.get("rate_actual", 0), st.get("overruns", 0), st.get("dropped_q", 0)))
    finally:
        try:
            w.submit(w.disconnect_jlink).result(timeout=5)
        except Exception:
            pass
        w.close_async()
        w.join(timeout=5)


if __name__ == "__main__":
    main()
