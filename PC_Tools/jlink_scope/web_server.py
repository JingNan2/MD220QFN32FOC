# -*- coding: utf-8 -*-
"""JLinkScope Web - 非侵入式 J-Link 实时示波器 Web 版（含 AI AUTO 接口）。

运行方式：
  python web_server.py [--port 8766] [--ai-auto] [--lan]

权限模型：
- 本机回环访问（127.0.0.1 / ::1）：
  - 浏览器界面按钮（/api/ui）：允许连接、采样、摆放变量、写电机变量（界面弹确认）。
  - AI 接口（/api/ai）：可摆变量、启停采样、读数、抓快照；写电机变量(write)必须由 AI AUTO 开关授权。
- 局域网访问（非回环源 IP，仅在 --lan 开启时可连入）：只读状态与波形，所有写操作一律拒绝。
"""
import argparse
import bisect
import copy
import ctypes
import csv
import json
import struct
import mimetypes
import os
import socket
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

from axf_symbols import parse_dwarf_symbols
from jlink_io import ScopeWorker, pack_blocks, estimate_rate_hz, find_jlink_dll

HERE = os.path.dirname(os.path.abspath(__file__))
STATIC_DIR = os.path.join(HERE, "web_static")
DEFAULT_AXf = os.path.normpath(os.path.join(HERE, "..", "..", "MDK-ARM", "Objects", "HallFOC_MD220.axf"))
ENDPOINT_FILE = os.path.join(HERE, ".web_endpoint.json")
MAX_BUF = 120000
MAX_GROUPS = 6

UNIT_RULES = [
    (lambda n: n.endswith(("g_il.id", "g_il.iq", "g_il.id_ref", "g_il.iq_ref")) or n in ("g_board.iu", "g_board.iv"),
     1.0 / 409.6, 0.0, "A"),
    (lambda n: "speed_fb_rpm" in n or n == "spd_ref", 1.0, 0.0, "rpm"),
    (lambda n: "angle_q16" in n, 360.0 / 65536.0, 0.0, "deg"),
    (lambda n: "udc_raw" in n, 1.0 / 136.5, 0.0, "V"),
]

PRESETS = [
    {"label": "Id/Iq 与给定", "names": ["g_il.id", "g_il.id_ref", "g_il.iq", "g_il.iq_ref"], "groups": [1, 1, 2, 2]},
    {"label": "相电流 iu/iv", "names": ["g_board.iu", "g_board.iv"], "groups": [1, 1]},
    {"label": "ud / uq 电压", "names": ["g_il.ud_q15", "g_il.uq_q15"], "groups": [1, 2]},
    {"label": "转速与给定", "names": ["g_spd.speed_fb_rpm", "spd_ref"], "groups": [1, 1]},
    {"label": "母线电压 Udc", "names": ["g_board.udc_raw"], "groups": [1]},
    {"label": "启动/切换观测", "names": ["g_spd.speed_fb_rpm", "g_il.iq", "g_il.id"], "groups": [1, 2, 2]},
]

PALETTE = ["#ff5c5c", "#4fa3ff", "#3ddc84", "#c07aff", "#ffb84d", "#33d6d6",
           "#f778ba", "#a3be8c", "#ebcb8b", "#88c0d0", "#d8dee9", "#bf616a"]

# Firmware snapshot source catalog (ids must match board_adc.h BOARD_SNAP_SRC_*)
SNAP_SOURCES = [
    {"key": "iu",     "id": 0,  "short": "iu",     "label": "相电流 iu",     "unit": "A",    "scale": 1.0 / 409.6},
    {"key": "iv",     "id": 1,  "short": "iv",     "label": "相电流 iv",     "unit": "A",    "scale": 1.0 / 409.6},
    {"key": "iw",     "id": 2,  "short": "iw",     "label": "相电流 iw",     "unit": "A",    "scale": 1.0 / 409.6},
    {"key": "iq",     "id": 3,  "short": "iq",     "label": "q轴电流 iq",    "unit": "A",    "scale": 1.0 / 409.6},
    {"key": "id",     "id": 4,  "short": "id",     "label": "d轴电流 id",    "unit": "A",    "scale": 1.0 / 409.6},
    {"key": "iq_ref", "id": 5,  "short": "iq_ref", "label": "iq给定 iq_ref", "unit": "A",    "scale": 1.0 / 409.6},
    {"key": "id_ref", "id": 6,  "short": "id_ref", "label": "id给定 id_ref", "unit": "A",    "scale": 1.0 / 409.6},
    {"key": "uq",     "id": 7,  "short": "uq",     "label": "q轴电压 uq",    "unit": "q15",  "scale": 1.0},
    {"key": "ud",     "id": 8,  "short": "ud",     "label": "d轴电压 ud",    "unit": "q15",  "scale": 1.0},
    {"key": "udc",    "id": 9,  "short": "udc",    "label": "母线电压 Udc",  "unit": "V",    "scale": 30.0 / 4095.0},
    {"key": "iu_raw", "id": 10, "short": "iu_raw", "label": "iu原始ADC码",   "unit": "code", "scale": 1.0},
    {"key": "iv_raw", "id": 11, "short": "iv_raw", "label": "iv原始ADC码",   "unit": "code", "scale": 1.0},
    {"key": "hall",   "id": 12, "short": "hall",   "label": "霍尔状态hall",  "unit": "1..6", "scale": 1.0},
    {"key": "hall_pack", "id": 13, "short": "hpack", "label": "霍尔打包(raw/滤波/valid)", "unit": "bits", "scale": 1.0},
    {"key": "angle",  "id": 14, "short": "angle",  "label": "电角度 q16",    "unit": "q16",  "scale": 1.0},
    {"key": "spd_fb", "id": 15, "short": "spd",    "label": "反馈转速 rpm",  "unit": "rpm",  "scale": 1.0},
    {"key": "hall_lost_ms", "id": 16, "short": "hlms", "label": "Hall超时确认计数ms", "unit": "ms", "scale": 1.0},
]

SNAP_N = 128
SNAP_TRIG_MODES = {"auto": 0, "rising": 1, "falling": 2, "above": 3, "below": 4,
                   "立即": 0, "上升沿": 1, "下降沿": 2, "高于": 3, "低于": 4}


def _find_snap_source(spec):
    if isinstance(spec, dict):
        spec = spec.get("key") or spec.get("name")
    if isinstance(spec, (int, float)) or (isinstance(spec, str) and spec.isdigit()):
        sid = int(spec)
        for s in SNAP_SOURCES:
            if s["id"] == sid:
                return s
    if isinstance(spec, str):
        q = spec.strip()
        for s in SNAP_SOURCES:
            if s["key"] == q or s["label"] == q:
                return s
    raise ValueError("未知的快照通道源: %r（可选：%s）" % (spec, ", ".join(s["key"] for s in SNAP_SOURCES)))


def decode_snap_ring(raw_bytes, filled, wr, post, decim, slots):
    """纯函数：把 4xN int16 环形快照重排为时间顺序（t=0 为触发点，N 由字节数自适应）。

    slots: 长度为 4 的字典列表，每项含 key/unit/scale/label/short。
    返回 (t, data_dict, trig_idx, dt_s, stats_list)。
    """
    cap = len(raw_bytes) // 8
    if cap <= 0:
        raise RuntimeError("快照原始字节为空")
    ring = np.frombuffer(raw_bytes, dtype="<i2").reshape(cap, 4)
    n = int(filled)
    if n <= 0:
        raise RuntimeError("快照缓冲为空（filled=0），请重试抓取")
    n = min(n, cap)
    start = (int(wr) % cap) if n >= cap else 0
    idx = (start + np.arange(n)) % cap
    ordered = ring[idx, :]  # (n, 4)
    post_i = max(0, min(n - 1, int(post)))
    trig_idx = int(np.clip(n - 1 - post_i, 0, n - 1))
    decim = max(1, int(decim))
    dt = decim / 16000.0
    t = [round(float((k - trig_idx) * dt), 7) for k in range(n)]
    data_dict = {}
    stats = []
    for c, slot in enumerate(slots):
        arr = ordered[:, c]
        key = slot["key"]
        data_dict[key] = [int(v) for v in arr.tolist()]
        phys = arr.astype(np.float64) * float(slot["scale"]) + float(slot.get("offset", 0.0))
        stats.append({
            "key": key, "short": slot["short"], "label": slot["label"], "unit": slot["unit"],
            "mean": round(float(np.mean(phys)), 4), "min": round(float(np.min(phys)), 4),
            "max": round(float(np.max(phys)), 4), "std": round(float(np.std(phys)), 4),
            "last": round(float(phys[-1]), 4),
        })
    return t, data_dict, trig_idx, dt, stats


def default_unit(name, symbols_info):
    for pred, sc, off, unit in UNIT_RULES:
        try:
            if pred(name):
                return sc, off, unit
        except Exception:
            pass
    s = symbols_info.get(name, {})
    return 1.0, 0.0, ("int" if s.get("signed", True) else "uint")


def load_replay_file(path):
    with open(path, "r", encoding="utf-8-sig", errors="ignore", newline="") as f:
        sample = f.read(8192)
        f.seek(0)
        lines = sample.splitlines()
        first = lines[0] if lines else ""
        delim = "\t" if first.count("\t") >= 1 else ","
        rdr = csv.reader(f, delimiter=delim)
        header = [h.strip() for h in next(rdr)]
        rows = [r for r in rdr if len(r) == len(header)]
    if not rows:
        raise ValueError("回放文件没有数据行")

    def to_float(s):
        try:
            return float(s)
        except ValueError:
            return 0.0

    data = {name: [to_float(r[i]) for r in rows] for i, name in enumerate(header) if name}
    t_col = None
    for cand in ("t_s", "time_s", "time", "Time", "time_ms"):
        if cand in data and len(data[cand]) > 2:
            t_col = cand
            break
    if t_col:
        t0 = data[t_col][0]
        t = [x - t0 for x in data[t_col]]
        if t_col == "time_ms":
            t = [x / 1000.0 for x in t]
        tnote = "时间列 %s" % t_col
    else:
        t = [float(i) for i in range(len(rows))]
        tnote = "无时间列（横轴为样本序号）"
    choices = [k for k in data.keys() if k != t_col]
    picks = []
    for want in ("g_spd.speed_fb_rpm", "g_il.iq", "g_il.id", "g_il.uq_q15", "g_board.udc_raw", "run_req", "foc_lock"):
        if want in choices and want not in picks:
            picks.append(want)
    if not picks:
        picks = choices[:4]
    return t, {k: data[k] for k in choices}, choices, picks, tnote


def local_ip_addrs():
    ips = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ips.add(s.getsockname()[0])
        s.close()
    except Exception:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if not ip.startswith("127."):
                ips.add(ip)
    except Exception:
        pass
    return sorted(ips)


class ScopeView:
    """单个浏览器窗口 / 子页面 / 拼盘格子的独立视图配置（硬件采样与缓冲在 WebScope 全局共享）。"""

    def __init__(self, win_s=2.0):
        self.channels = []
        self.group_titles = {}
        self.win_s = float(win_s)
        self.disp_mode = "分组显示"
        self.mode = "live"           # 该视图自身的显示模式："live" | "replay"
        self.replay = None           # (t, data_dict, choices)
        self.replay_note = ""
        self.live_channels_backup = []
        self.live_titles_backup = {}
        self.last_seen = time.time()


class WebScope:
    def __init__(self, ai_auto=False, default_dll=None):
        self.lock = threading.RLock()
        self.worker = ScopeWorker()
        self.worker.start()
        self.default_dll = default_dll or find_jlink_dll()
        self.axf_path = DEFAULT_AXf
        self.views = {"main": ScopeView(2.0)}
        self.target_hz = 0
        self.symbols_info = {}
        self.sampling_ui = False
        self.frozen = False
        self.frozen_note = ""
        self.ai_auto = bool(ai_auto)
        self.last_ai_action = "尚未有 AI 操作" + ("（AI AUTO 已开启）" if ai_auto else "（AI AUTO 未开启，禁止 AI 写电机变量）")
        self.last_ai_ts = 0.0
        self.motor_write_confirmed_ui = False

        # live sample storage (lockstep lists + global row epoch/counters)
        self.epoch = 1
        self.ts = []
        self.cols = {}
        self.total_rows = 0
        self.pruned_rows = 0
        self.max_rate_cache = 0.0

        self._pump_stop = threading.Event()
        self._pump_thread = threading.Thread(target=self._pump_loop, name="WebSamplePump", daemon=True)
        self._pump_thread.start()

    # ---------------- per-view attribute delegation (main view compatibility) ----------------
    @property
    def channels(self):
        return self.views["main"].channels

    @channels.setter
    def channels(self, v):
        self.views["main"].channels = v

    @property
    def group_titles(self):
        return self.views["main"].group_titles

    @group_titles.setter
    def group_titles(self, v):
        self.views["main"].group_titles = v

    @property
    def win_s(self):
        return self.views["main"].win_s

    @win_s.setter
    def win_s(self, v):
        self.views["main"].win_s = float(v)

    @property
    def disp_mode(self):
        return self.views["main"].disp_mode

    @disp_mode.setter
    def disp_mode(self, v):
        self.views["main"].disp_mode = v

    @property
    def mode(self):
        return self.views["main"].mode

    @mode.setter
    def mode(self, v):
        self.views["main"].mode = v

    @property
    def replay(self):
        return self.views["main"].replay

    @replay.setter
    def replay(self, v):
        self.views["main"].replay = v

    @property
    def replay_note(self):
        return self.views["main"].replay_note

    @replay_note.setter
    def replay_note(self, v):
        self.views["main"].replay_note = v

    # ---------------- multi-view helpers ----------------
    @staticmethod
    def normalize_view_id(vid):
        s = "".join(ch for ch in str(vid or "main") if ch.isalnum() or ch in "_-")[:32]
        return s or "main"

    def _view(self, vid="main"):
        import copy
        vid = self.normalize_view_id(vid)
        now = time.time()
        if vid in self.views:
            self.views[vid].last_seen = now
            return self.views[vid]
        # prune stale non-main views idle for > 1 hour
        for k in [k for k, v in self.views.items() if k != "main" and now - v.last_seen > 3600]:
            del self.views[k]
        v = ScopeView(self.views["main"].win_s)
        main_v = self.views["main"]
        # 新窗口默认复制当前主视图的通道布局，打开即可看到波形，随后可独立修改
        src_chs = main_v.channels if main_v.mode == "live" else main_v.live_channels_backup
        v.channels = copy.deepcopy(src_chs or [])
        v.group_titles = dict(main_v.group_titles if main_v.mode == "live" else main_v.live_titles_backup)
        v.disp_mode = main_v.disp_mode
        self.views[vid] = v
        return v

    def _active_live_names(self):
        """所有活跃（20s 内有轮询）live 模式视图的采样变量并集（按序去重）。"""
        now = time.time()
        seen, out = set(), []
        views = [self.views["main"]] + [v for k, v in self.views.items() if k != "main"]
        for v in views:
            if v.mode != "live":
                continue
            if v is not self.views["main"] and (now - v.last_seen > 20.0):
                continue
            for c in v.channels:
                n = c["name"]
                if n not in seen:
                    seen.add(n)
                    out.append(n)
        return out

    def _ensure_union_sampling(self):
        live_names = self._active_live_names()
        if self.is_sampling() and live_names and live_names != list(self.worker.names or []):
            target_hz = int(self.target_hz or 0)
            self.worker.submit(self.worker.start_sampling, live_names, self.symbols_info,
                               target_hz, None).result(timeout=5)
            with self.lock:
                self.clear_buffers_locked(live_names)
            return True
        return False

    # ---------------- sample pump ----------------
    def _pump_loop(self):
        q = self.worker.sample_q
        while not self._pump_stop.is_set():
            try:
                msg = q.get(timeout=0.2)
            except Exception:
                continue
            kind = msg[0]
            if kind == "live":
                batch = msg[1]
                bnames = list(msg[2]) if len(msg) > 2 else list(self.worker.names)
                bgen = msg[3] if len(msg) > 3 else getattr(self.worker, "_sess_gen", 0)
                with self.lock:
                    if self.frozen or not self.sampling_ui:
                        continue
                    wnames = list(self.worker.names or [])
                    cur_gen = getattr(self.worker, "_sess_gen", 0)
                    # 丢弃旧会话滞留批次；确保列与 ts 严格等长对齐
                    if bgen != cur_gen or bnames != wnames or any(n not in self.cols for n in wnames):
                        continue
                    for _seq, t_rel, vals in batch:
                        if len(vals) < len(wnames):
                            continue
                        self.ts.append(t_rel)
                        for i, n in enumerate(wnames):
                            self.cols[n].append(vals[i])
                        self.total_rows += 1
                    if len(self.ts) > MAX_BUF:
                        cut = MAX_BUF // 2
                        self.ts = self.ts[cut:]
                        for n in list(self.cols.keys()):
                            self.cols[n] = self.cols[n][cut:]
                        self.pruned_rows += cut
            elif kind == "capture":
                cap, trig_pos = msg[1], msg[2]
                with self.lock:
                    wnames = list(self.worker.names)
                    self.clear_buffers_locked()
                    t_trig_est = cap[trig_pos][1] if (cap and 0 <= trig_pos < len(cap)) else (cap[0][1] if cap else 0.0)
                    for _seq, t_rel, vals in cap:
                        self.ts.append(t_rel - t_trig_est)
                        for i, n in enumerate(wnames):
                            if n in self.cols and i < len(vals):
                                self.cols[n].append(vals[i])
                        self.total_rows += 1
                    self.frozen = True
                    self.sampling_ui = False
                    self.frozen_note = "已触发捕获并冻结（%d 点，0s 为触发时刻）" % len(cap)

    def clear_buffers_locked(self, names=None):
        if names is None:
            names = list(dict.fromkeys(list(self.worker.names or []) + self._active_live_names()
                                       + [c["name"] for c in self.channels]))
        self.ts = []
        self.cols = {n: [] for n in names}
        self.total_rows = 0
        self.pruned_rows = 0
        self.epoch += 1

    def note_ai(self, text):
        self.last_ai_ts = time.time()
        self.last_ai_action = "%s  %s" % (time.strftime("%H:%M:%S"), text)

    # ---------------- helpers ----------------
    def is_connected(self):
        return bool(self.worker.stats.get("connected", False))

    def is_sampling(self):
        return bool(self.sampling_ui and self.worker.stats.get("running"))

    def channel_list_view(self, chs=None):
        src = self.channels if chs is None else chs
        return [{"name": c["name"], "group": c["group"], "scale": c["scale"],
                 "offset": c["offset"], "unit": c["unit"], "color": PALETTE[i % len(PALETTE)]}
                for i, c in enumerate(src)]

    def state_dict(self, vid="main"):
        v = self._view(vid)
        with self.lock:
            st = dict(self.worker.stats)
            st.pop("symbols", None)
            now = time.time()
            active_views = [{"view_id": k, "mode": vw.mode, "n_channels": len(vw.channels),
                             "idle_s": round(now - vw.last_seen, 1)}
                            for k, vw in self.views.items()
                            if k == "main" or now - vw.last_seen < 60.0]
            return {
                "connected": self.is_connected(),
                "sn": st.get("sn"),
                "sampling": self.is_sampling(),
                "sampling_ui": self.sampling_ui,
                "rate_actual": round(st.get("rate_actual", 0.0), 1),
                "rate_set": round(st.get("rate_set", 0.0) or 0.0, 0),
                "count": st.get("count", 0),
                "overruns": st.get("overruns", 0),
                "dropped_q": st.get("dropped_q", 0),
                "error": st.get("error"),
                "trig_state": st.get("trig_state"),
                "mode": v.mode,
                "replay_note": v.replay_note,
                "frozen": self.frozen,
                "frozen_note": self.frozen_note,
                "ai_auto": self.ai_auto,
                "last_ai_action": self.last_ai_action,
                "last_ai_ts": self.last_ai_ts,
                "channels": self.channel_list_view(v.channels),
                "group_titles": {str(k): val for k, val in v.group_titles.items()},
                "window_s": v.win_s,
                "disp_mode": v.disp_mode,
                "view_id": self.normalize_view_id(vid),
                "views": active_views,
                "union_channels": self._active_live_names(),
                "epoch": self.epoch,
                "n_symbols": len(self.symbols_info),
                "axf": self.axf_path if hasattr(self, "axf_path") else DEFAULT_AXf,
            }

    # ---------------- core command implementation (no Flask/UI popup) ----------------
    def execute(self, cmd, args, source="ui", client_ip="127.0.0.1"):
        """Execute a scope command. source is 'ai' or 'ui'."""
        is_local = client_ip in ("127.0.0.1", "::1")
        if not is_local:
            raise PermissionError("局域网访问为只读模式，仅允许查看波形与状态")

        if cmd == "set_ai_auto":
            self.ai_auto = bool(args.get("enabled", False))
            self.note_ai("开关被%s切换为：%s" % ("用户(网页)" if source == "ui" else "AI", "开启" if self.ai_auto else "关闭"))
            return {"ai_auto": self.ai_auto}

        if cmd == "ping":
            d = self.state_dict()
            return {"ai_auto": self.ai_auto, "connected": d["connected"], "sampling": d["sampling"],
                    "mode": d["mode"], "rate_actual": d["rate_actual"], "channels": len(self.channels),
                    "n_symbols": self.n_symbols_or_zero(), "last_ai_action": self.last_ai_action}

        # AI motor-write permission gate (also applies to subcommands in batch)
        if cmd == "write" and source == "ai" and not self.ai_auto:
            raise PermissionError("AI AUTO 调试开关未开启：AI 不能写入电机/调试变量。可在网页顶栏打开「AI AUTO 调试」。")

        if cmd == "clear_wave":
            return self._clear_buffers_only()

        vid = self.normalize_view_id(args.get("view_id", "main"))

        if cmd == "batch":
            results = []
            for i, step in enumerate(args.get("commands") or []):
                sub_cmd = step.get("cmd")
                sub_args = dict(step.get("args") or {})
                sub_args.setdefault("view_id", vid)
                if source == "ai" and sub_cmd == "write" and not self.ai_auto:
                    raise PermissionError("batch 第 %d 步 write 被拒绝：AI AUTO 未开启" % (i + 1))
                r = self.execute(sub_cmd, sub_args, source=source, client_ip=client_ip)
                results.append({"cmd": sub_cmd, "result": r})
            if source == "ai" and not args.get("_no_note"):
                last_name = (args.get("commands") or [{}])[-1].get("cmd", "")
                self.note_ai("批量执行 %d 条指令成功（最后：%s）" % (len(results), last_name))
            return results

        if cmd == "connect":
            return self.cmd_connect(args, vid=vid)
        if cmd == "disconnect":
            return self.cmd_disconnect(args)
        if cmd == "load_symbols":
            return self.cmd_load_symbols(args)
        if cmd == "set_channels":
            return self.cmd_set_channels(args, vid=vid)
        if cmd == "set_view":
            return self.cmd_set_view(args, vid=vid)
        if cmd == "start":
            return self.cmd_start(args, vid=vid)
        if cmd == "stop":
            self.cmd_stop(args)
            return {"sampling": False}
        if cmd == "read":
            return self.cmd_read(args)
        if cmd == "write":
            return self.cmd_write(args, source=source)
        if cmd == "snapshot":
            return self.cmd_snapshot(args, vid=vid)
        if cmd == "snap_capture":
            return self.cmd_snap_capture(args, vid=vid)
        if cmd == "arm_trigger":
            return self.cmd_arm_trigger(args, vid=vid)
        if cmd == "replay":
            return self.cmd_replay(args, vid=vid)
        if cmd == "back_to_live":
            return self.cmd_back_to_live(args, vid=vid)
        raise ValueError("未知指令: " + cmd)

    def n_symbols_or_zero(self):
        return len(self.symbols_info)

    def _clear_buffers_only(self):
        with self.lock:
            self.frozen = False
            self.frozen_note = ""
            self.clear_buffers_locked()
        return {"cleared": True}

    def cmd_load_symbols(self, args):
        path = args.get("path") or getattr(self, "axf_path", DEFAULT_AXf)
        if not path or not os.path.isfile(path):
            raise FileNotFoundError("AXF 不存在: %s" % path)
        syms = parse_dwarf_symbols(path)
        with self.lock:
            self.axf_path = path
            self.symbols_info = syms
        self.note_ai("载入符号 %s（%d 个）" % (os.path.basename(path), len(syms)))
        return {"path": path, "count": len(syms)}

    def cmd_connect(self, args, vid="main"):
        if args.get("axf"):
            self.cmd_load_symbols({"path": args["axf"]})
        if not self.symbols_info:
            default_path = getattr(self, "axf_path", DEFAULT_AXf)
            if os.path.isfile(default_path):
                self.cmd_load_symbols({"path": default_path})
        if self._view(vid).mode == "replay":
            self.cmd_back_to_live({}, vid=vid)
        if not self.is_connected():
            try:
                speed = int(args.get("speed_khz", 8000))
            except Exception:
                speed = 8000
            dev = args.get("device") or "Cortex-M0"
            sn = self.worker.submit(self.worker.connect_jlink, self.default_dll, dev, speed, "SWD").result(timeout=20)
        else:
            sn = self.worker.stats.get("sn")
        self.note_ai("已连接 J-Link (%s)" % sn)
        return {"connected": True, "sn": sn}

    def cmd_disconnect(self, args):
        self.cmd_stop({})
        if self.is_connected():
            self.worker.submit(self.worker.disconnect_jlink).result(timeout=5)
        self.note_ai("已断开 J-Link")
        return {"connected": False}

    def cmd_set_channels(self, args, vid="main"):
        view = self._view(vid)
        raw_items = args.get("channels")
        if raw_items is None:
            raise ValueError("set_channels 需要 channels 数组")
        replace = bool(args.get("replace", True))
        default_group = int(args.get("default_group", 1))
        auto_groups = int(args.get("auto_groups", 4))

        parsed, missing, seen = [], [], set()
        for idx, item in enumerate(raw_items):
            if isinstance(item, str):
                item = {"name": item}
            if not isinstance(item, dict):
                continue
            name = str(item.get("name", "")).strip()
            if not name or name in seen:
                continue
            if self.symbols_info and (name not in self.symbols_info
                                      or self.symbols_info[name].get("is_array")):
                missing.append(name)
                continue
            seen.add(name)
            g = item.get("group", None)
            if g == "auto":
                g = (idx % max(1, min(MAX_GROUPS, auto_groups))) + 1
            elif g is None:
                g = default_group
            g = max(1, min(MAX_GROUPS, int(g)))
            sc, off, unit = default_unit(name, self.symbols_info)
            if item.get("scale") is not None:
                sc = float(item["scale"])
            if item.get("offset") is not None:
                off = float(item["offset"])
            if item.get("unit") is not None:
                unit = str(item["unit"])
            parsed.append({"name": name, "group": g, "scale": sc, "offset": off, "unit": unit})

        # 若当前视图处于回放模式，改通道后视为切回实时显示该配置
        if view.mode == "replay" and args.get("keep_replay", False) is not True:
            view.mode = "live"
            view.replay = None
            view.replay_note = ""

        was_sampling = self.is_sampling()
        with self.lock:
            if replace:
                view.channels = []
                view.group_titles = {}
            for c in parsed:
                if any(x["name"] == c["name"] for x in view.channels):
                    continue
                view.channels.append(c)
            titles = args.get("titles") or {}
            for k, val in titles.items():
                g = max(1, min(MAX_GROUPS, int(k)))
                if val:
                    view.group_titles[g] = str(val)
                elif g in view.group_titles:
                    del view.group_titles[g]
            self.frozen = False
            self.frozen_note = ""
            self.clear_buffers_locked()

        if args.get("window_s") is not None:
            view.win_s = max(0.05, float(args["window_s"]))
        if args.get("rate_hz") is not None:
            rv = args["rate_hz"]
            self.target_hz = 0 if (rv == 0 or str(rv) == "自动") else int(rv)
        if args.get("disp_mode") in ("分组显示", "全部叠加"):
            view.disp_mode = args["disp_mode"]

        do_start = args.get("start")
        if do_start is None:
            do_start = was_sampling and args.get("restart", True)
        if do_start and view.channels:
            self.cmd_start({}, vid=vid)
        elif was_sampling:
            live_names = self._active_live_names()
            if live_names:
                self._ensure_union_sampling()
            else:
                self.cmd_stop({})

        names = [c["name"] for c in view.channels]
        est_hz = estimate_rate_hz(pack_blocks(self.symbols_info, names)) if (names and self.symbols_info) else 0.0
        self.note_ai("摆放 %d 个变量到%s子图%s" % (
            len(view.channels), ("主视图" if vid == "main" else ("视图 " + vid)),
            ("，缺失忽略: " + ",".join(missing[:5])) if missing else ""))
        return {
            "channels": self.channel_list_view(view.channels),
            "group_titles": {str(k): val for k, val in view.group_titles.items()},
            "missing": missing,
            "est_max_hz": round(est_hz, 1),
            "sampling": self.is_sampling(),
            "view_id": vid,
        }

    def cmd_set_view(self, args, vid="main"):
        view = self._view(vid)
        with self.lock:
            if args.get("window_s") is not None:
                view.win_s = max(0.05, float(args["window_s"]))
            if args.get("disp_mode") in ("分组显示", "全部叠加"):
                view.disp_mode = args["disp_mode"]
            if args.get("titles") is not None:
                if args.get("replace_titles", True):
                    view.group_titles = {}
                for k, val in args["titles"].items():
                    g = max(1, min(MAX_GROUPS, int(k)))
                    if val:
                        view.group_titles[g] = str(val)
            if args.get("resume", True):
                self.frozen = False
                self.frozen_note = ""
        return {"window_s": view.win_s, "group_titles": view.group_titles}

    def cmd_start(self, args, vid="main"):
        view = self._view(vid)
        if view.mode == "replay":
            self.cmd_back_to_live({}, vid=vid)
        if not self.is_connected():
            self.cmd_connect({}, vid=vid)
        names = self._active_live_names() or [c["name"] for c in view.channels]
        if not names:
            raise RuntimeError("当前没有通道，请先用 set_channels 或预设添加通道")
        target_hz = int(args.get("rate_hz", getattr(self, "target_hz", 0)) or 0)
        tcfg = args.get("trig_cfg")
        with self.lock:
            self.frozen = False
            self.frozen_note = ""
        hz_set, desc = self.worker.submit(self.worker.start_sampling, names, self.symbols_info,
                                          target_hz, tcfg).result(timeout=5)
        with self.lock:
            self.sampling_ui = True
            self.clear_buffers_locked(names)
        self.note_ai("开始采样（总%d通道/并集，设定 %.0f Hz）" % (len(names), hz_set))
        return {"sampling": True, "rate_set": hz_set, "desc": desc}

    def cmd_stop(self, args):
        try:
            self.worker.submit(self.worker.stop_sampling).result(timeout=3)
        except Exception:
            pass
        with self.lock:
            self.sampling_ui = False
        return {"sampling": False}

    def cmd_arm_trigger(self, args, vid="main"):
        view = self._view(vid)
        src = args.get("name") or args.get("src")
        names = [c["name"] for c in view.channels]
        if src not in names:
            if not src and names:
                src = names[0]
            else:
                raise ValueError("触发源变量 %s 不在当前通道列表中" % src)
        mode = args.get("mode", "rising")
        if mode not in ("rising", "falling", "above", "below"):
            raise ValueError("触发模式需为 rising/falling/above/below")
        tcfg = {
            "name": src, "mode": mode, "level": float(args.get("level", 50)),
            "pre_ratio": max(0.05, min(0.85, float(args.get("pre_pct", 30)) / 100.0)),
            "window_s": float(args.get("window_s", 2.0)),
            "auto_rearm": bool(args.get("auto_rearm", False)),
        }
        out = self.cmd_start({"rate_hz": args.get("rate_hz", getattr(self, "target_hz", 0)), "trig_cfg": tcfg}, vid=vid)
        out["trigger"] = tcfg
        return out

    def cmd_read(self, args):
        if not self.is_connected():
            raise RuntimeError("J-Link 未连接，请先 connect")
        names = args.get("names") or [c["name"] for c in self.channels]
        names = [n for n in names if n in self.symbols_info]
        if not names:
            return {}
        vals = self.worker.submit(self.worker.read_vars, names, self.symbols_info).result(timeout=10)
        return vals

    def cmd_write(self, args, source="ui"):
        if not self.is_connected():
            raise RuntimeError("J-Link 未连接，请先 connect")
        writes = dict(args.get("writes") or {})
        if args.get("name"):
            writes[str(args["name"])] = args.get("value")
        if not writes:
            raise ValueError("write 需要 writes={name:value} 或 name/value")
        readback = {}
        for name, val in writes.items():
            if name not in self.symbols_info:
                raise KeyError("未知符号: " + name)
            rb = self.worker.submit(self.worker.write_var, name, val, self.symbols_info).result(timeout=5)
            readback[name] = rb
        desc = ", ".join("%s=%s" % (k, v) for k, v in writes.items())
        if source == "ai":
            self.note_ai("写入变量：" + desc)
        return {"written": writes, "readback": readback}

    def cmd_snapshot(self, args, vid="main"):
        view = self._view(vid)
        with self.lock:
            seconds = args.get("seconds")
            chs = list(view.channels)
            all_last = self.ts[-1] if self.ts else 0.0
            t_min = (all_last - float(seconds)) if seconds else -1e18
            idx0 = bisect.bisect_left(self.ts, t_min) if self.ts else 0
            stats = {}
            sub_t = self.ts[idx0:]
            for c in chs:
                n = c["name"]
                arr = np.asarray(self.cols.get(n, [])[idx0:], dtype=float) * c["scale"] + c["offset"] if sub_t else None
                if arr is not None and len(arr):
                    stats[n] = {"n": int(len(arr)), "unit": c["unit"], "last": round(float(arr[-1]), 4),
                                "mean": round(float(arr.mean()), 4), "std": round(float(arr.std()), 4),
                                "min": round(float(arr.min()), 4), "max": round(float(arr.max()), 4)}
                else:
                    stats[n] = {"n": 0, "unit": c["unit"]}

        motor = {}
        if self.is_connected():
            try:
                mnames = [n for n in ("spd_ref", "run_req", "g_board.moe_on", "g_spd.speed_fb_rpm",
                                      "fault_code", "stop_reason", "fault_flags", "udc_fault",
                                      "g_board.udc_raw") if n in self.symbols_info]
                motor = self.worker.submit(self.worker.read_vars, mnames, self.symbols_info).result(timeout=5)
            except Exception as e:
                motor = {"error": str(e)}
        return {"sampling": self.is_sampling(), "stats": stats, "motor": motor, "frozen": self.frozen}

    def cmd_snap_capture(self, args, vid="main"):
        view = self._view(vid)
        need_syms = ("g_snap_data", "g_snap_state", "g_snap_cmd", "g_snap_src[0]", "g_snap_decim",
                     "g_snap_pre", "g_snap_trig_ch", "g_snap_trig_mode", "g_snap_trig_level",
                     "g_snap_wr", "g_snap_filled", "g_snap_post", "g_snap_seq")
        if any(n not in self.symbols_info for n in need_syms):
            try:
                self.cmd_load_symbols({"path": args.get("axf") or getattr(self, "axf_path", DEFAULT_AXf)})
            except Exception:
                pass
        missing = [n for n in need_syms if n not in self.symbols_info]
        if missing:
            raise RuntimeError("当前固件缺少 16kHz 快照符号（%s），请先烧录带快照的新固件。" % ", ".join(missing[:3]))
        if not self.is_connected():
            self.cmd_connect({"speed_khz": 8000})

        src_req = args.get("sources") or ["iu", "iv", "iq", "uq"]
        if len(src_req) != 4:
            raise ValueError("sources 必须恰好给 4 个通道源（不足可重复）")
        slots = []
        used_keys = {}
        for i, spec in enumerate(src_req):
            s = dict(_find_snap_source(spec))
            s["src_key"] = s["key"]
            base_key = "snap.%s" % s["short"]
            used_keys[base_key] = used_keys.get(base_key, 0) + 1
            if used_keys[base_key] > 1:
                base_key = "snap%d.%s" % (i, s["short"])
            s["key"] = base_key
            slots.append(s)

        decim = max(1, min(256, int(args.get("decim", 1))))
        pre = max(0, min(SNAP_N - 1, int(args.get("pre", 32))))
        trig_ch = args.get("trig_ch", 0)
        if isinstance(trig_ch, str) and not trig_ch.lstrip("-").isdigit():
            # allow source key or channel short name
            found = 0
            for i, s in enumerate(slots):
                if trig_ch in (s["src_key"], s["short"]):
                    found = i
                    break
            trig_ch = found
        trig_ch = max(0, min(3, int(trig_ch)))

        tm_arg = args.get("trig_mode", "auto")
        if isinstance(tm_arg, int) or str(tm_arg).isdigit():
            trig_mode = max(0, min(4, int(tm_arg)))
        else:
            tm_str = str(tm_arg)
            if tm_str not in SNAP_TRIG_MODES:
                raise ValueError("trig_mode 需为 auto/rising/falling/above/below 或 0~4")
            trig_mode = SNAP_TRIG_MODES[tm_str]

        tslot = slots[trig_ch]
        if args.get("level_raw") is not None:
            raw_level = int(args["level_raw"])
        else:
            lvl_phys = float(args.get("level", 0.0))
            raw_level = int(round(lvl_phys / float(tslot["scale"]))) if tslot["scale"] else int(round(lvl_phys))
        raw_level = max(-32768, min(32767, raw_level))
        timeout_s = max(0.05, min(60.0, float(args.get("timeout_s", 2.0 if trig_mode != 0 else 1.0))))

        syms = self.symbols_info
        a_src = int(syms["g_snap_src[0]"]["addr"])
        a_cmd = int(syms["g_snap_cmd"]["addr"])
        a_state = int(syms["g_snap_state"]["addr"])
        a_decim = int(syms["g_snap_decim"]["addr"])
        a_pre = int(syms["g_snap_pre"]["addr"])
        a_tch = int(syms["g_snap_trig_ch"]["addr"])
        a_tmode = int(syms["g_snap_trig_mode"]["addr"])
        a_tlvl = int(syms["g_snap_trig_level"]["addr"])
        a_wr = int(syms["g_snap_wr"]["addr"])
        a_filled = int(syms["g_snap_filled"]["addr"])
        a_post = int(syms["g_snap_post"]["addr"])
        a_seq = int(syms["g_snap_seq"]["addr"])
        a_data = int(syms["g_snap_data"]["addr"])
        nbytes = int(syms["g_snap_data"].get("size", SNAP_N * 4 * 2))
        src_ids = [s["id"] for s in slots]
        src_cfg_bytes = struct.pack("<4H", *src_ids)

        def job_arm():
            low = self.worker.low
            if low is None or not self.worker.connected:
                raise RuntimeError("J-Link 未连接")

            def rd(addr, n):
                buf = (ctypes.c_ubyte * n)()
                r = low.L.JLINKARM_ReadMem(int(addr), int(n), buf)
                if r < 0:
                    raise RuntimeError("ReadMem(0x%X,%d) 失败 rc=%d" % (addr, n, r))
                return bytes(buf[:n])
            low.write(a_src, src_cfg_bytes)
            low.write(a_decim, struct.pack("<H", decim))
            low.write(a_pre, struct.pack("<H", pre))
            low.write(a_tch, struct.pack("<B", trig_ch))
            low.write(a_tmode, struct.pack("<B", trig_mode))
            low.write(a_tlvl, struct.pack("<h", raw_level))
            seq0 = struct.unpack("<H", rd(a_seq, 2))[0]
            low.write(a_cmd, struct.pack("<B", 1))
            return seq0

        def job_status():
            low = self.worker.low

            def rd1(addr):
                buf = (ctypes.c_ubyte * 2)()
                low.L.JLINKARM_ReadMem(int(addr), 2, buf)
                return bytes(buf)
            st = struct.unpack("<B", rd1(a_state)[:1])[0]
            sq = struct.unpack("<H", rd1(a_seq))[0]
            return st, sq

        def job_force():
            self.worker.low.write(a_cmd, struct.pack("<B", 2))

        seq0 = self.worker.submit(job_arm).result(timeout=4.0)
        t0 = time.time()
        done = False
        while (time.time() - t0) < timeout_s:
            time.sleep(0.02)
            st, sq = self.worker.submit(job_status).result(timeout=3.0)
            if st == 3 and ((int(sq) - int(seq0)) & 0xFFFF) != 0:
                done = True
                break

        timed_out = not done
        if timed_out:
            self.worker.submit(job_force).result(timeout=3.0)
            t1 = time.time()
            while (time.time() - t1) < 0.5:
                time.sleep(0.02)
                st, _sq = self.worker.submit(job_status).result(timeout=3.0)
                if st == 3:
                    break

        def job_read_all():
            low = self.worker.low

            def rd(addr, n):
                buf = (ctypes.c_ubyte * n)()
                r = low.L.JLINKARM_ReadMem(int(addr), int(n), buf)
                if r < 0:
                    raise RuntimeError("ReadMem(0x%X,%d) 失败 rc=%d" % (addr, n, r))
                return bytes(buf[:n])
            raw = rd(a_data, nbytes)
            wr = struct.unpack("<H", rd(a_wr, 2))[0]
            filled = struct.unpack("<H", rd(a_filled, 2))[0]
            post = struct.unpack("<H", rd(a_post, 2))[0]
            st = rd(a_state, 1)[0]
            return raw, wr, filled, post, st

        raw, wr, filled, post, st_final = self.worker.submit(job_read_all).result(timeout=5.0)
        t_arr, data_dict, trig_idx, dt, stats = decode_snap_ring(raw, filled, wr, post, decim, slots)

        layout = args.get("layout", "separate")  # separate (4 stacked) | overlay (all in group 1)
        separate = (layout != "overlay")
        new_chs = []
        titles = {}
        for i, slot in enumerate(slots):
            g = (i + 1) if separate else 1
            new_chs.append({"name": slot["key"], "group": g, "scale": slot["scale"], "offset": 0.0, "unit": slot["unit"]})
            if separate:
                titles[str(g)] = "%s (%s) · 16kHz同步快照" % (slot["label"], slot["unit"])
        if not separate:
            titles["1"] = "16kHz 同步快照（叠加显示）"

        span_ms = len(t_arr) * dt * 1000.0
        trig_desc = "立即/自动触发" if trig_mode == 0 else "阈值触发(mode=%d, lvl=%d%s)" % (trig_mode, raw_level, tslot["unit"])
        if timed_out and trig_mode != 0:
            trig_desc = "未等到阈值，超时抓取最新片段"
        note = ("16kHz固件快照 | %d点 × %.2fµs = %.2fms | %s | 保存于内存环形缓冲"
                % (len(t_arr), dt * 1e6, span_ms, trig_desc))

        # Save a physical-unit CSV (also shows up in the UI's CSV replay chips via diag_*.csv)
        csv_name = time.strftime("diag_snap_%Y%m%d_%H%M%S") + "_%03d.csv" % int((time.time() % 1.0) * 1000)
        csv_path = os.path.join(HERE, csv_name)
        csv_headers = []
        used_h = {}
        for slot in slots:
            h = slot["short"]
            used_h[h] = used_h.get(h, 0) + 1
            csv_headers.append(h if used_h[h] == 1 else "%s_%d" % (h, used_h[h]))
        lines = ["t_s," + ",".join(csv_headers)]
        cols_phys = []
        for i, slot in enumerate(slots):
            cols_phys.append([v * float(slot["scale"]) for v in data_dict[slot["key"]]])
        for k, tv in enumerate(t_arr):
            lines.append("%.7f," % tv + ",".join("%.5f" % cols_phys[c][k] for c in range(4)))
        try:
            with open(csv_path, "w", encoding="utf-8") as f:
                f.write("\n".join(lines) + "\n")
        except Exception as e:
            csv_name = "(保存失败: %s)" % e

        with self.lock:
            if view.mode == "live" and view.channels:
                view.live_channels_backup = copy.deepcopy(view.channels)
                view.live_titles_backup = dict(view.group_titles)
            view.mode = "replay"
            view.replay = (t_arr, data_dict, [s["key"] for s in slots])
            view.replay_note = note
            view.channels = new_chs
            view.group_titles = titles
            view.frozen = False
            view.frozen_note = ""

        self.note_ai("抓取 16kHz 固件快照（%s，%d 点，间隔 %.2fµs）" % (
            "主视图" if vid == "main" else vid, len(t_arr), dt * 1e6))
        return {
            "ok_capture": True, "timed_out": timed_out, "state": st_final,
            "n": len(t_arr), "dt_s": dt, "dt_us": round(dt * 1e6, 4), "decim": decim,
            "span_ms": round(span_ms, 4), "trig_idx": trig_idx, "trig_pos_s": round(t_arr[trig_idx], 7) if t_arr else 0,
            "note": note, "stats": stats, "csv_path": csv_path if os.path.isfile(csv_path) else None,
            "csv_name": os.path.basename(csv_path) if isinstance(csv_name, str) and csv_name.endswith(".csv") else csv_name,
            "channels": new_chs, "titles": titles,
        }

    def cmd_replay(self, args, vid="main"):
        import copy
        view = self._view(vid)
        path = args["path"]
        t, data, choices, picks, note = load_replay_file(path)
        old_map = {c["name"]: c for c in view.channels}
        old_titles = dict(view.group_titles)
        if view.mode == "live" and view.channels:
            view.live_channels_backup = copy.deepcopy(view.channels)
            view.live_titles_backup = dict(old_titles)
        new_chs = []
        for i, name in enumerate(picks[:8]):
            prev = old_map.get(name)
            if prev:
                new_chs.append(dict(prev))
            else:
                new_chs.append({"name": name, "group": (i % 4) + 1, "scale": 1.0, "offset": 0.0, "unit": ""})
        with self.lock:
            view.mode = "replay"
            view.replay = (t, data, choices)
            view.replay_note = "%s | %d 点 | %s" % (os.path.basename(path), len(t), note)
            view.channels = new_chs
        # 只有没有任何其他实时视图在用时才停 J-Link，实现“一边回放历史一边看其他窗口实时”
        if not self._active_live_names():
            self.cmd_stop({})
        self.note_ai("回放文件 %s（%s）" % (os.path.basename(path), "主视图" if vid == "main" else vid))
        return {"choices": choices, "picks": [c["name"] for c in new_chs], "note": view.replay_note, "n": len(t)}

    def cmd_back_to_live(self, args, vid="main"):
        import copy
        view = self._view(vid)
        with self.lock:
            view.mode = "live"
            view.replay = None
            view.replay_note = ""
            if view.live_channels_backup:
                view.channels = copy.deepcopy(view.live_channels_backup)
                view.group_titles = dict(view.live_titles_backup or {})
            self.frozen = False
            self.frozen_note = ""
        return {"mode": "live", "channels": len(view.channels)}

    # ---------------- HTTP poll / motor / export data ----------------
    def poll_data(self, after, epoch, window_s, vid="main"):
        self._view(vid)
        with self.lock:
            ep = self.epoch
            need_reset = (int(epoch) != ep) or (after < self.pruned_rows) or (after > self.total_rows)
            start_global = self.pruned_rows
            if not need_reset and after >= self.pruned_rows:
                start_global = after
            idx0 = start_global - self.pruned_rows
            if self.ts and window_s:
                t_latest = self.ts[-1]
                idx_win = bisect.bisect_left(self.ts, t_latest - float(window_s) - 0.5)
                idx0 = max(idx0, idx_win)
            sub_t = [round(x, 5) for x in self.ts[idx0:]]
            wnames = [n for n in (self.worker.names or []) if n in self.cols]
            out_cols = {n: self.cols[n][idx0:] for n in wnames}
            first_seq = self.pruned_rows + idx0
            return {
                "epoch": ep, "reset": need_reset,
                "seq_start": first_seq, "seq_end": self.total_rows,
                "times": sub_t, "cols": out_cols, "worker_names": wnames,
                "sampling": self.is_sampling(), "frozen": self.frozen,
                "rate_actual": round(self.worker.stats.get("rate_actual", 0.0), 1),
            }

    def motor_status(self, force=False):
        if not self.is_connected():
            return {"connected": False}
        now = time.time()
        if not force and getattr(self, "_motor_cache_ts", 0) > now - 0.6:
            return getattr(self, "_motor_cache", {})
        names = [n for n in ("spd_ref", "run_req", "g_board.moe_on", "g_spd.speed_fb_rpm",
                             "fault_code", "stop_reason", "fault_flags", "g_board.udc_raw")
                 if n in self.symbols_info]
        vals = {}
        if names:
            try:
                vals = self.worker.submit(self.worker.read_vars, names, self.symbols_info).result(timeout=3)
            except Exception as e:
                vals = {"error": str(e)}
        vals["connected"] = self.is_connected()
        self._motor_cache = vals
        self._motor_cache_ts = time.time()
        return vals

    def export_csv_bytes(self, vid="main"):
        view = self._view(vid)
        with self.lock:
            if view.mode == "replay" and view.replay:
                t, data, _choices = view.replay
                chs = view.channels
                lines = ["t_s," + ",".join(c["name"] for c in chs)]
                cols = [data.get(c["name"], []) for c in chs]
                for i, tv in enumerate(t):
                    lines.append("%.7f," % tv + ",".join(
                        "%.6f" % (cols[c][i] * float(chs[c]["scale"]) + float(chs[c]["offset"]))
                        if i < len(cols[c]) else "" for c in range(len(chs))))
                return ("\ufeff" + "\n".join(lines) + "\n").encode("utf-8")
            names = [c["name"] for c in view.channels]
            lines = ["t_s," + ",".join(names)]
            base_t = self.ts[0] if self.ts else 0.0
            cols = [self.cols.get(n, []) for n in names]
            for i, tv in enumerate(self.ts):
                row = [str(i)] + [str(c[i]) if i < len(c) else "" for c in cols]
                row[0] = "%.6f" % (tv - base_t)
                lines.append(",".join(row))
        return ("\ufeff" + "\n".join(lines)).encode("utf-8")


def make_handler(scope, token):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt, *args):
            pass  # quiet console

        def _client_ip(self):
            return self.client_address[0] if self.client_address else "127.0.0.1"

        def _send_json(self, obj, code=200):
            body = json.dumps(obj, ensure_ascii=False, default=str).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                self.wfile.write(body)
            except Exception:
                pass

        def _send_bytes(self, body, ctype, extra=None):
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            try:
                self.wfile.write(body)
            except Exception:
                pass

        def _read_json(self):
            ln = int(self.headers.get("Content-Length") or 0)
            if ln <= 0:
                return {}
            raw = self.rfile.read(ln)
            return json.loads(raw.decode("utf-8"))

        def do_GET(self):
            parsed = urllib.parse.urlparse(self.path)
            path = parsed.path
            qs = urllib.parse.parse_qs(parsed.query)
            try:
                if path in ("/", "/index.html"):
                    with open(os.path.join(STATIC_DIR, "index.html"), "rb") as f:
                        self._send_bytes(f.read(), "text/html; charset=utf-8")
                    return
                if path.startswith("/static/"):
                    rel = path[len("/static/"):]
                    full = os.path.abspath(os.path.join(STATIC_DIR, rel))
                    if os.path.commonpath([os.path.abspath(STATIC_DIR), full]) != os.path.abspath(STATIC_DIR):
                        self._send_json({"ok": False, "error": "forbidden"}, 403)
                        return
                    if os.path.isfile(full):
                        ctype = mimetypes.guess_type(full)[0] or "application/octet-stream"
                        if full.endswith(".js"):
                            ctype = "application/javascript; charset=utf-8"
                        with open(full, "rb") as f:
                            self._send_bytes(f.read(), ctype)
                        return
                    self._send_json({"ok": False, "error": "not found"}, 404)
                    return

                if path == "/api/health":
                    self._send_json({"ok": True, "pid": os.getpid(), "ai_auto": scope.ai_auto})
                    return
                if path == "/api/state":
                    vid = scope.normalize_view_id(qs.get("view", ["main"])[0])
                    d = scope.state_dict(vid)
                    d["is_local"] = self._client_ip() in ("127.0.0.1", "::1")
                    d["presets"] = PRESETS
                    d["rate_var"] = getattr(scope, "target_hz", 0)
                    d["lan_ips"] = local_ip_addrs()
                    d["lan_enabled"] = scope.lan_enabled
                    d["port"] = scope.server_port
                    d["snap_sources"] = [{"key": s["key"], "short": s["short"], "label": s["label"], "unit": s["unit"]} for s in SNAP_SOURCES]
                    d["snap_supported"] = ("g_snap_data" in scope.symbols_info and "g_snap_cmd" in scope.symbols_info)
                    self._send_json({"ok": True, "result": d})
                    return
                if path == "/api/motor":
                    self._send_json({"ok": True, "result": scope.motor_status(force=("force" in qs))})
                    return
                if path == "/api/poll":
                    after = int(qs.get("after", ["0"])[0])
                    epoch = int(qs.get("epoch", ["0"])[0])
                    win = float(qs.get("win", ["0"])[0])
                    vid = scope.normalize_view_id(qs.get("view", ["main"])[0])
                    self._send_json({"ok": True, "result": scope.poll_data(after, epoch, win, vid=vid)})
                    return
                if path == "/api/symbols":
                    q = (qs.get("q", [""])[0] or "").lower()
                    limit = min(800, int(qs.get("limit", ["300"])[0]))
                    items = []
                    for name, s in scope.symbols_info.items():
                        if q and q not in name.lower():
                            continue
                        items.append({"name": name, "type": s.get("type", ""), "size": s.get("size", 0)})
                        if len(items) >= limit:
                            break
                    self._send_json({"ok": True, "result": items, "total": len(scope.symbols_info)})
                    return
                if path == "/api/replay_meta":
                    vid = scope.normalize_view_id(qs.get("view", ["main"])[0])
                    v = scope._view(vid)
                    with scope.lock:
                        if v.mode != "replay" or not v.replay:
                            self._send_json({"ok": True, "result": None})
                            return
                        t, data, choices = v.replay
                        self._send_json({"ok": True, "result": {"t": t, "choices": choices, "note": v.replay_note,
                                                               "channels": scope.channel_list_view(v.channels)}})
                    return
                if path == "/api/replay_series":
                    vid = scope.normalize_view_id(qs.get("view", ["main"])[0])
                    v = scope._view(vid)
                    names = qs.get("names", [""])[0].split(",") if qs.get("names") else []
                    with scope.lock:
                        if v.mode != "replay" or not v.replay:
                            self._send_json({"ok": False, "error": "not in replay"}, 400)
                            return
                        t, data, _choices = v.replay
                        self._send_json({"ok": True, "result": {"t": t, "series": {n: data[n] for n in names if n in data}}})
                    return
                if path == "/api/csv_files":
                    files = []
                    for d in (HERE, os.path.join(HERE, "ai_captures")):
                        if os.path.isdir(d):
                            for fn in os.listdir(d):
                                if fn.lower().endswith(".csv"):
                                    fp = os.path.join(d, fn)
                                    try:
                                        files.append((os.path.getmtime(fp), fp, fn))
                                    except OSError:
                                        pass
                    files.sort(key=lambda x: x[0], reverse=True)
                    self._send_json({"ok": True, "result": [{"label": fn, "path": fp} for _t, fp, fn in files[:12]]})
                    return
                if path == "/api/export.csv":
                    vid = scope.normalize_view_id(qs.get("view", ["main"])[0])
                    body = scope.export_csv_bytes(vid=vid)
                    self._send_bytes(body, "text/csv; charset=utf-8",
                                     {"Content-Disposition": "attachment; filename=jscope_export.csv"})
                    return
                self._send_json({"ok": False, "error": "not found"}, 404)
            except Exception as e:
                self._send_json({"ok": False, "error": "%s: %s" % (type(e).__name__, e)}, 500)

        def do_POST(self):
            parsed = urllib.parse.urlparse(self.path)
            path = parsed.path
            ip = self._client_ip()
            is_local = ip in ("127.0.0.1", "::1")
            try:
                body = self._read_json()
            except Exception as e:
                self._send_json({"ok": False, "error": "JSON 解析失败: %s" % e}, 400)
                return

            try:
                if path == "/api/ai":
                    if not is_local:
                        self._send_json({"ok": False, "error": "AI 接口仅允许本机回环访问"}, 403)
                        return
                    cmd = body.get("cmd", "")
                    args = body.get("args") or {}
                    prev_note_ts = scope.last_ai_ts
                    res = scope.execute(cmd, args, source="ai", client_ip=ip)
                    if cmd != "ping" and scope.last_ai_ts == prev_note_ts:
                        scope.note_ai(args.get("_label") or ("执行 %s" % cmd))
                    self._send_json({"ok": True, "result": res})
                    return

                if path == "/api/ui":
                    if not is_local:
                        self._send_json({"ok": False, "error": "局域网设备为只读模式"}, 403)
                        return
                    cmd = body.get("cmd", "")
                    args = body.get("args") or {}
                    res = scope.execute(cmd, args, source="ui", client_ip=ip)
                    self._send_json({"ok": True, "result": res})
                    return

                self._send_json({"ok": False, "error": "not found"}, 404)
            except PermissionError as e:
                self._send_json({"ok": False, "error": str(e), "denied": True}, 403)
            except Exception as e:
                self._send_json({"ok": False, "error": "%s: %s" % (type(e).__name__, e)}, 200)

    return Handler


def find_port(host, start_port, count=20):
    for p in range(start_port, start_port + count):
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            s.bind((host, p))
            s.close()
            return p
        except OSError:
            s.close()
    raise RuntimeError("端口 %d~%d 均被占用" % (start_port, start_port + count - 1))


def main():
    ap = argparse.ArgumentParser(description="JLinkScope Web Server")
    ap.add_argument("--port", type=int, default=8766)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--lan", action="store_true", help="监听 0.0.0.0 允许局域网设备只读访问")
    ap.add_argument("--ai-auto", action="store_true", help="启动即打开 AI AUTO 开关（允许 AI 写电机变量）")
    ap.add_argument("--selftest", action="store_true", help="不连硬件自检核心逻辑与 HTTP 接口")
    args = ap.parse_args()

    scope = WebScope(ai_auto=args.ai_auto)
    scope.lan_enabled = bool(args.lan)
    scope.server_port = None
    scope.win_s = 2.0
    scope.target_hz = 0
    scope.disp_mode = "分组显示"

    host = "0.0.0.0" if args.lan else args.host
    port = args.port if args.selftest else find_port(host, args.port)
    httpd = ThreadingHTTPServer((host, port), make_handler(scope, None))
    httpd.daemon_threads = True
    scope.server_port = port

    ep = {"port": port, "host": "127.0.0.1", "url": "http://127.0.0.1:%d" % port, "pid": os.getpid(), "kind": "web"}
    if not args.selftest:
        with open(ENDPOINT_FILE, "w", encoding="utf-8") as f:
            json.dump(ep, f, ensure_ascii=False, indent=2)

    t = threading.Thread(target=httpd.serve_forever, name="HttpServer", daemon=True)
    t.start()
    print("JLinkScope Web 已启动: http://127.0.0.1:%d  (AI_AUTO=%s, LAN=%s)" % (port, scope.ai_auto, args.lan), flush=True)

    if args.selftest:
        import urllib.request

        def http_get(path):
            with urllib.request.urlopen("http://127.0.0.1:%d%s" % (port, path), timeout=5) as r:
                return json.loads(r.read().decode("utf-8"))

        def http_post(path, obj):
            import urllib.error
            req = urllib.request.Request("http://127.0.0.1:%d%s" % (port, path),
                                         data=json.dumps(obj).encode("utf-8"),
                                         headers={"Content-Type": "application/json"}, method="POST")
            try:
                with urllib.request.urlopen(req, timeout=5) as r:
                    return json.loads(r.read().decode("utf-8"))
            except urllib.error.HTTPError as e:
                return json.loads(e.read().decode("utf-8"))

        try:
            assert http_get("/api/health")["ok"]
            r = http_post("/api/ai", {"cmd": "load_symbols", "args": {}})
            assert r["ok"] and r["result"]["count"] > 100, r
            # AI write blocked while ai_auto=False
            scope.is_connected = lambda: True  # mock only for permission gate ordering test
            w = http_post("/api/ai", {"cmd": "write", "args": {"name": "spd_ref", "value": 1600}})
            assert not w["ok"] and w.get("denied"), w
            http_post("/api/ui", {"cmd": "set_ai_auto", "args": {"enabled": True}})
            # replay offline test
            csv_path = os.path.join(HERE, "diag_3000_ovp32_1.csv")
            if os.path.isfile(csv_path):
                rp = http_post("/api/ui", {"cmd": "replay", "args": {"path": csv_path}})
                assert rp["ok"], rp
                meta = http_get("/api/replay_meta")["result"]
                assert meta and meta["t"], meta
                s = http_get("/api/replay_series?names=g_spd.speed_fb_rpm")["result"]
                assert len(s["series"]["g_spd.speed_fb_rpm"]) == len(meta["t"])
                http_post("/api/ui", {"cmd": "back_to_live", "args": {}})
            # set_channels in offline mode after back_to_live (symbols available)
            r = http_post("/api/ai", {"cmd": "set_channels", "args": {
                "channels": [{"name": "g_spd.speed_fb_rpm", "group": 1}],
                "titles": {"1": "转速 rpm"}}})
            assert r["ok"] and r["result"]["missing"] == [], r
            # multi-view isolation test (no hardware)
            r = http_post("/api/ui", {"cmd": "set_channels", "args": {
                "view_id": "subA", "channels": [{"name": "g_il.iq", "group": 1}],
                "titles": {"1": "子窗口A电流"}, "window_s": 0.5}})
            assert r["ok"] and len(r["result"]["channels"]) == 1, r
            st_main = http_get("/api/state")["result"]
            st_a = http_get("/api/state?view=subA")["result"]
            assert st_main["channels"][0]["name"] == "g_spd.speed_fb_rpm", st_main["channels"]
            assert st_a["channels"][0]["name"] == "g_il.iq" and abs(st_a["window_s"] - 0.5) < 1e-6, st_a
            assert abs(st_main["window_s"] - 2.0) < 1e-6, st_main["window_s"]
            assert "g_spd.speed_fb_rpm" in st_main["union_channels"] and "g_il.iq" in st_main["union_channels"]
            # view A replay while main stays live
            if os.path.isfile(csv_path):
                rp_a = http_post("/api/ui", {"cmd": "replay", "args": {"view_id": "subA", "path": csv_path}})
                assert rp_a["ok"], rp_a
                meta_a = http_get("/api/replay_meta?view=subA")["result"]
                assert meta_a and meta_a["t"], meta_a
                assert http_get("/api/replay_meta")["result"] is None
                bl = http_post("/api/ui", {"cmd": "back_to_live", "args": {"view_id": "subA"}})
                assert bl["ok"] and http_get("/api/state?view=subA")["result"]["channels"][0]["name"] == "g_il.iq"
            print("Multi-view selftest OK")

            # pure-function snapshot ring reorder & exact 62.5us timebase test
            slots_t = [{"key": "snap.c%d" % c, "short": "c%d" % c, "label": "c%d" % c, "unit": "A", "scale": 1.0} for c in range(4)]
            flat = [0] * (SNAP_N * 4)
            pre_exp = SNAP_N // 4
            wr_test, filled_test, post_test = 73, SNAP_N, SNAP_N - 1 - pre_exp
            for k in range(filled_test):
                ri = (wr_test + k) % SNAP_N
                for c in range(4):
                    flat[ri * 4 + c] = 1000 + k * 4 + c
            raw_t = struct.pack("<%dh" % len(flat), *flat)
            tt, dd, tidx, dt_s, _st = decode_snap_ring(raw_t, filled_test, wr_test, post_test, 1, slots_t)
            assert len(tt) == SNAP_N and tidx == pre_exp and abs(dt_s - 0.0000625) < 1e-12
            assert tt[pre_exp] == 0.0 and abs(tt[pre_exp + 1] - 0.0000625) < 1e-12 and abs(tt[0] + pre_exp * 0.0000625) < 1e-12
            assert all(dd["snap.c0"][k] == 1000 + k * 4 and dd["snap.c3"][k] == 1003 + k * 4 for k in range(SNAP_N)), "ring reorder mismatch"
            # partial-filled ring (wr=65, filled=65, post=0) -> oldest at index 0
            flat2 = [0] * (SNAP_N * 4)
            for k in range(65):
                for c in range(4):
                    flat2[k * 4 + c] = 500 + k
            tt2, dd2, tidx2, _dt2, _s2 = decode_snap_ring(struct.pack("<%dh" % len(flat2), *flat2), 65, 65, 0, 2, slots_t)
            assert tidx2 == 64 and abs(tt2[64] - 0.0) < 1e-12 and abs(tt2[63] + 0.000125) < 1e-12
            assert dd2["snap.c0"][0] == 500 and dd2["snap.c0"][64] == 564
            print("Snapshot decode selftest OK")

            idx = os.path.join(STATIC_DIR, "index.html")
            if os.path.isfile(idx):
                with urllib.request.urlopen("http://127.0.0.1:%d/" % port, timeout=5) as resp:
                    html = resp.read().decode("utf-8")
                    assert "AI AUTO" in html
            print("Web selftest OK")
        finally:
            httpd.shutdown()
        return

    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        httpd.shutdown()
        try:
            scope.worker.submit(scope.worker.disconnect_jlink).result(timeout=3)
        except Exception:
            pass
        scope.worker.close_async()
        try:
            if os.path.isfile(ENDPOINT_FILE):
                os.remove(ENDPOINT_FILE)
        except Exception:
            pass


if __name__ == "__main__":
    main()
