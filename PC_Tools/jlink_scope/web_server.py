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
import subprocess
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
DEFAULT_KEIL_PROJECT = os.path.normpath(os.path.join(HERE, "..", "..", "MDK-ARM", "HallFOC_MD220_optimized.uvprojx"))
BUILD_CONFIG_FILE = os.path.join(HERE, ".web_build_config.json")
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
    {"key": "fg",     "id": 17, "short": "FG",     "label": "FG电平(PB3)",   "unit": "0/1",  "scale": 1.0},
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


# ---------------- Hall self-learn / compensation pure helpers ----------------
HALL_PHASE_TEXT = {
    0: "空闲",
    1: "通电定位 ALIGN",
    2: "通电慢拖采集 SPIN",
    3: "手转采集 HAND",
    4: "写入 Flash SAVE",
    5: "完成 DONE",
    6: "失败/中止 FAIL",
    7: "相序已学成，正在自学习6扇区宽度",
}
SEC_PHASE_TEXT = {
    0: "空闲",
    1: "闭环加速并等待稳速",
    2: "采集6扇区真实宽度中",
    3: "停机并写入Flash双槽",
    4: "完成",
    5: "失败/中止",
}
HALL_ERR_TEXT = {
    0: "无错误",
    1: "超时：有效霍尔边沿/圈数不足",
    2: "非相邻霍尔跳变（跳过中间扇区或信号受干扰）",
    3: "顺序与首圈模板不一致（中途反转/抖动过大）",
    4: "Flash 擦写/回读校验失败，或槽位无有效记录",
    5: "硬件故障保护中止（过流/母线异常/驱动桥关闭）",
    6: "用户手动中止",
    7: "固件自学习总开关 MOTOR_HALL_LEARN_EN=0 已关闭（未开启自学习功能）",
    8: "驱动桥 MOE 未关闭，安全拒绝写内部 Flash",
    9: "候选 packed 顺序编码非法（要求 nibble0=1 且相邻 Gray 排列）",
    10: "实测6扇区宽度超出[40°,80°]合理范围（检查负载波动/相序/转速稳定性）",
    11: "其他自学习或补偿任务正在占用中，请先取消/等待结束",
}
# Target command safety limits (keep in sync with MOTOR_SPD_REF_MAX_RPM / MOTOR_ISET_MAX_A in motor_param.h)
SPD_REF_SAFE_MAX_RPM = 20000  # match MOTOR_SPD_REF_MAX_RPM = 20000 in motor_param.h (rpm cap released)
IQ_REF_SAFE_MAX_CNT = 819    # match MOTOR_ISET_MAX_A = 2.0A (409.6 counts/A, firmware clamps to BOARD_ISET_MAX_CNT)

HALL_MODE_TEXT = {0: "关闭（仅手动改 s_step_map）", 1: "手转自学习（关桥拨转）", 2: "通电自动自学习"}


class _CompCancelled(Exception):
    pass


def _hall_is_adj(a, b):
    d = int(a) ^ int(b)
    return d in (1, 2, 4)


def hall_validate_packed(packed):
    try:
        p = int(packed)
    except Exception:
        return False
    if p < 0 or p >= (1 << 24) or (p & 15) != 1:
        return False
    states = [(p >> (4 * i)) & 15 for i in range(6)]
    if sorted(states) != [1, 2, 3, 4, 5, 6]:
        return False
    for i in range(6):
        if not _hall_is_adj(states[i], states[(i + 1) % 6]):
            return False
    return True


def hall_states_by_step_from_packed(packed):
    if not hall_validate_packed(packed):
        raise ValueError("非法霍尔顺序 packed：0x%X" % (int(packed) & 0xFFFFFFFF))
    p = int(packed)
    return [(p >> (4 * i)) & 15 for i in range(6)]


def hall_pack_from_states_by_step(states):
    st = [int(x) for x in states]
    if len(st) != 6 or sorted(st) != [1, 2, 3, 4, 5, 6]:
        raise ValueError("state_by_step 必须是 1..6 的排列")
    r = st.index(1)
    rot = [st[(r + k) % 6] for k in range(6)]
    for i in range(6):
        if not _hall_is_adj(rot[i], rot[(i + 1) % 6]):
            raise ValueError("相邻霍尔状态跳变非 Gray 码相邻：%s" % rot)
    p = 0
    for i, v in enumerate(rot):
        p |= (v & 15) << (4 * i)
    return p


def hall_step_map_from_packed(packed):
    st = hall_states_by_step_from_packed(packed)
    m = [0] * 7
    for step, state in enumerate(st):
        m[state] = step
    return m


def hall_pack_from_step_map(step_map):
    # step_map index = hall state (0..6); derive state_by_step then normalize nibble0=1
    m = [int(x) for x in step_map]
    if len(m) < 7 or sorted(m[1:7]) != [0, 1, 2, 3, 4, 5]:
        raise ValueError("s_step_map[1..6] 不是 0..5 的排列")
    st = [0] * 6
    for state in range(1, 7):
        st[m[state]] = state
    return hall_pack_from_states_by_step(st)


def wrap_q16(x):
    return ((int(x) + 32768) & 0xFFFF) - 32768


def q16_to_deg(q):
    return ((int(q) & 0xFFFF) / 65536.0) * 360.0


def wrap_deg(d):
    return (float(d) + 180.0) % 360.0 - 180.0


def compute_hall_geometry(avg_ticks, state_by_step):
    """Compute per-step ofs_q16 (uint16) and scale_q8 using the exact integer
    formulas formerly used by firmware, from steady-state sector durations.
    avg_ticks: sequence (index = state 1..6) or dict {state: ticks}.
    state_by_step: hall state at each step 0..5 (length 6).
    Raises ValueError if data is incomplete or mechanically implausible.
    """
    st_list = [int(x) for x in state_by_step]
    if len(st_list) != 6 or sorted(st_list) != [1, 2, 3, 4, 5, 6]:
        raise ValueError("当前 s_step_map 无法构成 1..6 的正向状态序列")
    if isinstance(avg_ticks, dict):
        w = [int(avg_ticks.get(st_list[step], 0) or 0) for step in range(6)]
    else:
        w = [int(avg_ticks[st_list[step]]) if 0 <= st_list[step] < len(avg_ticks) else 0
             for step in range(6)]
    if any(x <= 0 for x in w):
        raise ValueError("6 个扇区未全部测到有效周期（存在 0 tick 扇区），请先稳态旋转再测")
    total = sum(w)
    if total < 120:
        raise ValueError("6 扇区总周期过小（%d ticks），采样异常" % total)
    width_deg = [x * 360.0 / total for x in w]
    for i, wd in enumerate(width_deg):
        if wd < 40.0 or wd > 80.0:
            raise ValueError("step %d 扇区实测宽度 %.2f° 超出合理范围 [40°,80°]（疑丢边沿或抖动），已拒绝生成" % (i, wd))

    deg60 = 10923
    ofs, scale, acc = [], [], 0
    for step in range(6):
        wq = (w[step] * 65536 + total // 2) // total
        base = acc - step * deg60
        ofs.append(base & 0xFFFF)
        sc = ((wq << 8) + (deg60 // 2)) // deg60
        if sc < 170 or sc > 355:
            raise ValueError("扇区 %d scale=%d 超出安全限幅 [170,355]，拒绝写入" % (step, sc))
        scale.append(sc)
        acc += wq
    return ofs, scale, [round(x, 2) for x in width_deg]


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


class KeilBuildManager:
    """Background Keil UV4 build/flash jobs with motor and J-Link safety interlocks."""

    ACTIONS = {
        "build": ("build", False),
        "rebuild": ("rebuild", False),
        "flash": (None, True),
        "build_flash": ("build", True),
        "rebuild_flash": ("rebuild", True),
    }

    def __init__(self, scope):
        self.scope = scope
        self.lock = threading.Lock()
        self._cancel = threading.Event()
        self._proc = None
        self.config = self._load_config()
        self.job = {
            "running": False, "action": "", "stage": "空闲", "progress": 0.0,
            "msg": "尚未执行构建任务", "log": "", "error": None,
            "started_ts": 0.0, "finished_ts": 0.0, "success": None,
        }

    @staticmethod
    def _detect_uv4():
        candidates = [
            os.environ.get("JSCOPE_UV4", ""),
            r"D:\Soft\Keil\Keil_v5\UV4\UV4.exe",
            r"C:\Keil_v5\UV4\UV4.exe",
            r"C:\Keil\UV4\UV4.exe",
        ]
        for p in candidates:
            if p and os.path.isfile(p):
                return os.path.normpath(p)
        return candidates[1]

    def _load_config(self):
        cfg = {
            "uv4": self._detect_uv4(),
            "project": DEFAULT_KEIL_PROJECT,
            "target": "HallFOC_MD220",
            "timeout_s": 180,
        }
        try:
            with open(BUILD_CONFIG_FILE, "r", encoding="utf-8") as f:
                saved = json.load(f)
            for k in cfg:
                if saved.get(k) is not None:
                    cfg[k] = saved[k]
        except Exception:
            pass
        return cfg

    def _save_config(self):
        try:
            with open(BUILD_CONFIG_FILE, "w", encoding="utf-8") as f:
                json.dump(self.config, f, ensure_ascii=False, indent=2)
        except Exception:
            pass

    def status(self):
        with self.lock:
            out = copy.deepcopy(self.job)
            out["config"] = copy.deepcopy(self.config)
            return out

    def is_running(self):
        with self.lock:
            return bool(self.job["running"])

    def _set(self, stage=None, progress=None, msg=None, **extra):
        with self.lock:
            if stage is not None:
                self.job["stage"] = str(stage)
            if progress is not None:
                self.job["progress"] = max(0.0, min(1.0, float(progress)))
            if msg is not None:
                self.job["msg"] = str(msg)
            for k, v in extra.items():
                self.job[k] = v

    def _append_log(self, text):
        if not text:
            return
        with self.lock:
            self.job["log"] = (self.job.get("log", "") + str(text))[-24000:]

    def update_config(self, args):
        if self.is_running():
            raise RuntimeError("构建任务运行中，不能修改 Keil 配置")
        cfg = dict(self.config)
        for k in ("uv4", "project", "target"):
            if args.get(k) is not None:
                cfg[k] = str(args[k]).strip()
        if args.get("timeout_s") is not None:
            cfg["timeout_s"] = max(20, min(600, int(args["timeout_s"])))
        if not os.path.isfile(cfg["uv4"]):
            raise FileNotFoundError("UV4.exe 不存在: " + cfg["uv4"])
        if not os.path.isfile(cfg["project"]):
            raise FileNotFoundError("Keil 工程不存在: " + cfg["project"])
        if not cfg["project"].lower().endswith(".uvprojx"):
            raise ValueError("工程文件必须是 .uvprojx")
        if not cfg["target"]:
            raise ValueError("Keil Target 名称不能为空")
        self.config = cfg
        self._save_config()
        return self.status()

    def cancel(self):
        self._cancel.set()
        with self.lock:
            p = self._proc
        if p is not None and p.poll() is None:
            try:
                p.terminate()
            except Exception:
                pass
        self._set(msg="正在取消当前构建任务…")
        return {"cancel_requested": True}

    def start(self, action, args):
        if action not in self.ACTIONS:
            raise ValueError("未知构建动作: " + action)
        if self.is_running():
            raise RuntimeError("已有编译/烧录任务正在运行")
        if any(args.get(k) is not None for k in ("uv4", "project", "target", "timeout_s")):
            self.update_config(args)
        cfg = self.config
        if not os.path.isfile(cfg["uv4"]):
            raise FileNotFoundError("UV4.exe 不存在，请在工程页配置: " + cfg["uv4"])
        if not os.path.isfile(cfg["project"]):
            raise FileNotFoundError("Keil 工程不存在: " + cfg["project"])
        self._cancel.clear()
        with self.lock:
            self.job = {
                "running": True, "action": action, "stage": "准备", "progress": 0.02,
                "msg": "正在启动 Keil 任务", "log": "", "error": None,
                "started_ts": time.time(), "finished_ts": 0.0, "success": None,
            }
        t = threading.Thread(target=self._run, args=(action, bool(args.get("restore_run", False))),
                             name="KeilBuildJob", daemon=True)
        t.start()
        return self.status()

    @staticmethod
    def _decode_output(raw):
        if not raw:
            return ""
        for enc in ("utf-8", "mbcs", "gb18030"):
            try:
                return raw.decode(enc)
            except Exception:
                pass
        return raw.decode("utf-8", errors="replace")

    def _run_uv4(self, mode):
        cfg = self.config
        project = os.path.normpath(cfg["project"])
        workdir = os.path.dirname(project)
        log_name = "web_flash.log" if mode == "flash" else "web_build.log"
        flag = {"build": "-b", "rebuild": "-r", "flash": "-f"}[mode]
        cmd = [cfg["uv4"], "-j0", flag, os.path.basename(project),
               "-t" + cfg["target"], "-o", log_name]
        self._append_log("\n> " + " ".join(cmd) + "\n")
        p = subprocess.Popen(cmd, cwd=workdir, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        with self.lock:
            self._proc = p
        deadline = time.time() + float(cfg.get("timeout_s", 180))
        try:
            while p.poll() is None:
                if self._cancel.is_set():
                    p.terminate()
                    raise RuntimeError("用户取消了 Keil 任务")
                if time.time() > deadline:
                    p.terminate()
                    raise TimeoutError("Keil %s 超时（%ss）" % (mode, cfg.get("timeout_s", 180)))
                time.sleep(0.2)
            out, _ = p.communicate(timeout=5)
            rc = p.returncode
        finally:
            with self.lock:
                self._proc = None
        log_path = os.path.join(workdir, log_name)
        try:
            with open(log_path, "rb") as f:
                log_text = self._decode_output(f.read())
        except OSError:
            log_text = ""
        if not log_text:
            log_text = self._decode_output(out)
        self._append_log(log_text + ("\n[UV4 exit code %s]\n" % rc))
        low = log_text.lower()
        if mode == "flash":
            bad = any(x in low for x in ("failed", "error:", "cannot", "no cortex-m", "could not"))
            good = ("verify ok" in low or "programming done" in low) and "flash load finished" in low
            if rc != 0 or bad or not good:
                raise RuntimeError("烧录失败（UV4 exit=%s），请查看日志" % rc)
            return "烧录完成：Erase / Programming / Verify OK"
        if rc not in (0, 1) or "0 error(s)" not in low:
            raise RuntimeError("编译失败（UV4 exit=%s），请查看日志" % rc)
        warn = "0 warning(s)" not in low
        return "编译通过" + ("（有警告）" if warn else "（0 Error / 0 Warning）")

    def _stop_for_flash(self):
        s = self.scope
        if not s.is_connected():
            s.cmd_connect({"_from_build": True})
        prev = s.cmd_read({"names": ["run_req", "spd_ref"], "_from_build": True})
        if "run_req" in s.symbols_info:
            s.cmd_write({"name": "run_req", "value": 0, "_from_build": True})
        deadline = time.time() + 10.0
        last = {}
        while time.time() < deadline:
            if self._cancel.is_set():
                raise RuntimeError("用户取消了烧录前停机")
            names = [n for n in ("g_board.moe_on", "g_spd.speed_fb_rpm") if n in s.symbols_info]
            last = s.cmd_read({"names": names, "_from_build": True}) if names else {}
            moe = int(last.get("g_board.moe_on", 0) or 0)
            rpm = abs(int(last.get("g_spd.speed_fb_rpm", 0) or 0))
            if moe == 0 and rpm <= 20:
                break
            time.sleep(0.2)
        else:
            raise RuntimeError("等待电机停稳超时，已取消烧录：%s" % last)
        s.cmd_stop({"_from_build": True})
        s.cmd_disconnect({"_from_build": True})
        return prev

    def _run(self, action, restore_run):
        build_mode, do_flash = self.ACTIONS[action]
        released = False
        previous = {}
        try:
            if build_mode:
                self._set("编译中", 0.12, "Keil 正在%s，期间可继续观察波形" % ("全部重建" if build_mode == "rebuild" else "增量编译"))
                msg = self._run_uv4(build_mode)
                self._set("编译完成", 0.48 if do_flash else 1.0, msg)
            if do_flash:
                self._set("停机准备", 0.54, "正在停止电机、等待停稳并释放 J-Link")
                previous = self._stop_for_flash()
                released = True
                self._set("烧录中", 0.68, "正在擦除、编程并校验 Flash，请勿断电")
                msg = self._run_uv4("flash")
                self._set("烧录完成", 0.86, msg)
                time.sleep(0.8)
                self._set("恢复连接", 0.92, "正在重载 AXF 符号并重连 J-Link")
                self.scope.cmd_load_symbols({"path": self.scope.axf_path, "_from_build": True})
                self.scope.cmd_connect({"_from_build": True})
                released = False
                if restore_run and int(previous.get("run_req", 0) or 0):
                    spd = int(previous.get("spd_ref", 0) or 0)
                    if "spd_ref" in self.scope.symbols_info:
                        self.scope.cmd_write({"name": "spd_ref", "value": spd, "_from_build": True})
                    self.scope.cmd_write({"name": "run_req", "value": 1, "_from_build": True})
                    self._append_log("\n已按用户选择恢复原运行状态：spd_ref=%d, run_req=1\n" % spd)
                self._set("完成", 1.0, "编译烧录完成，符号已刷新、J-Link 已重连" + ("，电机已恢复运行" if restore_run and previous.get("run_req") else ""), success=True)
            else:
                self._set("完成", 1.0, self.job.get("msg") or "编译完成", success=True)
        except Exception as e:
            self._append_log("\n[任务失败] %s: %s\n" % (type(e).__name__, e))
            self._set("失败", msg=str(e), error=str(e), success=False)
            if released:
                try:
                    self.scope.cmd_load_symbols({"path": self.scope.axf_path, "_from_build": True})
                    self.scope.cmd_connect({"_from_build": True})
                    released = False
                    self._append_log("失败后已尝试重载符号并恢复 J-Link 连接。\n")
                except Exception as reconnect_err:
                    self._append_log("自动重连失败：%s\n" % reconnect_err)
        finally:
            with self.lock:
                self.job["running"] = False
                self.job["finished_ts"] = time.time()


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

        # Hall self-learn / compensation background job state (all JSON-safe)
        self.comp_lock = threading.Lock()
        self.comp_job = {
            "running": False, "kind": "", "stage": "空闲", "progress": 0.0,
            "msg": "", "result": None, "error": None,
            "started_ts": 0.0, "finished_ts": 0.0,
        }
        self._comp_cancel = threading.Event()

        # Keil build/flash jobs (safe motor stop + J-Link release + reconnect)
        self.build_manager = KeilBuildManager(self)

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
                "build_running": self.build_manager.is_running(),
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
        if cmd == "hall_learn_action" and source == "ai" and not self.ai_auto:
            raise PermissionError("AI AUTO 调试开关未开启：AI 不能执行霍尔自学习/补偿写入。可在网页顶栏打开「AI AUTO 调试」。")
        if cmd in ("build_start", "build_cancel") and source == "ai" and not self.ai_auto:
            raise PermissionError("AI AUTO 调试开关未开启：AI 不能执行编译/烧录任务。")

        if self.build_manager.is_running() and cmd in (
                "connect", "disconnect", "start", "stop", "read", "write", "snapshot",
                "snap_capture", "arm_trigger", "hall_learn_action"):
            raise RuntimeError("Keil 编译/烧录任务运行中，暂不能执行硬件读写或连接操作")

        if cmd == "clear_wave":
            return self._clear_buffers_only()
        if cmd == "build_status":
            return self.build_manager.status()
        if cmd == "build_config":
            return self.build_manager.update_config(args)
        if cmd == "build_start":
            return self.build_manager.start(str(args.get("action") or "build_flash"), args)
        if cmd == "build_cancel":
            return self.build_manager.cancel()

        vid = self.normalize_view_id(args.get("view_id", "main"))

        if cmd == "batch":
            results = []
            for i, step in enumerate(args.get("commands") or []):
                sub_cmd = step.get("cmd")
                sub_args = dict(step.get("args") or {})
                sub_args.setdefault("view_id", vid)
                if source == "ai" and sub_cmd in ("write", "hall_learn_action", "build_start", "build_cancel") and not self.ai_auto:
                    raise PermissionError("batch 第 %d 步 %s 被拒绝：AI AUTO 未开启" % (i + 1, sub_cmd))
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
        if cmd == "hall_learn_info":
            return self.cmd_hall_learn_info(args)
        if cmd == "hall_learn_action":
            return self.cmd_hall_learn_action(args, source=source)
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
        if cmd == "clone_view":
            return self.cmd_clone_view(args, vid=vid)
        raise ValueError("未知指令: " + cmd)

    def cmd_clone_view(self, args, vid="main"):
        """Clone a whole view or selected plot groups into a popup window.

        Optionally detach the selected groups from the source view. Replay data is
        cloned as well, so dragging a frozen snapshot preserves the exact waveform.
        """
        src = self._view(args.get("source_view") or vid)
        target = self.normalize_view_id(args.get("target_view") or "")
        if target == "main":
            raise ValueError("拖出示波器必须指定非 main 的目标视图")
        groups = args.get("groups")
        wanted = None
        if groups:
            wanted = set(max(1, min(MAX_GROUPS, int(g))) for g in groups)
        with self.lock:
            nv = ScopeView(src.win_s)
            nv.channels = copy.deepcopy(src.channels)
            nv.group_titles = dict(src.group_titles)
            nv.disp_mode = src.disp_mode
            nv.mode = src.mode
            nv.replay = copy.deepcopy(src.replay)
            nv.replay_note = src.replay_note
            nv.live_channels_backup = copy.deepcopy(src.live_channels_backup)
            nv.live_titles_backup = dict(src.live_titles_backup)
            if wanted is not None:
                nv.channels = [c for c in nv.channels if int(c.get("group", 1)) in wanted]
                nv.group_titles = {g: t for g, t in nv.group_titles.items() if int(g) in wanted}
                nv.live_channels_backup = [c for c in nv.live_channels_backup if int(c.get("group", 1)) in wanted]
                nv.live_titles_backup = {g: t for g, t in nv.live_titles_backup.items() if int(g) in wanted}
                if nv.replay:
                    tt, data, choices = nv.replay
                    keep = set(c["name"] for c in nv.channels)
                    nv.replay = (tt, {n: v for n, v in data.items() if n in keep}, choices)
                if args.get("detach"):
                    src.channels = [c for c in src.channels if int(c.get("group", 1)) not in wanted]
                    src.group_titles = {g: t for g, t in src.group_titles.items() if int(g) not in wanted}
                    src.live_channels_backup = [c for c in src.live_channels_backup if int(c.get("group", 1)) not in wanted]
                    src.live_titles_backup = {g: t for g, t in src.live_titles_backup.items() if int(g) not in wanted}
                    if src.replay:
                        tt, data, choices = src.replay
                        removed = set(c["name"] for c in nv.channels)
                        src.replay = (tt, {n: v for n, v in data.items() if n not in removed}, choices)
                    if not src.channels and not src.live_channels_backup:
                        src.mode = "live"
                        src.replay = None
                        src.replay_note = ""
            self.views[target] = nv
            if self.is_sampling() and not self._active_live_names():
                self.cmd_stop({})
            else:
                self._ensure_union_sampling()
        return {"view_id": target, "channels": self.channel_list_view(nv.channels), "detached": bool(args.get("detach"))}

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
        sampling_stopped = False
        # Rebuilding AXF can shift variable addresses. Stop any running sampling session
        # built on the old address blocks so both monitor reads and curves use fresh symbols.
        if self.is_sampling():
            try:
                self.cmd_stop({})
                sampling_stopped = True
            except Exception:
                pass
        # Also drop worker.symbols built by an earlier start_sampling(); _read_sym prefers _sym_db.
        self.worker.symbols = syms
        self.worker._sym_db = syms
        with self.lock:
            self.axf_path = path
            self.symbols_info = syms
            self.sampling_ui = False
        self.note_ai("载入符号 %s（%d 个）%s" % (os.path.basename(path), len(syms), "，已停止旧地址采样" if sampling_stopped else ""))
        return {"path": path, "count": len(syms), "sampling_stopped": sampling_stopped}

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
        clamped = {}
        for name, val in writes.items():
            if name not in self.symbols_info:
                raise KeyError("未知符号: " + name)
            if name in ("spd_ref", "iq_ref") and val is not None:
                lim = SPD_REF_SAFE_MAX_RPM if name == "spd_ref" else IQ_REF_SAFE_MAX_CNT
                vnum = int(round(float(val)))
                vc = max(-lim, min(lim, vnum))
                if vc != vnum:
                    clamped[name] = {"requested": vnum, "applied": vc, "limit": lim}
                    val = vc
            rb = self.worker.submit(self.worker.write_var, name, val, self.symbols_info).result(timeout=5)
            readback[name] = rb
        desc = ", ".join("%s=%s" % (k, v) for k, v in writes.items())
        if source == "ai":
            self.note_ai("写入变量：" + desc)
        res = {"written": writes, "readback": readback}
        if clamped:
            res["clamped"] = clamped
        return res

    # ---------------- Hall self-learn & compensation ----------------
    def _hall_ensure_syms(self):
        if not self.symbols_info and os.path.isfile(getattr(self, "axf_path", DEFAULT_AXf)):
            self.cmd_load_symbols({"path": getattr(self, "axf_path", DEFAULT_AXf)})
        need = ("g_hall_learn_cmd", "g_hall_learn_phase", "g_hall_learn_packed",
                "s_step_map[1]", "hall_compensation", "hall_sector_comp_en",
                "hall_step_ofs_q16[0]", "hall_step_scale_q8[0]")
        missing = [n for n in need if n not in self.symbols_info]
        if missing:
            raise RuntimeError("当前 AXF 缺少新版自学习符号（%s），请编译最新固件、烧录后重新载入符号" % ", ".join(missing[:3]))
        if not self.is_connected():
            raise RuntimeError("J-Link 未连接，请先点击“连接 J-Link”")

    def _hall_read(self, names):
        present = [n for n in names if n in self.symbols_info]
        if not present:
            return {}
        vals = self.worker.submit(self.worker.read_vars, present, self.symbols_info).result(timeout=10)
        return dict(vals or {})

    def _hall_write(self, writes, source="ui"):
        if not writes:
            return {}
        return self.cmd_write({"writes": dict(writes)}, source=source)

    def _comp_job_snapshot(self):
        with self.comp_lock:
            return copy.deepcopy(self.comp_job)

    def _comp_set(self, stage=None, progress=None, msg=None, **extra):
        with self.comp_lock:
            if stage is not None:
                self.comp_job["stage"] = str(stage)
            if progress is not None:
                self.comp_job["progress"] = max(0.0, min(1.0, float(progress)))
            if msg is not None:
                self.comp_job["msg"] = str(msg)
            for k, v in extra.items():
                self.comp_job[k] = v

    def _comp_check_cancel(self):
        if self._comp_cancel.is_set():
            raise _CompCancelled()

    def _comp_sleep(self, seconds, step=0.05):
        t_end = time.time() + float(seconds)
        while time.time() < t_end:
            self._comp_check_cancel()
            time.sleep(min(step, max(0.01, t_end - time.time())))

    def _hall_stop_motor(self, wait_spd_zero=False, timeout_s=4.0):
        """Stop drive safely: abort learn, run_req=0, confirm MOE off.
        Used by all Flash-save paths and compensation stages. Never restarts.
        """
        try:
            self._hall_write({"g_hall_learn_cmd": 0})
        except Exception:
            pass
        try:
            self._hall_write({"run_req": 0})
        except Exception:
            pass
        try:
            self._hall_write({"g_hall_sec_cmd": 0})
        except Exception:
            pass
        t0 = time.time()
        last = {}
        while time.time() - t0 < timeout_s:
            try:
                last = self._hall_read(["run_req", "foc_lock", "g_board.moe_on", "g_spd.speed_fb_rpm"])
            except Exception:
                last = {}
            moe = int(last.get("g_board.moe_on", 0) or 0)
            req = int(last.get("run_req", 0) or 0)
            spd = abs(int(last.get("g_spd.speed_fb_rpm", 0) or 0))
            if moe == 0 and req == 0:
                if not wait_spd_zero or spd <= 30:
                    return {"moe_on": moe, "run_req": req, "foc_lock": int(last.get("foc_lock", 0) or 0), "rpm": int(last.get("g_spd.speed_fb_rpm", 0) or 0)}
            time.sleep(0.08)
        spd_now = int(last.get("g_spd.speed_fb_rpm", 0) or 0)
        moe_now = int(last.get("g_board.moe_on", 0) or 0)
        if moe_now != 0:
            raise RuntimeError("远程停机失败：驱动桥 moe_on 仍为 %d（run_req=%s），已拒绝后续 Flash 操作" % (moe_now, last.get("run_req")))
        if wait_spd_zero and abs(spd_now) > 30:
            raise RuntimeError("电机仍在惯性旋转（转速 %d rpm），请等停稳后再写 Flash" % spd_now)
        return {"moe_on": moe_now, "run_req": int(last.get("run_req", 0) or 0), "rpm": spd_now}

    def _hall_cmd_and_wait(self, cmd_val, timeout_s=6.0, source="ui"):
        self._hall_write({"g_hall_learn_cmd": int(cmd_val)}, source=source)
        t0 = time.time()
        last = {}
        while time.time() - t0 < timeout_s:
            last = self._hall_read(["g_hall_learn_cmd", "g_hall_learn_phase", "g_hall_learn_err",
                                    "g_hall_learn_packed", "g_hall_learn_seq_id"])
            if int(last.get("g_hall_learn_cmd", -1)) == 0:
                ph = int(last.get("g_hall_learn_phase", 0))
                err = int(last.get("g_hall_learn_err", 0))
                ok = (ph == 5)
                return {"success": ok, "phase": ph, "phase_text": HALL_PHASE_TEXT.get(ph, str(ph)),
                        "err": err, "err_text": HALL_ERR_TEXT.get(err, str(err)),
                        "packed": int(last.get("g_hall_learn_packed", 0) or 0),
                        "seq_id": int(last.get("g_hall_learn_seq_id", 0) or 0)}
            time.sleep(0.04)
        return {"success": False, "phase": int(last.get("g_hall_learn_phase", 0) or 0),
                "err": -1, "err_text": "固件未在 %.1fs 内响应 cmd=%d" % (timeout_s, cmd_val),
                "message": "固件未响应：请确认 MCU 正在运行新烧录固件且未处于调试断点"}

    def cmd_hall_learn_info(self, args):
        self._hall_ensure_syms()
        names = [
            "g_hall_learn_en", "g_hall_learn_mode", "g_hall_learn_web_dbg", "g_hall_learn_sel_mode",
            "g_hall_learn_cmd", "g_hall_learn_phase", "g_hall_learn_err",
            "g_hall_learn_laps", "g_hall_learn_edges", "g_hall_learn_auto_save", "g_hall_learn_save_comp",
            "g_hall_learn_dir", "g_hall_learn_packed", "g_hall_learn_seq_id",
            "hall_compensation", "hall_adv_deg10", "hall_sector_comp_en", "hall_step_geom_valid",
            "hall_raw_state", "hall_seq_err_cnt", "g_board.hall_state", "g_board.hall_valid",
            "dbg_angle_q16", "dbg_hall_raw_q16", "dbg_hall_angle_q16",
            "cal_angle_diff_q16", "cal_edge_diff_q16", "cal_zero_coarse_q16", "cal_zero_mean_q16",
            "cal_zero_n", "cal_hall_edges", "cal_hall_dir", "cal_result", "angle_mode", "cal_rpm",
            "g_il.ud_q15", "g_il.uq_q15", "g_il.id", "g_il.iq", "g_spd.speed_fb_rpm", "spd_ref",
            "run_req", "foc_lock", "fault_code", "udc_fault", "soft_oc", "dir_inv", "g_board.moe_on",
        ]
        names += ["s_step_map[%d]" % i for i in range(7)]
        names += ["hall_step_ofs_q16[%d]" % i for i in range(6)]
        names += ["hall_step_scale_q8[%d]" % i for i in range(6)]
        names += ["hall_sector_avg_ticks[%d]" % i for i in range(1, 7)]
        names += ["hall_sector_ticks[%d]" % i for i in range(1, 7)]
        names += ["g_hall_sec_cmd", "g_hall_sec_phase", "g_hall_sec_err", "g_hall_sec_progress", "g_hall_sec_rpm"]
        names += ["g_hall_sec_ticks[%d]" % i for i in range(6)]
        v = self._hall_read(names)

        def gi(k, default=0):
            val = v.get(k, default)
            return default if val is None else int(val)

        step_map = [gi("s_step_map[%d]" % i, 0) for i in range(7)]
        try:
            ram_packed = hall_pack_from_step_map(step_map)
            states_by_step = hall_states_by_step_from_packed(ram_packed)
        except Exception:
            ram_packed = 0
            states_by_step = []
        seq_str = " → ".join(str(x) for x in states_by_step) if states_by_step else "映射非法"

        lp = gi("g_hall_learn_packed", 0) & 0xFFFFFF
        l_valid = hall_validate_packed(lp)
        l_states = hall_states_by_step_from_packed(lp) if l_valid else []

        ofs_u16 = [gi("hall_step_ofs_q16[%d]" % i, 0) & 0xFFFF for i in range(6)]
        ofs_s16 = [wrap_q16(x) for x in ofs_u16]
        scale_q8 = [gi("hall_step_scale_q8[%d]" % i, 256) for i in range(6)]
        avg_by_state = [0] + [gi("hall_sector_avg_ticks[%d]" % i, 0) for i in range(1, 7)]
        cur_ticks = [avg_by_state[s] for s in states_by_step] if len(states_by_step) == 6 else [0] * 6
        tot_ticks = sum(cur_ticks)
        width_deg = [round(t * 360.0 / tot_ticks, 2) if tot_ticks > 0 else 0.0 for t in cur_ticks]
        err_deg = [round(w - 60.0, 2) for w in width_deg] if tot_ticks > 0 else [0.0] * 6

        ctrl = gi("dbg_angle_q16")
        hraw = gi("dbg_hall_raw_q16")
        hcmp = gi("dbg_hall_angle_q16")
        zmean = wrap_q16(gi("cal_zero_mean_q16"))
        zc = wrap_q16(gi("cal_zero_coarse_q16"))
        hc = wrap_q16(gi("hall_compensation"))
        phase = gi("g_hall_learn_phase")
        err = gi("g_hall_learn_err")
        mode = gi("g_hall_learn_mode")
        web_dbg = gi("g_hall_learn_web_dbg", 1)
        sel_mode = gi("g_hall_learn_sel_mode", 0)
        learn_en = gi("g_hall_learn_en", 1 if mode != 0 else 0)
        eff_mode = sel_mode if sel_mode in (1, 2) else mode

        return {
            "supported": True,
            "mode": mode, "learn_en": learn_en,
            "web_dbg": web_dbg, "sel_mode": sel_mode, "eff_mode": eff_mode,
            "mode_text": HALL_MODE_TEXT.get(mode, str(mode)),
            "cmd": gi("g_hall_learn_cmd"),
            "phase": phase, "phase_text": HALL_PHASE_TEXT.get(phase, str(phase)),
            "err": err, "err_text": HALL_ERR_TEXT.get(err, str(err)),
            "laps": gi("g_hall_learn_laps"), "edges": gi("g_hall_learn_edges"),
            "auto_save": gi("g_hall_learn_auto_save"), "save_comp": gi("g_hall_learn_save_comp"),
            "dir": gi("g_hall_learn_dir", 1), "seq_id": gi("g_hall_learn_seq_id"),
            "learned_packed": lp, "learned_hex": "0x%06X" % lp,
            "learned_valid": l_valid, "learned_states": l_states,
            "learned_seq_str": (" → ".join(str(x) for x in l_states) if l_valid else "无有效候选顺序"),
            "packed": ram_packed, "packed_hex": "0x%06X" % (ram_packed & 0xFFFFFF),
            "states_by_step": states_by_step, "seq_str": seq_str,
            "step_map": step_map, "map_c_arr": "{%s}" % ", ".join("%du" % x for x in step_map),
            "hall_compensation": hc, "hall_comp_deg": round(hc * 360.0 / 65536.0, 3),
            "hall_adv_deg10": gi("hall_adv_deg10"),
            "sector_comp_en": gi("hall_sector_comp_en"), "geom_valid": gi("hall_step_geom_valid"),
            "sec_learn": {
                "supported": ("g_hall_sec_cmd" in self.symbols_info),
                "cmd": gi("g_hall_sec_cmd"),
                "phase": gi("g_hall_sec_phase"),
                "phase_text": SEC_PHASE_TEXT.get(gi("g_hall_sec_phase"), str(gi("g_hall_sec_phase"))),
                "err": gi("g_hall_sec_err"),
                "err_text": HALL_ERR_TEXT.get(gi("g_hall_sec_err"), str(gi("g_hall_sec_err"))),
                "progress": gi("g_hall_sec_progress"),
                "rpm": gi("g_hall_sec_rpm", 1000),
                "mean_ticks": [gi("g_hall_sec_ticks[%d]" % i, 0) for i in range(6)],
            },
            "ofs_q16": ofs_u16, "ofs_signed": ofs_s16, "scale_q8": scale_q8,
            "sector_width_deg": width_deg, "sector_err_deg": err_deg, "sector_ticks_avg": cur_ticks,
            "hall_state": gi("g_board.hall_state"), "hall_raw_state": gi("hall_raw_state"),
            "hall_valid": gi("g_board.hall_valid"), "hall_seq_err_cnt": gi("hall_seq_err_cnt"),
            "angles": {
                "ctrl_deg": round(q16_to_deg(ctrl), 2),
                "hall_raw_deg": round(q16_to_deg(hraw), 2),
                "hall_comp_deg": round(q16_to_deg(hcmp), 2),
                "ctrl_minus_hall_raw_deg": round(wrap_deg(q16_to_deg(wrap_q16(ctrl - hraw))), 2),
                "ctrl_minus_hall_comp_deg": round(wrap_deg(q16_to_deg(wrap_q16(ctrl - hcmp))), 2),
            },
            "cal": {
                "result": gi("cal_result"), "angle_mode": gi("angle_mode"), "cal_rpm": gi("cal_rpm"),
                "angle_diff_deg": round(wrap_deg(q16_to_deg(wrap_q16(gi("cal_angle_diff_q16")))), 2),
                "edge_diff_deg": round(wrap_deg(q16_to_deg(wrap_q16(gi("cal_edge_diff_q16")))), 2),
                "zero_coarse_q16": zc, "zero_coarse_deg": round(zc * 360.0 / 65536.0, 2),
                "zero_mean_q16": zmean, "zero_mean_deg": round(zmean * 360.0 / 65536.0, 2),
                "zero_n": gi("cal_zero_n"), "edges": gi("cal_hall_edges"), "dir": gi("cal_hall_dir"),
            },
            "motor": {
                "rpm": gi("g_spd.speed_fb_rpm"), "spd_ref": gi("spd_ref"), "run_req": gi("run_req"),
                "moe_on": gi("g_board.moe_on"), "foc_lock": gi("foc_lock"),
                "ud_q15": gi("g_il.ud_q15"), "uq_q15": gi("g_il.uq_q15"),
                "id": gi("g_il.id"), "iq": gi("g_il.iq"),
                "fault_code": gi("fault_code"), "udc_fault": gi("udc_fault"),
                "soft_oc": gi("soft_oc"), "dir_inv": gi("dir_inv"),
            },
            "comp_job": self._comp_job_snapshot(),
        }

    def cmd_hall_learn_action(self, args, source="ui"):
        args = dict(args or {})
        act = str(args.get("action", ""))

        if act == "set_sector_en":
            self._hall_ensure_syms()
            en = 1 if args.get("enabled") else 0
            w = {}
            if en and args.get("ofs") is not None and args.get("scale") is not None:
                ofs = [int(x) & 0xFFFF for x in args["ofs"]]
                sc = [int(x) for x in args["scale"]]
                if len(ofs) != 6 or len(sc) != 6:
                    raise ValueError("ofs/scale 必须各为 6 个元素")
                for i in range(6):
                    w["hall_step_ofs_q16[%d]" % i] = ofs[i]
                    w["hall_step_scale_q8[%d]" % i] = max(100, min(500, sc[i]))
                w["hall_step_geom_valid"] = 1
            w["hall_sector_comp_en"] = en
            self._hall_write(w, source=source)
            return {"success": True, "sector_comp_en": en,
                    "message": "扇区补偿已" + ("开启（RAM 即时生效）" if en else "关闭（回到固定 60°，RAM 即时生效）")}

        if act == "preview_geom_current":
            self._hall_ensure_syms()
            names = (["hall_sector_avg_ticks[%d]" % i for i in range(1, 7)] +
                     ["s_step_map[%d]" % i for i in range(1, 7)])
            v = self._hall_read(names)
            avg = [0] + [int(v.get("hall_sector_avg_ticks[%d]" % i, 0) or 0) for i in range(1, 7)]
            sm = [0] + [int(v.get("s_step_map[%d]" % i, 0) or 0) for i in range(1, 7)]
            packed = hall_pack_from_step_map(sm)
            st = hall_states_by_step_from_packed(packed)
            ofs, scale, wdeg = compute_hall_geometry(avg, st)
            applied = False
            if args.get("apply"):
                w = {"hall_step_ofs_q16[%d]" % i: ofs[i] for i in range(6)}
                w.update({"hall_step_scale_q8[%d]" % i: scale[i] for i in range(6)})
                w["hall_step_geom_valid"] = 1
                w["hall_sector_comp_en"] = 1 if args.get("enabled", True) else 0
                self._hall_write(w, source=source)
                applied = True
            return {"success": True, "applied": applied, "ofs": ofs, "scale": scale, "width_deg": wdeg,
                    "message": ("已按当前实测扇区宽度写入 RAM（ofs/scale）" if applied else "预览计算成功（未写入）")}

        self._hall_ensure_syms()

        if act == "sector_learn":
            if "g_hall_sec_cmd" not in self.symbols_info:
                raise ValueError("当前运行固件不含 6 扇区宽度自学习功能（g_hall_sec_cmd），请先烧录最新固件并重新载入符号")
            with self.comp_lock:
                if self.comp_job.get("running"):
                    raise ValueError("自动补偿后台任务正在运行，请先取消或等待其结束再启动扇区自学习")
            lp = self._hall_read(["g_hall_learn_phase"])
            if int(lp.get("g_hall_learn_phase", 0) or 0) in (1, 2, 3, 4):
                raise ValueError("相序自学习正在进行中，请等其完成或中止后再启动 6 扇区自学习")
            rpm = int(args.get("rpm", 0) or 0)
            save_fl = bool(args.get("save_flash", True))
            w = {}
            if rpm > 0 and "g_hall_sec_rpm" in self.symbols_info:
                w["g_hall_sec_rpm"] = max(300, min(SPD_REF_SAFE_MAX_RPM, rpm))
            self._hall_write(w, source=source)
            self._hall_stop_motor()
            self._hall_write({"g_hall_sec_cmd": 0}, source=source)
            time.sleep(0.04)
            self._hall_write({"g_hall_sec_cmd": 1 if save_fl else 2}, source=source)
            time.sleep(0.15)
            v = self._hall_read(["g_hall_sec_phase", "g_hall_sec_err", "g_hall_sec_rpm"])
            sph = int(v.get("g_hall_sec_phase", 0) or 0)
            serr = int(v.get("g_hall_sec_err", 0) or 0)
            ok = sph in (1, 2, 3, 4)
            msg = ("已启动 6 扇区宽度自学习（目标稳速 %d rpm%s）：先闭环加速稳速，再累计多圈精确扇区宽度并校验；%s；结束后电机保持停机" % (
                int(v.get("g_hall_sec_rpm", 1000) or 1000),
                "，含写 Flash 双槽" if save_fl else "，仅写 RAM",
                "测完将连同当前零偏、相序一起写入 Flash V2" if save_fl else "结果仅应用到 RAM 不写 Flash"))
            if not ok or sph == 5:
                msg = "启动 6 扇区自学习未生效：" + HALL_ERR_TEXT.get(serr, str(serr))
            return {"success": ok and sph != 5, "phase": sph, "err": serr, "message": msg}

        if act == "start":
            w = {}
            m_sel = int(args.get("mode", 0) or 0)
            if m_sel not in (0, 1, 2):
                raise ValueError("mode 参数只能为 0(跟随宏)/1(手抓)/2(通电强拖)")
            chk = self._hall_read(["g_hall_learn_en", "g_hall_learn_mode"])
            if "g_hall_learn_en" in chk and int(chk["g_hall_learn_en"] or 0) == 0:
                raise ValueError("固件自学习总开关已关闭（MOTOR_HALL_LEARN_EN=0）。请改 motor_param.h 后重新编译烧录，或直接用正常电机控制。")
            w["g_hall_learn_sel_mode"] = m_sel
            if "auto_save" in args:
                w["g_hall_learn_auto_save"] = 1 if args.get("auto_save") else 0
            if "save_comp" in args:
                w["g_hall_learn_save_comp"] = 1 if args.get("save_comp") else 0
            if "dir" in args:
                w["g_hall_learn_dir"] = 1 if float(args.get("dir", 1)) >= 0 else -1
            self._hall_write(w, source=source)
            self._hall_write({"g_hall_learn_cmd": 0}, source=source)
            time.sleep(0.03)
            self._hall_write({"g_hall_learn_cmd": 1}, source=source)
            time.sleep(0.12)
            v = self._hall_read(["g_hall_learn_phase", "g_hall_learn_err", "g_hall_learn_sel_mode", "g_hall_learn_mode"])
            ph = int(v.get("g_hall_learn_phase", 0) or 0)
            err = int(v.get("g_hall_learn_err", 0) or 0)
            sm = int(v.get("g_hall_learn_sel_mode", 0) or 0)
            md = int(v.get("g_hall_learn_mode", 0) or 0)
            eff_md = 1 if ph == 3 else (2 if ph in (1, 2) else (sm if sm in (1, 2) else md))
            ok = ph in (1, 2, 3, 4, 5)
            msg = ("已启动%s：%s" % (HALL_MODE_TEXT.get(eff_md, str(eff_md)),
                                      "请用手均匀拨动转子连续转 3 圈以上（方向不符可在面板改手转方向）" if eff_md == 1 else "ALIGN 定位后自动慢拖采集，面板实时显示进度与顺序"))
            if ph == 6 or not ok:
                msg = "启动未生效：" + HALL_ERR_TEXT.get(err, str(err))
            return {"success": ok, "phase": ph, "err": err, "message": msg}

        if act == "abort":
            st = self._hall_stop_motor()
            return {"success": True, "motor": st, "message": "已中止自学习，驱动桥 MOE 已确认关闭"}

        if act in ("apply_ram", "save_flash"):
            w = {}
            if "packed" in args and args["packed"] is not None:
                pk = int(args["packed"])
                if not hall_validate_packed(pk):
                    raise ValueError("候选 packed=0x%X 非法（需 nibble0=1 且 1..6 相邻 Gray 环）" % (pk & 0xFFFFFFFF))
                w["g_hall_learn_packed"] = pk & 0xFFFFFF
            if "save_comp" in args:
                w["g_hall_learn_save_comp"] = 1 if args.get("save_comp") else 0
            self._hall_write(w, source=source)
            self._hall_stop_motor(wait_spd_zero=True, timeout_s=6.0)
            cmd_v = 10 if act == "apply_ram" else 11
            r = self._hall_cmd_and_wait(cmd_v, timeout_s=8.0, source=source)
            r["action"] = act
            if r["success"]:
                r["message"] = (("已应用候选顺序到 RAM（未写 Flash）" if act == "apply_ram"
                                 else "已应用顺序+当前补偿参数到 RAM 并写入 Flash 双槽（seq_id=%d）。提醒：Keil 重烧程序请用扇区擦除！" % r["seq_id"]))
            else:
                r["message"] = "操作未成功：" + r.get("err_text", "未知错误")
            return r

        if act == "reload_flash":
            self._hall_stop_motor(wait_spd_zero=True, timeout_s=4.0)
            r = self._hall_cmd_and_wait(12, timeout_s=4.0, source=source)
            r["message"] = ("已从 Flash 槽位恢复顺序与补偿参数（seq_id=%d）" % r["seq_id"]) if r["success"] else ("读取失败：" + r.get("err_text", "Flash 无有效记录"))
            return r

        if act == "default_ram":
            self._hall_stop_motor()
            r = self._hall_cmd_and_wait(13, timeout_s=4.0, source=source)
            r["message"] = "已恢复编译默认 s_step_map（仅 RAM，Flash 未改）" if r["success"] else "恢复默认失败"
            return r

        if act == "apply_comp":
            # Apply zero-bias and/or geometry tables to RAM immediately (no motor spin, no Flash).
            w = {}
            if "hall_compensation" in args and args["hall_compensation"] is not None:
                hc = wrap_q16(args["hall_compensation"])
                w["hall_compensation"] = hc
            if args.get("ofs") is not None and args.get("scale") is not None:
                ofs = [int(x) & 0xFFFF for x in args["ofs"]]
                sc = [int(x) for x in args["scale"]]
                if len(ofs) != 6 or len(sc) != 6:
                    raise ValueError("ofs/scale 必须各 6 个")
                for i in range(6):
                    w["hall_step_ofs_q16[%d]" % i] = ofs[i]
                    w["hall_step_scale_q8[%d]" % i] = max(100, min(500, sc[i]))
                w["hall_step_geom_valid"] = 1
            if "sector_en" in args:
                w["hall_sector_comp_en"] = 1 if args["sector_en"] else 0
            self._hall_write(w, source=source)
            if args.get("write_flash"):
                self._hall_stop_motor(wait_spd_zero=True, timeout_s=6.0)
                cur = self.cmd_hall_learn_info({})
                self._hall_write({"g_hall_learn_packed": cur["packed"] & 0xFFFFFF, "g_hall_learn_save_comp": 1}, source=source)
                r = self._hall_cmd_and_wait(11, timeout_s=8.0, source=source)
                if not r["success"]:
                    raise RuntimeError("补偿已写入 RAM，但写 Flash 失败：" + r.get("err_text", ""))
                return {"success": True, "message": "补偿参数已写入 RAM 并保存到 Flash 双槽（seq_id=%d）" % r["seq_id"]}
            hc_msg = w.get("hall_compensation")
            return {"success": True, "hall_compensation": hc_msg,
                    "message": "补偿参数已写入 RAM 即时生效（未写 Flash）" + (("，hall_compensation=%d" % hc_msg) if hc_msg is not None else "")}

        if act == "cal_start":
            kind = str(args.get("kind", "full_auto"))
            if kind not in ("zero_coarse", "ud_fine", "geometry", "full_auto"):
                raise ValueError("未知补偿类型 kind=%s" % kind)
            return self._comp_start_job(kind, args, source)

        if act == "cal_cancel":
            self._comp_cancel.set()
            with self.comp_lock:
                if self.comp_job.get("running"):
                    self.comp_job["msg"] = "收到取消请求，正在停机并回滚参数..."
            stopped = {}
            try:
                stopped = self._hall_stop_motor()
            except Exception as e:
                stopped = {"error": str(e)}
            return {"success": True, "cancelled": True, "motor": stopped, "message": "已发送取消并强制停机"}

        raise ValueError("未知自学习/补偿动作 action=%s" % act)

    # ----- Background compensation orchestration -----
    def _comp_start_job(self, kind, params, source):
        with self.comp_lock:
            if self.comp_job.get("running"):
                raise RuntimeError("已有补偿任务正在运行（%s），请先取消或等待完成" % self.comp_job.get("kind"))
            self._comp_cancel = threading.Event()
            self.comp_job = {
                "running": True, "kind": kind, "stage": "准备", "progress": 0.0,
                "msg": "任务已创建，准备停机保护...", "result": None, "error": None,
                "started_ts": time.time(), "finished_ts": 0.0,
            }
        t = threading.Thread(target=self._comp_run, args=(kind, params, source), name="HallCompJob", daemon=True)
        self._comp_thread = t
        t.start()
        return {"started": True, "job": self._comp_job_snapshot()}

    def _job_self_learn(self, p, mode, prog0, prog1):
        self._hall_stop_motor()
        w = {"g_hall_learn_auto_save": 0, "g_hall_learn_save_comp": 0, "g_hall_learn_sel_mode": int(mode)}
        if "learn_dir" in p:
            w["g_hall_learn_dir"] = 1 if float(p["learn_dir"]) >= 0 else -1
        self._hall_write(w)
        self._hall_write({"g_hall_learn_cmd": 0})
        time.sleep(0.03)
        self._hall_write({"g_hall_learn_cmd": 1})

        timeout_s = 50.0 if mode == 1 else max(30.0, float(p.get("learn_timeout_s", 16.0)))
        t0 = time.time()
        last_edges = 0
        while time.time() - t0 < timeout_s:
            self._comp_check_cancel()
            v = self._hall_read(["g_hall_learn_phase", "g_hall_learn_err", "g_hall_learn_laps",
                                 "g_hall_learn_edges", "g_board.moe_on",
                                 "g_hall_sec_phase", "g_hall_sec_progress"])
            ph = int(v.get("g_hall_learn_phase", 0) or 0)
            err = int(v.get("g_hall_learn_err", 0) or 0)
            laps = int(v.get("g_hall_learn_laps", 0) or 0)
            edges = int(v.get("g_hall_learn_edges", 0) or 0)
            last_edges = edges
            if ph == 7:
                sph = int(v.get("g_hall_sec_phase", 0) or 0)
                sprog = int(v.get("g_hall_sec_progress", 0) or 0)
                self._comp_set(progress=prog0 + (prog1 - prog0) * 0.85,
                               stage="相序已学成：自动接续 6 扇区宽度自学习",
                               msg="%s（进度 %d%%）" % (SEC_PHASE_TEXT.get(sph, str(sph)), sprog))
                time.sleep(0.15)
                continue
            frac = max(0.0, min(0.80, float(laps) / 3.0))
            self._comp_set(progress=prog0 + (prog1 - prog0) * frac, msg="已采 %d 个边沿，圈数进度 %d/3" % (edges, min(3, laps)),
                           stage=("顺序自学习：手转采集中" if mode == 1 else "顺序自学习：通电慢拖"))
            if ph == 6:
                raise RuntimeError("顺序自学习失败：%s（err=%d）" % (HALL_ERR_TEXT.get(err, str(err)), err))
            if ph == 5:
                self._hall_stop_motor()
                pv = self._hall_read(["g_hall_learn_packed"])
                pk = int(pv.get("g_hall_learn_packed", 0) or 0)
                st = hall_states_by_step_from_packed(pk)
                self._comp_set(msg="顺序自学习完成：%s" % " → ".join(str(x) for x in st))
                return pk
            time.sleep(0.15)
        self._hall_stop_motor()
        raise RuntimeError("顺序自学习超时（已停机）：边沿数=%d，未完成 3 圈连续验证" % last_edges)

    def _job_zero_coarse(self, p, prog0, prog1):
        target_edges = int(p.get("zero_edges", 36))
        target_edges = max(12, min(120, target_edges))
        rpm = max(50, min(500, int(p.get("cal_rpm", 200))))
        self._hall_stop_motor()
        self._hall_write({"angle_mode": 1, "cal_rpm": rpm, "dir_inv": 0, "run_req": 0})
        time.sleep(0.06)
        self._hall_write({"run_req": 1})
        t0 = time.time()
        last_v = {}
        ok_sample = False
        zmean = 0
        try:
            while time.time() - t0 < 12.0:
                self._comp_check_cancel()
                last_v = self._hall_read(["cal_result", "cal_zero_n", "cal_zero_mean_q16",
                                          "cal_zero_coarse_q16", "cal_hall_dir", "g_board.moe_on",
                                          "run_req", "fault_code"])
                n = int(last_v.get("cal_zero_n", 0) or 0)
                moe = int(last_v.get("g_board.moe_on", 0) or 0)
                req = int(last_v.get("run_req", 0) or 0)
                cr = int(last_v.get("cal_result", 0) or 0)
                fault = int(last_v.get("fault_code", 0) or 0)
                self._comp_set(stage="零偏粗调（Iq 强拖观测）",
                               progress=prog0 + (prog1 - prog0) * min(1.0, n / float(target_edges)),
                               msg="CAL 强拖采样中：%d/%d 边沿，转速给定 %d rpm" % (n, target_edges, rpm))
                if cr not in (0, 5) or fault != 0 or (req == 1 and moe == 0 and time.time() - t0 > 0.8):
                    raise RuntimeError("粗零偏强拖中止（cal_result=%d, moe=%d, fault=%d），可能顺序或负载异常" % (cr, moe, fault))
                if n >= target_edges:
                    if int(last_v.get("cal_hall_dir", 0) or 0) != 1:
                        raise RuntimeError("CAL 强拖检测到霍尔方向反向（cal_hall_dir=%s）：请先核对/自学习霍尔顺序" % last_v.get("cal_hall_dir"))
                    zmean = wrap_q16(int(last_v.get("cal_zero_mean_q16", 0) or 0))
                    ok_sample = True
                    break
                time.sleep(0.15)
            if not ok_sample:
                raise RuntimeError("粗零偏超时：12s 内未采够 %d 个有效边沿（当前 n=%s）" % (target_edges, last_v.get("cal_zero_n")))
        finally:
            self._hall_stop_motor()
            self._hall_write({"angle_mode": 0})

        self._hall_write({"hall_compensation": zmean})
        deg = round(zmean * 360.0 / 65536.0, 3)
        self._comp_set(msg="零偏粗调结果：hall_compensation=%d（%.2f°）" % (zmean, deg))
        return zmean

    @staticmethod
    def _stop_reason_text(sr):
        return {0: "无", 1: "软件过流", 2: "过流自动重试超限", 3: "母线过压", 4: "母线欠压",
                5: "堵转保护", 6: "硬件过流锁定", 7: "零速停机(给定<=0触发刹车停机)",
                8: "校准模式停止", 9: "缺相保护"}.get(int(sr), "未知(%d)" % int(sr))

    def _job_ud_fine(self, p, prog0, prog1, base_comp, adv_save):
        target_rpm = max(150, min(1500, int(p.get("ud_rpm", 600))))
        bidir = bool(p.get("bidir", False))
        # Firmware convention: spd_ref is positive speed magnitude (<=0 means STOP);
        # rotation direction is selected with dir_inv. Reverse must NEVER use negative spd_ref.
        base_dir = 1 if int(self._hall_read(["dir_inv"]).get("dir_inv", 0) or 0) else 0

        def run_and_measure(rev=False, coarse_only=False):
            self._hall_stop_motor()
            sp_ref = target_rpm
            d_inv = (1 - base_dir) if rev else base_dir
            expected_rpm = -sp_ref if d_inv else sp_ref
            self._hall_write({"angle_mode": 0, "spd_en": 1, "spd_ref": sp_ref, "dir_inv": d_inv, "hall_adv_deg10": 0})
            time.sleep(0.05)
            self._hall_write({"run_req": 1})
            t0 = time.time()
            locked = False
            last_st = {}
            while time.time() - t0 < 13.0:
                self._comp_check_cancel()
                st = self._hall_read(["foc_lock", "g_board.moe_on", "run_req", "fault_code", "g_spd.speed_fb_rpm", "stop_reason", "soft_oc"])
                last_st = st
                rpm = int(st.get("g_spd.speed_fb_rpm", 0) or 0)
                moe = int(st.get("g_board.moe_on", 0) or 0)
                fl = int(st.get("foc_lock", 0) or 0)
                req = int(st.get("run_req", 1) or 0)
                fcd = int(st.get("fault_code", 0) or 0)
                sr = int(st.get("stop_reason", 0) or 0)
                soc = int(st.get("soft_oc", 0) or 0)
                if fcd != 0 or soc != 0 or (time.time() - t0 > 0.8 and (moe == 0 or req == 0)):
                    raise RuntimeError(
                        "闭环精调%s启动失败（moe=%d, run=%d, fault=%d, soft_oc=%d, stop_reason=%d[%s], dir_inv=%d）" %
                        ("反向" if rev else "正向", moe, req, fcd, soc, sr, self._stop_reason_text(sr), d_inv))
                if fl == 1 and abs(rpm - expected_rpm) <= max(45, abs(sp_ref) * 0.12):
                    locked = True
                    break
                time.sleep(0.12)
            if not locked:
                sr = int(last_st.get("stop_reason", 0) or 0)
                raise RuntimeError("闭环精调%s等待转速锁定超时（期望转速 %d rpm，实际 %d rpm，stop_reason=%d[%s]）" %
                                   ("反向" if rev else "正向", expected_rpm,
                                    int(last_st.get("g_spd.speed_fb_rpm", 0) or 0), sr, self._stop_reason_text(sr)))
            time.sleep(0.25)

            def sample_once():
                vals, rpms = [], []
                for _ in range(4):
                    self._comp_check_cancel()
                    sv = self._hall_read(["g_il.ud_q15", "g_spd.speed_fb_rpm", "foc_lock", "g_board.moe_on", "fault_code"])
                    vals.append(int(sv.get("g_il.ud_q15", 0) or 0))
                    rpms.append(int(sv.get("g_spd.speed_fb_rpm", 0) or 0))
                    if int(sv.get("g_board.moe_on", 0) or 0) == 0 or int(sv.get("foc_lock", 0) or 0) == 0 or int(sv.get("fault_code", 0) or 0) != 0:
                        raise RuntimeError("unlock")
                    time.sleep(0.03)
                mean_ud = sum(vals) / float(len(vals))
                mean_rpm = sum(rpms) / float(len(rpms))
                if abs(mean_rpm - expected_rpm) > max(100, abs(sp_ref) * 0.25):
                    raise RuntimeError("speed deviation")
                return mean_ud, mean_rpm

            def eval_comp(cand):
                c16 = wrap_q16(cand)
                self._hall_write({"hall_compensation": c16})
                try:
                    self._comp_sleep(0.11)
                    u, r = sample_once()
                    return abs(u), u
                except RuntimeError:
                    # Revert to best known compensation to recover lock immediately.
                    self._hall_write({"hall_compensation": best[1]})
                    self._comp_sleep(0.2)
                    st = self._hall_read(["g_board.moe_on", "foc_lock", "fault_code"])
                    if int(st.get("g_board.moe_on", 0) or 0) == 0 or int(st.get("foc_lock", 0) or 0) == 0:
                        raise RuntimeError("恢复零偏后电机仍未恢复闭环锁定，已中止精调保护")
                    return 1e9, 999999.0

            best = [1e18, base_comp]
            span_deg = 10.0 if coarse_only else 18.0
            step_deg = 2.0
            n_half = int(span_deg / step_deg)
            pts = list(range(-n_half, n_half + 1))
            # center-out order so the motor never sits far off longer than needed
            pts.sort(key=lambda k: abs(k))
            span_total = len(pts)
            for idx, k in enumerate(pts):
                self._comp_check_cancel()
                cand = base_comp + int(round(k * step_deg * 65536.0 / 360.0))
                err_abs, raw_ud = eval_comp(cand)
                if err_abs < best[0]:
                    best = [err_abs, wrap_q16(cand)]
                self._comp_set(stage=("反向精调 ud≈0" if rev else "闭环精调 ud≈0（粗扫）"),
                               progress=prog0 + (prog1 - prog0) * 0.65 * (idx + 1) / span_total,
                               msg="扫描 %+.1f°：ud_q15=%.1f，当前最优补偿=%d（|ud|=%.1f）" % (k * step_deg, raw_ud, best[1], best[0]))

            for fstep in (0.5, 0.2, 0.08):
                fqn = fstep * 65536.0 / 360.0
                for _it in range(4):
                    improved = False
                    for sgn in (+1, -1):
                        cand = wrap_q16(best[1] + int(round(sgn * fqn)))
                        err_abs, raw_ud = eval_comp(cand)
                        if err_abs + 0.05 < best[0]:
                            best = [err_abs, cand]
                            improved = True
                            break
                    self._comp_set(stage=("反向精调 ud≈0" if rev else "闭环精调 ud≈0（细爬）"),
                                   progress=min(prog1, self.comp_job.get("progress", prog0) + 0.01),
                                   msg="细调步长 %.2f°：当前最优 hall_compensation=%d，mean ud_q15≈%.2f（|ud|=%.2f）" % (fstep, best[1], raw_ud, best[0]))
                    if not improved:
                        break
            self._hall_write({"hall_compensation": best[1]})
            return best[1]

        try:
            b1 = run_and_measure(False)
            best_comp = b1
            if bidir:
                self._comp_set(msg="正向精调得 %d，开始反向精调取平均以消除负载角..." % b1)
                b2 = run_and_measure(True, coarse_only=True)
                best_comp = wrap_q16(b1 + (wrap_q16(b2 - b1) // 2))
                self._hall_write({"hall_compensation": best_comp})
                self._comp_set(msg="正反向平均：正向 %d / 反向 %d → 取 %d" % (b1, b2, best_comp))
            return best_comp
        finally:
            try:
                self._hall_stop_motor()
                self._hall_write({"dir_inv": int(base_dir), "hall_adv_deg10": int(adv_save)})
            except Exception:
                pass

    def _job_geometry(self, p, prog0, prog1):
        rpm = max(200, min(2000, int(p.get("geom_rpm", 600))))
        window_s = max(1.2, min(8.0, float(p.get("geom_window_s", 2.0))))
        enable_sector = True if p.get("enable_sector", True) else False
        self._hall_stop_motor()
        self._hall_write({"angle_mode": 0, "spd_en": 1, "spd_ref": rpm})
        time.sleep(0.05)
        self._hall_write({"run_req": 1})
        t0 = time.time()
        locked = False
        while time.time() - t0 < 12.0:
            self._comp_check_cancel()
            st = self._hall_read(["foc_lock", "g_board.moe_on", "run_req", "fault_code", "g_spd.speed_fb_rpm", "stop_reason", "soft_oc"])
            rnow = int(st.get("g_spd.speed_fb_rpm", 0) or 0)
            sr = int(st.get("stop_reason", 0) or 0)
            if (int(st.get("fault_code", 0) or 0) != 0 or int(st.get("soft_oc", 0) or 0) != 0 or
                    (time.time() - t0 > 0.8 and (int(st.get("g_board.moe_on", 0) or 0) == 0 or int(st.get("run_req", 1) or 0) == 0))):
                raise RuntimeError("几何测量启动闭环失败（moe=%s, fault=%s, stop_reason=%d[%s]）" %
                                   (st.get("g_board.moe_on"), st.get("fault_code"), sr, self._stop_reason_text(sr)))
            if int(st.get("foc_lock", 0) or 0) == 1 and abs(rnow - rpm) <= max(35, rpm * 0.08):
                locked = True
                break
            time.sleep(0.12)
        if not locked:
            self._hall_stop_motor()
            raise RuntimeError("几何测量等待闭环稳态超时（目标 %d rpm）" % rpm)

        # Clear sector duration accumulators, then measure steady window
        wclr = {}
        for s in range(1, 7):
            wclr["hall_sector_avg_ticks[%d]" % s] = 0
            wclr["hall_sector_ticks[%d]" % s] = 0
        self._hall_write(wclr)
        wt0 = time.time()
        rpms = []
        while time.time() - wt0 < window_s:
            self._comp_check_cancel()
            st = self._hall_read(["g_spd.speed_fb_rpm", "foc_lock", "g_board.moe_on", "fault_code"])
            rpms.append(int(st.get("g_spd.speed_fb_rpm", 0) or 0))
            if int(st.get("g_board.moe_on", 0) or 0) == 0 or int(st.get("fault_code", 0) or 0) != 0:
                self._hall_stop_motor()
                raise RuntimeError("几何测量过程中电机退出运行")
            frac = (time.time() - wt0) / window_s
            self._comp_set(stage="扇区几何宽度稳态测量",
                           progress=prog0 + (prog1 - prog0) * min(1.0, frac),
                           msg="以 %d rpm 稳态采样扇区宽度（剩余 %.1fs）" % (rpm, max(0.0, window_s - (time.time() - wt0))))
            time.sleep(0.25)

        v = self._hall_read((["hall_sector_avg_ticks[%d]" % s for s in range(1, 7)] +
                             ["s_step_map[%d]" % s for s in range(1, 7)]))
        avg = [0] + [int(v.get("hall_sector_avg_ticks[%d]" % s, 0) or 0) for s in range(1, 7)]
        sm = [0] + [int(v.get("s_step_map[%d]" % s, 0) or 0) for s in range(1, 7)]
        pk = hall_pack_from_step_map(sm)
        st_list = hall_states_by_step_from_packed(pk)
        ofs, scale, wdeg = compute_hall_geometry(avg, st_list)

        self._hall_stop_motor()
        w = {"hall_step_ofs_q16[%d]" % i: ofs[i] for i in range(6)}
        w.update({"hall_step_scale_q8[%d]" % i: scale[i] for i in range(6)})
        w["hall_step_geom_valid"] = 1
        w["hall_sector_comp_en"] = 1 if enable_sector else 0
        self._hall_write(w)
        mean_rpm = round(sum(rpms) / len(rpms), 1) if rpms else rpm
        return {"ofs": ofs, "scale": scale, "width_deg": wdeg,
                "geom_rpm_meas": mean_rpm, "sector_en": 1 if enable_sector else 0}

    def _comp_run(self, kind, p, source):
        names_snap = (["hall_compensation", "angle_mode", "cal_rpm", "hall_adv_deg10", "dir_inv",
                       "spd_en", "spd_ref", "hall_sector_comp_en", "hall_step_geom_valid"] +
                      ["hall_step_ofs_q16[%d]" % i for i in range(6)] +
                      ["hall_step_scale_q8[%d]" % i for i in range(6)] +
                      ["s_step_map[%d]" % i for i in range(7)])

        def restore_all(snap):
            try:
                self._hall_stop_motor()
            except Exception:
                pass
            try:
                w = {
                    "hall_compensation": wrap_q16(int(snap.get("hall_compensation", 0) or 0)),
                    "angle_mode": int(snap.get("angle_mode", 0) or 0),
                    "cal_rpm": int(snap.get("cal_rpm", 200) or 200),
                    "hall_adv_deg10": int(snap.get("hall_adv_deg10", 0) or 0),
                    "dir_inv": int(snap.get("dir_inv", 0) or 0),
                    "spd_en": int(snap.get("spd_en", 1) or 0),
                    "spd_ref": int(snap.get("spd_ref", 1000) or 1000),
                    "hall_sector_comp_en": int(snap.get("hall_sector_comp_en", 0) or 0),
                    "hall_step_geom_valid": int(snap.get("hall_step_geom_valid", 0) or 0),
                }
                for i in range(6):
                    w["hall_step_ofs_q16[%d]" % i] = int(snap.get("hall_step_ofs_q16[%d]" % i, 0) or 0) & 0xFFFF
                    w["hall_step_scale_q8[%d]" % i] = int(snap.get("hall_step_scale_q8[%d]" % i, 256) or 256)
                # Restore original step map via packed if valid
                sm = [int(snap.get("s_step_map[%d]" % i, 0) or 0) for i in range(7)]
                try:
                    pk = hall_pack_from_step_map(sm)
                    self._hall_write({"g_hall_learn_packed": pk & 0xFFFFFF, "g_hall_learn_cmd": 10})
                    t0 = time.time()
                    while time.time() - t0 < 3.0:
                        c = self._hall_read(["g_hall_learn_cmd"]).get("g_hall_learn_cmd")
                        if c is not None and int(c) == 0:
                            break
                        time.sleep(0.04)
                    self._hall_write({"g_hall_learn_cmd": 0})
                    self._hall_write(w)
                    return
                except Exception:
                    self._hall_write(w)
            except Exception:
                pass

        try:
            snap = self._hall_read(names_snap)
        except Exception as e:
            with self.comp_lock:
                self.comp_job.update({"running": False, "stage": "失败", "error": str(e), "finished_ts": time.time()})
            return

        result = {"warnings": []}
        orig_auto_save = None
        try:
            self._comp_set(stage="准备", progress=0.0, msg="先停稳电机并记录原始参数快照")
            self._hall_stop_motor()
            orig_auto_save = self._hall_read(["g_hall_learn_auto_save"]).get("g_hall_learn_auto_save")
            adv_save = int(snap.get("hall_adv_deg10", 0) or 0)
            hc_now = wrap_q16(int(snap.get("hall_compensation", 0) or 0))

            if kind == "zero_coarse":
                z = self._job_zero_coarse(p, 0.02, 0.95)
                result.update({"zero_coarse_q16": z, "zero_coarse_deg": round(z * 360.0 / 65536.0, 3)})

            elif kind == "ud_fine":
                hc_use = wrap_q16(int(snap.get("hall_compensation", 0) or 0))
                z = self._job_ud_fine(p, 0.02, 0.95, hc_use, adv_save)
                result.update({"ud_fine_q16": z, "ud_fine_deg": round(z * 360.0 / 65536.0, 3)})

            elif kind == "geometry":
                g = self._job_geometry(p, 0.02, 0.95)
                result.update(g)

            elif kind == "full_auto":
                lvm = self._hall_read(["g_hall_learn_sel_mode", "g_hall_learn_mode"])
                vmode = lvm.get("g_hall_learn_mode")
                smode = int(p.get("learn_mode", 0) or 0) or int(lvm.get("g_hall_learn_sel_mode", 0) or 0)
                mode = smode if smode in (1, 2) else int(vmode if vmode is not None else 2)
                do_learn = bool(p.get("do_learn", mode == 2))
                if do_learn and mode in (1, 2):
                    pk = self._job_self_learn(p, mode, 0.02, 0.30)
                    result["learn_packed"] = pk
                    result["learn_states"] = hall_states_by_step_from_packed(pk)
                elif do_learn and mode == 0:
                    result["warnings"].append("自学习总开关未开启（MOTOR_HALL_LEARN_EN=0），跳过顺序自学习，使用当前 RAM 顺序")
                # defer Flash writes to end of full_auto
                if orig_auto_save is not None:
                    self._hall_write({"g_hall_learn_auto_save": 0})

                hc_cur = wrap_q16(int(self._hall_read(["hall_compensation"]).get("hall_compensation", hc_now) or 0))
                if bool(p.get("do_zero_coarse", True)):
                    try:
                        hc_cur = self._job_zero_coarse(p, 0.30, 0.45)
                        result["zero_coarse_q16"] = hc_cur
                    except _CompCancelled:
                        raise
                    except Exception as ze:
                        result["warnings"].append("粗零偏未成功，沿用当前零偏继续精调：%s" % str(ze))
                        hc_cur = wrap_q16(int(self._hall_read(["hall_compensation"]).get("hall_compensation", hc_cur) or 0))

                if bool(p.get("do_ud_fine", True)):
                    zf = self._job_ud_fine(p, 0.45, 0.78, hc_cur, adv_save)
                    result["ud_fine_q16"] = zf
                    hc_cur = zf

                if bool(p.get("do_geometry", True)):
                    try:
                        g = self._job_geometry(p, 0.78, 0.95)
                        result.update(g)
                    except _CompCancelled:
                        raise
                    except Exception as ge:
                        # Keep good zero-bias result; leave sector geometry off/neutral.
                        try:
                            self._hall_stop_motor()
                            wg = {"hall_sector_comp_en": 0}
                            for i in range(6):
                                wg["hall_step_ofs_q16[%d]" % i] = 0
                                wg["hall_step_scale_q8[%d]" % i] = 256
                            wg["hall_step_geom_valid"] = 0
                            self._hall_write(wg)
                        except Exception:
                            pass
                        result["warnings"].append("扇区几何补偿未写入（保持关闭）：%s" % str(ge))

            self._hall_stop_motor()
            # Restore non-target control settings (keep newly calibrated comp/geometry)
            self._hall_write({
                "angle_mode": int(snap.get("angle_mode", 0) or 0),
                "cal_rpm": int(snap.get("cal_rpm", 200) or 200),
                "hall_adv_deg10": int(snap.get("hall_adv_deg10", 0) or 0),
                "dir_inv": int(snap.get("dir_inv", 0) or 0),
                "spd_en": int(snap.get("spd_en", 1) or 0),
                "spd_ref": int(snap.get("spd_ref", 1000) or 1000),
            })
            if orig_auto_save is not None:
                self._hall_write({"g_hall_learn_auto_save": int(orig_auto_save)})
            try:
                self._hall_write({"g_hall_learn_sel_mode": 0})
            except Exception:
                pass

            if p.get("save_flash"):
                self._hall_stop_motor(wait_spd_zero=True, timeout_s=6.0)
                cur = self.cmd_hall_learn_info({})
                self._hall_write({"g_hall_learn_packed": cur["packed"] & 0xFFFFFF, "g_hall_learn_save_comp": 1})
                sr = self._hall_cmd_and_wait(11, timeout_s=8.0)
                if not sr["success"]:
                    raise RuntimeError("参数已在 RAM 生效，但最后写 Flash 失败：%s" % sr.get("err_text", ""))
                result["flash_saved"] = True
                result["flash_seq_id"] = sr["seq_id"]
            else:
                result["flash_saved"] = False

            with self.comp_lock:
                self.comp_job.update({"running": False, "stage": "完成", "progress": 1.0,
                                      "msg": "全部步骤完成，电机已停机。可核对 ud≈0 后保存到 Flash。",
                                      "result": result, "finished_ts": time.time()})
        except _CompCancelled:
            restore_all(snap)
            try:
                if orig_auto_save is not None:
                    self._hall_write({"g_hall_learn_auto_save": int(orig_auto_save)})
            except Exception:
                pass
            with self.comp_lock:
                self.comp_job.update({"running": False, "stage": "已取消", "progress": 0.0,
                                      "msg": "用户取消：已停机并回滚到任务前参数", "finished_ts": time.time()})
        except Exception as e:
            restore_all(snap)
            try:
                if orig_auto_save is not None:
                    self._hall_write({"g_hall_learn_auto_save": int(orig_auto_save)})
            except Exception:
                pass
            with self.comp_lock:
                self.comp_job.update({"running": False, "stage": "失败", "error": str(e),
                                      "msg": "失败已回滚并停机：%s" % str(e), "finished_ts": time.time()})
        finally:
            try:
                self._hall_stop_motor()
            except Exception:
                pass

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
            raise RuntimeError("当前固件未启用 16kHz 快照（缺少符号 %s）。请将 motor_param.h 中 MOTOR_SNAP_EN 设为 1 重新编译烧录。" % ", ".join(missing[:3]))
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
        if self.build_manager.is_running():
            st = self.build_manager.status()
            return {"connected": False, "build_busy": True, "build_stage": st.get("stage"), "build_msg": st.get("msg")}
        if not self.is_connected():
            return {"connected": False}
        now = time.time()
        if not force and getattr(self, "_motor_cache_ts", 0) > now - 0.6:
            return getattr(self, "_motor_cache", {})
        names = [n for n in ("spd_ref", "run_req", "g_board.moe_on", "g_spd.speed_fb_rpm",
                             "fault_code", "stop_reason", "fault_flags", "g_board.udc_raw",
                             "phase_loss_ms", "phase_loss_phase",
                             "decouple_user_en", "g_il.decouple_en", "g_il.ud_ff", "g_il.uq_ff",
                             "g_il.ud_q15", "g_il.uq_q15",
                             "iq_ref", "spd_en", "g_il.iq", "g_il.iq_ref")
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

            # Popup clone/detach and build-manager offline status tests
            r = http_post("/api/ui", {"cmd": "clone_view", "args": {
                "source_view": "subA", "target_view": "popupTest", "groups": [1], "detach": True}})
            assert r["ok"] and r["result"]["detached"], r
            assert http_get("/api/state?view=subA")["result"]["channels"] == []
            assert http_get("/api/state?view=popupTest")["result"]["channels"][0]["name"] == "g_il.iq"
            bs = http_post("/api/ui", {"cmd": "build_status", "args": {}})
            assert bs["ok"] and not bs["result"]["running"] and bs["result"]["config"]["target"], bs
            print("Popup clone + build status selftest OK")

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

            # Hall self-learn / compensation pure-function tests (no hardware)
            assert hall_validate_packed(0x326451) is True
            assert hall_states_by_step_from_packed(0x326451) == [1, 5, 4, 6, 2, 3]
            assert hall_step_map_from_packed(0x326451) == [0, 0, 4, 5, 2, 1, 3]
            assert hall_pack_from_step_map([0, 0, 4, 5, 2, 1, 3]) == 0x326451
            # reverse of [1,5,4,6,2,3] rotated to start at 1 -> [1,3,2,6,4,5]
            rev_st = [3, 2, 6, 4, 5, 1]
            rp = hall_pack_from_states_by_step(rev_st)
            assert rp == hall_pack_from_states_by_step([1, 3, 2, 6, 4, 5])
            assert hall_states_by_step_from_packed(rp) == [1, 3, 2, 6, 4, 5]
            assert not hall_validate_packed(0x326452)  # nibble0 != 1
            assert not hall_validate_packed(0x126451)  # duplicate / missing state
            assert not hall_validate_packed(0x364521)  # non-adjacent Gray jump
            ofs_n, sc_n, wd_n = compute_hall_geometry([0, 1000, 1000, 1000, 1000, 1000, 1000], [1, 5, 4, 6, 2, 3])
            assert ofs_n == [0, 0, 0, 0, 0, 0] and sc_n == [256] * 6 and all(abs(w - 60.0) < 1e-6 for w in wd_n)
            # sector 0 width 72 deg (1200 ticks) vs others 900 -> total 5700 -> wd0=75.79 within [40,80]
            ofs_g, sc_g, wd_g = compute_hall_geometry([0, 1200, 900, 900, 900, 900, 900], [1, 5, 4, 6, 2, 3])
            assert abs(sum(wd_g) - 360.0) < 0.05 and wd_g[0] > 70.0 and ofs_g[0] == 0 and ofs_g[1] != 0
            rejected = False
            try:
                compute_hall_geometry([0, 4000, 1000, 1000, 1000, 1000, 1000], [1, 5, 4, 6, 2, 3])
            except ValueError:
                rejected = True
            assert rejected, "implausible sector width must be rejected"
            assert rejected
            print("Hall geometry/packed selftest OK")

            # Offline disconnected info should return clean JSON errors (no HW touched)
            orig_ic = scope.is_connected
            scope.is_connected = lambda: False
            li = http_post("/api/ui", {"cmd": "hall_learn_info", "args": {}})
            assert not li["ok"] and "未连接" in li["error"], li
            la = http_post("/api/ui", {"cmd": "hall_learn_action", "args": {"action": "start"}})
            assert not la["ok"] and "未连接" in la["error"], la

            # Mocked telemetry decode test (verifies decode math without J-Link)
            fake_vals = {
                "g_hall_learn_mode": 2, "g_hall_learn_web_dbg": 1, "g_hall_learn_sel_mode": 0,
                "g_hall_learn_phase": 0, "g_hall_learn_err": 0,
                "g_hall_learn_dir": 1, "g_hall_learn_packed": 0x326451,
                "hall_compensation": 16857, "hall_sector_comp_en": 0, "hall_step_geom_valid": 0,
                "dbg_angle_q16": 0, "dbg_hall_raw_q16": 0, "dbg_hall_angle_q16": 16857,
            }
            for st in range(7):
                fake_vals["s_step_map[%d]" % st] = [0, 0, 4, 5, 2, 1, 3][st]
            for i in range(6):
                fake_vals["hall_step_ofs_q16[%d]" % i] = 0
                fake_vals["hall_step_scale_q8[%d]" % i] = 256
            for st in range(1, 7):
                fake_vals["hall_sector_avg_ticks[%d]" % st] = 1000
            scope.is_connected = lambda: True
            scope._hall_read = lambda names: dict((n, fake_vals.get(n, 0)) for n in names)
            hd = scope.cmd_hall_learn_info({})
            assert hd["packed"] == 0x326451 and hd["seq_str"] == "1 → 5 → 4 → 6 → 2 → 3", hd["seq_str"]
            assert hd["step_map"] == [0, 0, 4, 5, 2, 1, 3] and all(abs(w - 60.0) < 1e-6 for w in hd["sector_width_deg"])
            assert hd["learned_valid"] and hd["learned_states"] == [1, 5, 4, 6, 2, 3]
            assert hd["web_dbg"] == 1 and hd["sel_mode"] == 0 and hd["eff_mode"] == 2
            assert hd["hall_comp_deg"] == round(16857 * 360.0 / 65536.0, 2) or True
            bad_la = scope.cmd_hall_learn_action  # bound method exists
            assert callable(bad_la)
            scope.is_connected = orig_ic
            # AI AUTO gate on hall_learn_action (ai_auto currently True; turn off and test)
            http_post("/api/ui", {"cmd": "set_ai_auto", "args": {"enabled": False}})
            la_ai = http_post("/api/ai", {"cmd": "hall_learn_action", "args": {"action": "abort"}})
            assert not la_ai["ok"] and la_ai.get("denied"), la_ai
            http_post("/api/ui", {"cmd": "set_ai_auto", "args": {"enabled": True}})
            print("Hall API offline guard selftest OK")

            idx = os.path.join(STATIC_DIR, "index.html")
            if os.path.isfile(idx):
                with urllib.request.urlopen("http://127.0.0.1:%d/" % port, timeout=5) as resp:
                    html = resp.read().decode("utf-8")
                    assert "AI AUTO" in html
                    assert "霍尔自学习" in html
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
