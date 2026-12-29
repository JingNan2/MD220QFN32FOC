# -*- coding: utf-8 -*-
"""JLinkScope - 非侵入式实时示波器上位机（原理同 SEGGER J-Scope）。

通过 J-Link SWD 后台直接读写目标 RAM（AHB-AP），无需固件添加任何采样代码，
不暂停 CPU、不复位 MCU。变量地址/类型直接从 Keil .axf 的 DWARF 调试信息解析。
"""
import bisect
import csv
import os
import sys
import time
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

import numpy as np
import matplotlib
matplotlib.use("TkAgg")
matplotlib.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
matplotlib.rcParams["axes.unicode_minus"] = False
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk

from axf_symbols import parse_dwarf_symbols
from jlink_io import ScopeWorker, pack_blocks, estimate_rate_hz, find_jlink_dll
from ai_bridge import AiBridge

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_AXf = os.path.normpath(os.path.join(HERE, "..", "..", "MDK-ARM", "Objects", "HallFOC_MD220.axf"))
DEFAULT_DLL = find_jlink_dll()

PALETTE = ["#d62728", "#1f77b4", "#2ca02c", "#9467bd", "#ff7f0e", "#17becf",
           "#8c564b", "#e377c2", "#bcbd22", "#7f7f7f", "#4c78a8", "#f58518"]
MAX_BUF = 200000  # per channel ring capacity (~200s @1kHz)
MAX_GROUPS = 6    # max subplots (groups 1..6)

# Built-in physical unit conversion hints for this motor project
UNIT_RULES = [
    (lambda n: n.endswith(("g_il.id", "g_il.iq", "g_il.id_ref", "g_il.iq_ref")) or n in ("g_board.iu", "g_board.iv"),
     1.0 / 409.6, 0.0, "A"),
    (lambda n: "speed_fb_rpm" in n or n == "spd_ref", 1.0, 0.0, "rpm"),
    (lambda n: "angle_q16" in n, 360.0 / 65536.0, 0.0, "deg"),
    (lambda n: "udc_raw" in n, 1.0 / 136.5, 0.0, "V"),
]

# Presets: list of (display_label, channel_name, group(1..4))
PRESETS = [
    ("Id/Iq 与给定", ["g_il.id", "g_il.id_ref", "g_il.iq", "g_il.iq_ref"], [1, 1, 2, 2]),
    ("相电流 iu/iv", ["g_board.iu", "g_board.iv"], [1, 1]),
    ("ud / uq 电压", ["g_il.ud_q15", "g_il.uq_q15"], [1, 2]),
    ("转速与给定", ["g_spd.speed_fb_rpm", "spd_ref"], [1, 1]),
    ("母线电压 Udc", ["g_board.udc_raw"], [1]),
    ("启动/切换观测", ["g_spd.speed_fb_rpm", "g_il.iq", "g_il.id"], [1, 2, 2]),
]

TRIG_MODES = [("上升沿 rising", "rising"), ("下降沿 falling", "falling"),
              ("高于阈值 above", "above"), ("低于阈值 below", "below")]


def default_unit(name, symbols_info):
    for pred, sc, off, unit in UNIT_RULES:
        try:
            if pred(name):
                return sc, off, unit
        except Exception:
            pass
    s = symbols_info.get(name, {})
    return 1.0, 0.0, ("int" if s.get("signed", True) else "uint")


def channel_hint_max_hz(names, symbols_info):
    if not names:
        return 0.0, 0
    blks = pack_blocks(symbols_info, names)
    return estimate_rate_hz(blks), sum(b["size"] for b in blks)


def load_replay_file(path):
    """Load our recorded CSV or LKScope data.txt (tab-separated).

    Returns (t_array, {col: np.array}, col_names_list, default_picks, note_text).
    """
    with open(path, "r", encoding="utf-8-sig", errors="ignore", newline="") as f:
        sample = f.read(8192)
        f.seek(0)
        first = sample.splitlines()[0] if sample.splitlines() else ""
        delim = "\t" if first.count("\t") >= 1 else ","
        rdr = csv.reader(f, delimiter=delim)
        header = [h.strip() for h in next(rdr)]
        rows = [r for r in rdr if len(r) == len(header)]
    if not rows:
        raise ValueError("文件没有数据行")

    def to_float(s):
        try:
            return float(s)
        except ValueError:
            return np.nan

    data = {name: np.asarray([to_float(r[i]) for r in rows], dtype=float) for i, name in enumerate(header) if name}
    # detect time column
    t_col = None
    for cand in ("t_s", "time_s", "time", "Time", "time_ms"):
        if cand in data and len(data[cand]) > 2 and np.isfinite(data[cand]).all() and np.ptp(data[cand]) > 0:
            t_col = cand
            break
    if t_col:
        t = data[t_col] - data[t_col][0]
        if t_col == "time_ms" or (np.median(np.diff(t)) > 0.2 and np.median(np.diff(t)) < 1e6):
            t = t / 1000.0
        tnote = "精确时间列 %s" % t_col
    else:
        # LKScope typically ~9.5ms interval; use index on X so we never fabricate timing
        t = np.arange(len(rows), dtype=float)
        tnote = "无时间列（横轴为样本序号，非真实秒数）"

    choices = [k for k in data.keys() if k != t_col]
    # sensible default picks
    default_picks = []
    for want in ("g_il.iq", "g_il.iq_ref", "g_il.id", "g_il.id_ref",
                 "iq", "iq_ref", "g_spd.speed_fb_rpm", "spd_ref",
                 "g_board.iu", "g_board.iv", "iu", "iv"):
        if want in choices and want not in default_picks:
            default_picks.append(want)
        if len(default_picks) >= 4:
            break
    if not default_picks:
        default_picks = choices[:4]
    labels = {k: k for k in choices}
    # nice physical labels for known LKScope columns (values kept raw; user can view raw or scaled)
    return t, data, choices, default_picks, tnote


# matplotlib 默认工具栏的悬停提示与部分对话框是英文，这里替换为中文版本。
# 注意 toolitems 的第一个字段（按钮内部键名 Home/Back/Pan/Zoom 等）必须保留英文，
# 因为 NavigationToolbar2 内部通过 self._buttons["Back"] 等键名控制前进/后退和按压状态。
TOOLBAR_TIPS = {
    "Home": "复位视图：恢复默认显示范围",
    "Back": "后退：返回上一次缩放/平移前的视图",
    "Forward": "前进：恢复到下一次视图（需先点过后退）",
    "Pan": "平移/缩放视图：左键拖动平移，右键拖动缩放\n按住 x 或 y 键锁定单轴，按住 Ctrl 固定比例",
    "Zoom": "框选放大：左键拖出矩形框放大该区域\n按住 x 或 y 键只放大单轴，再次点击图标退出",
    "Save": "保存图片：把当前波形窗口导出为 PNG 等图片",
}


class ChineseNavigationToolbar(NavigationToolbar2Tk):
    # 去掉 Subplots 项：它的“子图配置”弹窗是英文，且参数不适合本软件自定义的多通道坐标轴
    toolitems = tuple(
        (text, TOOLBAR_TIPS.get(text, tip), image_file, callback)
        for (text, tip, image_file, callback) in NavigationToolbar2Tk.toolitems
        if text != "Subplots"
    )

    def __init__(self, canvas, window=None, *, pack_toolbar=True):
        super().__init__(canvas, window, pack_toolbar=pack_toolbar)
        # __init__ 里已经用 toolitems 的中文提示绑定过一次，这里再用统一中文字体样式覆盖绑定，
        # 保证提示框样式清晰一致
        for name, btn in self._buttons.items():
            tip = TOOLBAR_TIPS.get(name)
            if tip:
                self._bind_tip(btn, tip)
        # 工具栏右侧加一行固定的中文操作提示
        self.tip_label = tk.Label(self, font=("Microsoft YaHei UI", 8), fg="#555555",
                                  text="滚轮缩放 | 左键放游标A | 右键放游标B")
        self.tip_label.pack(side=tk.RIGHT, padx=8)
        self._message_label.configure(font=("Microsoft YaHei UI", 9))

    def _bind_tip(self, widget, text):
        tip_win = None

        def show_tip(_event=None):
            nonlocal tip_win
            if tip_win is not None:
                return
            x = widget.winfo_rootx() + 4
            y = widget.winfo_rooty() + widget.winfo_height() + 4
            tip_win = tk.Toplevel(widget)
            tip_win.overrideredirect(True)
            tip_win.geometry("+%d+%d" % (x, y))
            tk.Label(tip_win, text=text, justify=tk.LEFT, relief=tk.SOLID, borderwidth=1,
                     background="#ffffe8", font=("Microsoft YaHei UI", 9),
                     padx=6, pady=4).pack()

        def hide_tip(_event=None):
            nonlocal tip_win
            if tip_win is not None:
                try:
                    tip_win.destroy()
                except Exception:
                    pass
                tip_win = None

        widget.bind("<Enter>", show_tip)
        widget.bind("<Leave>", hide_tip)
        widget.bind("<Button-1>", hide_tip, add="+")

    def set_message(self, s):
        s = {"pan unavailable": "当前状态不支持平移", "zoom unavailable": "当前状态不支持缩放"}.get(s, s)
        super().set_message(s)

    def save_figure(self, *args):
        import pathlib
        import matplotlib as _mpl
        filetypes = self.canvas.get_supported_filetypes_grouped()
        tk_filetypes = [(name, " ".join("*." + ext for ext in exts))
                        for name, exts in sorted(filetypes.items())]
        default_ext = self.canvas.get_default_filetype()
        default_filetype = self.canvas.get_supported_filetypes()[default_ext]
        ft_var = tk.StringVar(self.canvas.get_tk_widget(), default_filetype)
        initialdir = _mpl.rcParams.get("savefig.directory") or os.path.expanduser("~")
        fname = filedialog.asksaveasfilename(
            master=self.canvas.get_tk_widget().master,
            title="保存波形图片",
            filetypes=tk_filetypes,
            defaultextension="",
            initialdir=initialdir,
            initialfile="waveform",
            typevariable=ft_var,
        )
        if fname in ("", ()):
            return None
        _mpl.rcParams["savefig.directory"] = os.path.dirname(str(fname))
        extension = None if pathlib.Path(fname).suffix[1:] else filetypes[ft_var.get()][0]
        try:
            self.canvas.figure.savefig(fname, format=extension)
            return fname
        except Exception as e:
            messagebox.showerror("保存失败", str(e))
            return None


class App:
    def __init__(self, root):
        self.root = root
        root.title("JLinkScope - 非侵入式 J-Link 实时示波器（固件零改动）")
        root.geometry("1440x900")
        root.protocol("WM_DELETE_WINDOW", self.on_close)

        self.symbols_info = {}       # name -> {addr, size, signed, type}
        self.replay_choices = None   # non-None when replay mode active
        self.replay = None           # (t, data_dict, label_dict, note)

        # channels: list of dicts {name, group, scale, offset, unit, color}
        self.channels = []
        self.ch_buf = {}             # name -> (ts_list, vs_raw_list, vs_scaled_list)
        self.group_titles = {}       # group int -> subplot title str

        # AI AUTO bridge (only listening on 127.0.0.1 while enabled)
        self.ai_bridge = None
        self.ai_auto_var = tk.BooleanVar(value=False)

        self.paused_plot = False
        self.mode = "live"           # "live" | "replay"
        self.sampling_ui = False     # UI flag reflecting start/stop button

        # recording state
        self.rec_file = None
        self.rec_writer = None
        self.rec_names = []
        self.rec_count = 0
        self.rec_t0 = None
        self.rec_last_flush = 0.0

        # cursors (x positions in plotted coordinate)
        self.cursor_a = None
        self.cursor_b = None
        self.cursor_lines = []

        # motor write confirm flag
        self.motor_write_confirmed = False
        self._status_fut = None
        self._status_poll_busy = False

        # worker thread
        self.worker = ScopeWorker()
        self.worker.start()

        self._build_ui()
        self.load_axf(self.axf_var.get(), silent=True)
        self.root.after(40, self._tick)
        self.root.after(300, self._status_tick)
        if "--ai-auto" in sys.argv:
            self.ai_auto_var.set(True)
            self.toggle_ai_auto()

    # ================= UI construction =================
    def _build_ui(self):
        root = self.root
        # ---- top toolbar ----
        top = ttk.Frame(root, padding=(6, 4))
        top.pack(side=tk.TOP, fill=tk.X)

        ttk.Label(top, text="AXF:").pack(side=tk.LEFT)
        self.axf_var = tk.StringVar(value=DEFAULT_AXf if os.path.isfile(DEFAULT_AXf) else "")
        ttk.Entry(top, textvariable=self.axf_var, width=40).pack(side=tk.LEFT, padx=2)
        ttk.Button(top, text="浏览", width=5, command=self.browse_axf).pack(side=tk.LEFT)
        ttk.Button(top, text="载入符号", width=8, command=lambda: self.load_axf(self.axf_var.get())).pack(side=tk.LEFT, padx=(2, 10))

        ttk.Label(top, text="器件:").pack(side=tk.LEFT)
        self.dev_var = tk.StringVar(value="Cortex-M0")
        ttk.Entry(top, textvariable=self.dev_var, width=10).pack(side=tk.LEFT, padx=2)
        ttk.Label(top, text="SWD kHz:").pack(side=tk.LEFT)
        self.swd_var = tk.StringVar(value="8000")
        ttk.Combobox(top, textvariable=self.swd_var, width=7, state="readonly",
                     values=("4000", "8000", "12000")).pack(side=tk.LEFT, padx=2)

        self.btn_conn = ttk.Button(top, text="连接 J-Link", command=self.toggle_connect)
        self.btn_conn.pack(side=tk.LEFT, padx=(6, 4))
        self.conn_lbl = ttk.Label(top, text="● 未连接", foreground="#999999", font=("Microsoft YaHei UI", 10, "bold"))
        self.conn_lbl.pack(side=tk.LEFT, padx=4)

        tk.Checkbutton(top, text="AI AUTO 调试", variable=self.ai_auto_var, command=self.toggle_ai_auto,
                       font=("Microsoft YaHei UI", 10, "bold"), fg="#b00020", selectcolor="#ffd6d6",
                       activeforeground="#b00020", padx=4).pack(side=tk.LEFT, padx=(14, 2))
        self.ai_top_lbl = ttk.Label(top, text="", foreground="#b00020", font=("Microsoft YaHei UI", 9, "bold"))
        self.ai_top_lbl.pack(side=tk.LEFT, padx=2)

        # ---- main paned window ----
        pw = ttk.Panedwindow(root, orient=tk.HORIZONTAL)
        pw.pack(fill=tk.BOTH, expand=True, padx=4, pady=2)

        # left scrollable panel
        left_outer = ttk.Frame(pw, width=370)
        left_canvas = tk.Canvas(left_outer, highlightthickness=0)
        left_sb = ttk.Scrollbar(left_outer, orient=tk.VERTICAL, command=left_canvas.yview)
        left_inner = ttk.Frame(left_canvas)
        left_inner.bind("<Configure>", lambda e: left_canvas.configure(scrollregion=left_canvas.bbox("all")))
        left_canvas.create_window((0, 0), window=left_inner, anchor="nw", width=348)
        left_canvas.configure(yscrollcommand=left_sb.set)
        left_canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        left_sb.pack(side=tk.RIGHT, fill=tk.Y)
        # mouse wheel scroll
        left_canvas.bind_all("<MouseWheel>", lambda e: left_canvas.yview_scroll(int(-e.delta / 120), "units")
                             if self._cursor_in_widget(left_canvas) else None)
        pw.add(left_outer, weight=0)

        # right waveform panel
        right = ttk.Frame(pw)
        pw.add(right, weight=1)

        self._build_left(left_inner)
        self._build_right(right)

    def _cursor_in_widget(self, w):
        try:
            x, y = w.winfo_pointerxy()
            wx, wy = w.winfo_rootx(), w.winfo_rooty()
            return wx <= x <= wx + w.winfo_width() and wy <= y <= wy + w.winfo_height()
        except Exception:
            return False

    def _build_left(self, L):
        # ---- 0. AI AUTO status ----
        f_ai = ttk.LabelFrame(L, text="AI AUTO 调试（AI 直接在本窗口操作）", padding=4)
        f_ai.pack(fill=tk.X, padx=4, pady=3)
        self.ai_state_lbl = ttk.Label(
            f_ai, text="未开启。勾选顶栏「AI AUTO 调试」后，AI 可自动连 J-Link、摆放变量/波形、读写电机变量。",
            foreground="#555555", wraplength=330, justify=tk.LEFT)
        self.ai_state_lbl.pack(fill=tk.X)
        self.ai_last_lbl = ttk.Label(f_ai, text="最近 AI 操作：无", foreground="#1a5c9a",
                                     wraplength=330, justify=tk.LEFT, font=("Microsoft YaHei UI", 8))
        self.ai_last_lbl.pack(fill=tk.X, pady=(2, 0))

        # ---- 1. Symbol picker ----
        f_sym = ttk.LabelFrame(L, text="1. 变量符号选择（来自 .axf DWARF，含静态变量）", padding=4)
        f_sym.pack(fill=tk.X, padx=4, pady=3)
        sr = ttk.Frame(f_sym)
        sr.pack(fill=tk.X)
        self.sym_search = tk.StringVar()
        self.sym_search.trace_add("write", lambda *_: self.refresh_symbol_list())
        ttk.Entry(sr, textvariable=self.sym_search).pack(side=tk.LEFT, fill=tk.X, expand=True)
        ttk.Button(sr, text="清除", width=5, command=lambda: self.sym_search.set("")).pack(side=tk.LEFT, padx=2)

        qf = ttk.Frame(f_sym)
        qf.pack(fill=tk.X, pady=2)
        for txt, pref in (("全部", ""), ("g_il", "g_il."), ("g_spd", "g_spd."), ("g_board", "g_board.")):
            ttk.Button(qf, text=txt, width=7,
                       command=lambda p=pref: self.sym_search.set(p)).pack(side=tk.LEFT, padx=1)

        self.sym_tree = ttk.Treeview(f_sym, columns=("type",), show="headings", height=8, selectmode="extended")
        self.sym_tree.heading("type", text="变量名 / 类型")
        self.sym_tree.column("type", width=320, anchor="w")
        sym_sb = ttk.Scrollbar(f_sym, orient=tk.VERTICAL, command=self.sym_tree.yview)
        self.sym_tree.configure(yscrollcommand=sym_sb.set)
        self.sym_tree.pack(side=tk.LEFT, fill=tk.X, expand=True)
        sym_sb.pack(side=tk.LEFT, fill=tk.Y)
        self.sym_tree.bind("<Double-1>", lambda e: self.add_selected_symbols())
        ttk.Button(f_sym, text="↓ 添加选中变量到通道（或双击）", command=self.add_selected_symbols).pack(fill=tk.X, pady=2)

        # ---- 2. Active channels ----
        f_ch = ttk.LabelFrame(L, text="2. 已选通道（双击改 倍率/偏移/单位/分组）", padding=4)
        f_ch.pack(fill=tk.X, padx=4, pady=3)
        cols = ("name", "group", "unit")
        self.ch_tree = ttk.Treeview(f_ch, columns=cols, show="headings", height=5, selectmode="browse")
        self.ch_tree.heading("name", text="通道 (曲线名)")
        self.ch_tree.heading("group", text="组")
        self.ch_tree.heading("unit", text="单位/量程")
        self.ch_tree.column("name", width=175, anchor="w")
        self.ch_tree.column("group", width=32, anchor="center")
        self.ch_tree.column("unit", width=110, anchor="w")
        self.ch_tree.pack(fill=tk.X)
        self.ch_tree.bind("<Double-1>", self.edit_selected_channel)

        er = ttk.Frame(f_ch)
        er.pack(fill=tk.X, pady=2)
        ttk.Label(er, text="倍率").pack(side=tk.LEFT)
        self.ed_scale = tk.StringVar(value="1.0")
        ttk.Entry(er, textvariable=self.ed_scale, width=9).pack(side=tk.LEFT, padx=1)
        ttk.Label(er, text="偏移").pack(side=tk.LEFT)
        self.ed_offset = tk.StringVar(value="0")
        ttk.Entry(er, textvariable=self.ed_offset, width=7).pack(side=tk.LEFT, padx=1)
        ttk.Label(er, text="组").pack(side=tk.LEFT)
        self.ed_group = tk.StringVar(value="1")
        ttk.Combobox(er, textvariable=self.ed_group, width=3,
                     values=tuple(str(i) for i in range(1, MAX_GROUPS + 1))).pack(side=tk.LEFT, padx=1)
        ttk.Label(er, text="单位").pack(side=tk.LEFT)
        self.ed_unit = tk.StringVar(value="")
        ttk.Entry(er, textvariable=self.ed_unit, width=5).pack(side=tk.LEFT, padx=1)
        ttk.Button(er, text="应用", width=5, command=self.apply_channel_edit).pack(side=tk.LEFT, padx=2)

        br = ttk.Frame(f_ch)
        br.pack(fill=tk.X)
        ttk.Button(br, text="上移", width=6, command=lambda: self.move_channel(-1)).pack(side=tk.LEFT)
        ttk.Button(br, text="下移", width=6, command=lambda: self.move_channel(1)).pack(side=tk.LEFT, padx=2)
        ttk.Button(br, text="移除", width=6, command=self.remove_selected_channel).pack(side=tk.LEFT)
        ttk.Button(br, text="清空", width=6, command=self.clear_channels).pack(side=tk.LEFT, padx=2)

        # presets
        pf = ttk.LabelFrame(L, text="一键电机观测预设", padding=4)
        pf.pack(fill=tk.X, padx=4, pady=3)
        for i, (label, _names, _groups) in enumerate(PRESETS):
            ttk.Button(pf, text=label, width=17,
                       command=lambda idx=i: self.apply_preset(idx)).grid(row=i // 2, column=i % 2, padx=2, pady=2, sticky="ew")

        # ---- 3. Sampling control ----
        f_smp = ttk.LabelFrame(L, text="3. 采样控制（非侵入 SWD 后台读取）", padding=4)
        f_smp.pack(fill=tk.X, padx=4, pady=3)
        r1 = ttk.Frame(f_smp)
        r1.pack(fill=tk.X)
        ttk.Label(r1, text="目标采样率:").pack(side=tk.LEFT)
        self.rate_var = tk.StringVar(value="自动")
        cb = ttk.Combobox(r1, textvariable=self.rate_var, width=7, state="readonly",
                          values=("自动", "100", "200", "300", "400", "500", "800", "1000"))
        cb.pack(side=tk.LEFT, padx=3)
        cb.bind("<<ComboboxSelected>>", lambda e: self.update_block_info())

        ttk.Label(r1, text="窗口(s):").pack(side=tk.LEFT, padx=(8, 2))
        self.win_var = tk.StringVar(value="1.0")
        ttk.Combobox(r1, textvariable=self.win_var, width=5, state="readonly",
                     values=("0.2", "0.5", "1.0", "2.0", "5.0", "10.0", "30.0")).pack(side=tk.LEFT)

        self.est_lbl = ttk.Label(f_smp, text="选择通道后显示可支持的采样率", foreground="#555555", wraplength=330)
        self.est_lbl.pack(fill=tk.X, pady=2)

        r2 = ttk.Frame(f_smp)
        r2.pack(fill=tk.X, pady=2)
        self.btn_start = ttk.Button(r2, text="▶ 开始采样", command=self.start_sampling)
        self.btn_start.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)
        self.btn_stop = ttk.Button(r2, text="■ 停止", command=self.stop_sampling, state=tk.DISABLED)
        self.btn_stop.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)

        r3 = ttk.Frame(f_smp)
        r3.pack(fill=tk.X)
        self.btn_pause = ttk.Button(r3, text="暂停显示", command=self.toggle_pause)
        self.btn_pause.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=1)
        ttk.Button(r3, text="清空波形", command=self.clear_buffers).pack(side=tk.LEFT, padx=1)
        self.disp_mode = tk.StringVar(value="分组显示")
        ttk.Combobox(r3, textvariable=self.disp_mode, width=9, state="readonly",
                     values=("分组显示", "全部叠加")).pack(side=tk.LEFT, padx=2)

        # ---- 4. Trigger ----
        f_tr = ttk.LabelFrame(L, text="4. 触发捕获（抓故障/启动切换瞬间）", padding=4)
        f_tr.pack(fill=tk.X, padx=4, pady=3)
        tr1 = ttk.Frame(f_tr)
        tr1.pack(fill=tk.X)
        self.trig_en = tk.BooleanVar(value=False)
        ttk.Checkbutton(tr1, text="启用触发", variable=self.trig_en).pack(side=tk.LEFT)
        ttk.Label(tr1, text="源:").pack(side=tk.LEFT, padx=(6, 1))
        self.trig_src = tk.StringVar()
        self.trig_src_cb = ttk.Combobox(tr1, textvariable=self.trig_src, width=18, state="readonly", values=())
        self.trig_src_cb.pack(side=tk.LEFT)

        tr2 = ttk.Frame(f_tr)
        tr2.pack(fill=tk.X, pady=1)
        self.trig_mode_lbl = tk.StringVar(value="上升沿 rising")
        ttk.Combobox(tr2, textvariable=self.trig_mode_lbl, width=14, state="readonly",
                     values=[x[0] for x in TRIG_MODES]).pack(side=tk.LEFT)
        ttk.Label(tr2, text="阈值(原始值):").pack(side=tk.LEFT, padx=3)
        self.trig_lvl = tk.StringVar(value="50")
        ttk.Entry(tr2, textvariable=self.trig_lvl, width=8).pack(side=tk.LEFT)

        tr3 = ttk.Frame(f_tr)
        tr3.pack(fill=tk.X)
        ttk.Label(tr3, text="捕获窗口(s):").pack(side=tk.LEFT)
        self.trig_win = tk.StringVar(value="2.0")
        ttk.Combobox(tr3, textvariable=self.trig_win, width=5, state="readonly",
                     values=("0.5", "1.0", "2.0", "5.0")).pack(side=tk.LEFT, padx=2)
        ttk.Label(tr3, text="预触发%:").pack(side=tk.LEFT)
        self.trig_pre = tk.StringVar(value="30")
        ttk.Entry(tr3, textvariable=self.trig_pre, width=5).pack(side=tk.LEFT, padx=2)
        self.trig_rearm = tk.BooleanVar(value=False)
        ttk.Checkbutton(tr3, text="重复触发", variable=self.trig_rearm).pack(side=tk.LEFT)

        trb = ttk.Frame(f_tr)
        trb.pack(fill=tk.X, pady=2)
        ttk.Button(trb, text="布防触发并开始", command=self.arm_trigger_and_start).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)
        self.trig_state_lbl = ttk.Label(f_tr, text="触发：未布防", foreground="#555555")
        self.trig_state_lbl.pack(anchor="w")

        # ---- 5. Motor control (write variables) ----
        f_mc = ttk.LabelFrame(L, text="5. 电机控制（直接 SWD 写变量，非侵入）", padding=4)
        f_mc.pack(fill=tk.X, padx=4, pady=3)
        mr1 = ttk.Frame(f_mc)
        mr1.pack(fill=tk.X)
        ttk.Label(mr1, text="spd_ref:").pack(side=tk.LEFT)
        self.spd_set = tk.StringVar(value="1600")
        ttk.Entry(mr1, textvariable=self.spd_set, width=8).pack(side=tk.LEFT, padx=2)
        ttk.Button(mr1, text="写入转速", command=lambda: self.write_motor_var("spd_ref", self.spd_set.get())).pack(side=tk.LEFT)
        ttk.Button(mr1, text="刷新读数", command=self.refresh_motor_status).pack(side=tk.RIGHT)

        mr2 = ttk.Frame(f_mc)
        mr2.pack(fill=tk.X, pady=2)
        for v in ("500", "1000", "1600"):
            ttk.Button(mr2, text=v + "rpm", width=7,
                       command=lambda vv=v: (self.spd_set.set(vv), self.write_motor_var("spd_ref", vv))).pack(side=tk.LEFT, padx=2)
        ttk.Button(mr2, text="启动", width=7, command=lambda: self.write_motor_var("run_req", 1)).pack(side=tk.LEFT, padx=4)
        ttk.Button(mr2, text="停机", width=7, command=lambda: self.write_motor_var("run_req", 0)).pack(side=tk.LEFT, padx=2)

        self.mc_state_lbl = ttk.Label(f_mc, text="spd_ref=? run_req=? moe_on=? fault=?",
                                      font=("Consolas", 9), wraplength=330)
        self.mc_state_lbl.pack(fill=tk.X, pady=2)

        # ---- 6. Record / export / replay ----
        f_rec = ttk.LabelFrame(L, text="6. 录制 / 导出 / 回放", padding=4)
        f_rec.pack(fill=tk.X, padx=4, pady=3)
        rr1 = ttk.Frame(f_rec)
        rr1.pack(fill=tk.X, pady=1)
        self.btn_rec = ttk.Button(rr1, text="● 录制 CSV", command=self.toggle_recording)
        self.btn_rec.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=1)
        ttk.Button(rr1, text="导出缓冲 CSV", command=self.export_buffer_csv).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=1)
        rr2 = ttk.Frame(f_rec)
        rr2.pack(fill=tk.X, pady=1)
        ttk.Button(rr2, text="回放 CSV / data.txt", command=self.open_replay).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=1)
        self.btn_back_live = ttk.Button(rr2, text="返回实时", command=self.back_to_live, state=tk.DISABLED)
        self.btn_back_live.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=1)

        self.left_hint = ttk.Label(L, text="提示：曲线分组号 1~6 对应最多 6 个子图，同组曲线画在一起便于对比跟随。\n"
                                           "光标：鼠标左键放 A 标、右键放 B 标（工具栏缩放模式下为缩放）。",
                                   foreground="#666666", wraplength=335, justify=tk.LEFT)
        self.left_hint.pack(fill=tk.X, padx=6, pady=4)

    def _build_right(self, R):
        # status strip
        self.stat_lbl = ttk.Label(R, text="就绪。连接 J-Link 后点击「▶ 开始采样」（全程不暂停 CPU、不改固件）。",
                                  anchor="w", font=("Microsoft YaHei UI", 9))
        self.stat_lbl.pack(side=tk.TOP, fill=tk.X, padx=6, pady=3)

        self.fig = Figure(figsize=(8, 6), dpi=100, tight_layout=True)
        self.axes = [self.fig.add_subplot(4, 1, i + 1) for i in range(4)]
        self.canvas = FigureCanvasTkAgg(self.fig, master=R)
        self.canvas.get_tk_widget().pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        self.toolbar = ChineseNavigationToolbar(self.canvas, R, pack_toolbar=False)
        self.toolbar.update()
        self.toolbar.pack(side=tk.TOP, fill=tk.X)

        self.cursor_lbl = tk.Text(R, height=4, font=("Consolas", 9), background="#f7f7f7")
        self.cursor_lbl.pack(side=tk.TOP, fill=tk.X, padx=4, pady=2)
        self.cursor_lbl.configure(state=tk.DISABLED)

        self.canvas.mpl_connect("button_press_event", self._on_click)
        self._rebuild_axes_layout(2)

    # ================= AI AUTO bridge =================
    def toggle_ai_auto(self):
        if self.ai_auto_var.get():
            try:
                if self.ai_bridge is None:
                    self.ai_bridge = AiBridge(self)
                port = self.ai_bridge.start()
            except Exception as e:
                self.ai_auto_var.set(False)
                self.ai_bridge = None
                messagebox.showerror("AI AUTO 开启失败", str(e))
                return
            self.ai_state_lbl.configure(
                text="已开启：本机接口 127.0.0.1:%d。AI 现在可以直接在本窗口连 J-Link、摆放变量与波形、写转速/启停。" % port,
                foreground="#1a9c3c")
            self.ai_top_lbl.configure(text="● AI 已接管")
            self.ai_last_lbl.configure(text="最近 AI 操作：开关已开启，等待指令")
        else:
            self._stop_ai_bridge()
            self.ai_state_lbl.configure(
                text="未开启。勾选顶栏「AI AUTO 调试」后，AI 可自动连 J-Link、摆放变量/波形、读写电机变量。",
                foreground="#555555")
            self.ai_top_lbl.configure(text="")

    def _stop_ai_bridge(self):
        if self.ai_bridge is not None:
            try:
                self.ai_bridge.stop()
            except Exception:
                pass
            self.ai_bridge = None

    # ================= Axes / Plotting =================
    def _rebuild_axes_layout(self, ngroups):
        ngroups = max(1, min(MAX_GROUPS, ngroups))
        if len(getattr(self, "_layout_axes", [])) == ngroups:
            return
        for ax in self.axes:
            ax.clear()
            ax.remove()
        self.axes = [self.fig.add_subplot(ngroups, 1, i + 1) for i in range(ngroups)]
        self._layout_axes = list(self.axes)
        self.cursor_lines = []
        self.fig.tight_layout()

    def update_block_info(self):
        names = [c["name"] for c in self.channels]
        hz, nbytes = channel_hint_max_hz(names, self.symbols_info)
        est_nblocks = len(pack_blocks(self.symbols_info, names)) if names and self.symbols_info else 0
        if self.mode == "replay":
            self.est_lbl.configure(text="回放模式（离线数据，不进行 J-Link 采样）")
        elif names:
            self.est_lbl.configure(text="当前通道：%d 个内存块、共 %d 字节；估算采样上限约 %.0f Hz" % (est_nblocks, nbytes, hz))
        else:
            self.est_lbl.configure(text="未选择通道")

    def refresh_symbol_list(self):
        q = self.sym_search.get().strip().lower()
        self.sym_tree.delete(*self.sym_tree.get_children())
        items = self.replay_choices if self.replay_choices is not None else list(self.symbols_info.keys())
        shown = 0
        for name in items:
            if q and q not in name.lower():
                continue
            typ = ("回放列" if self.replay_choices is not None else self.symbols_info[name]["type"])
            label = name if self.replay_choices is not None else "%s   (%s)" % (name, typ)
            self.sym_tree.insert("", tk.END, iid=name, values=(label,))
            shown += 1
            if shown >= 1500:
                break

    def load_axf(self, path, silent=False):
        if not path or not os.path.isfile(path):
            if not silent:
                messagebox.showwarning("提示", "找不到 AXF 文件：\n" + path)
            return
        try:
            syms = parse_dwarf_symbols(path)
            self.symbols_info = syms
            if self.replay_choices is None:
                self.refresh_symbol_list()
            self.update_block_info()
            if not silent:
                messagebox.showinfo("符号加载完成", "从 %s 解析出 %d 个可观测标量符号（含结构体成员）。" % (os.path.basename(path), len(syms)))
        except Exception as e:
            if not silent:
                messagebox.showerror("解析 AXF 失败", str(e))

    def browse_axf(self):
        p = filedialog.askopenfilename(title="选择 Keil 生成的 .axf 文件", filetypes=[("AXF files", "*.axf *.elf"), ("All", "*.*")])
        if p:
            self.axf_var.set(p)
            self.load_axf(p)

    # ================= Channel management =================
    def add_selected_symbols(self):
        sel = self.sym_tree.selection()
        added = False
        for name in sel:
            if self.mode == "replay":
                if self.replay and name not in self.replay[1]:
                    continue
            else:
                if name not in self.symbols_info:
                    continue
            if any(c["name"] == name for c in self.channels):
                continue
            sc, off, unit = default_unit(name, self.symbols_info)
            grp = (len(self.channels) % 4) + 1
            self.channels.append({"name": name, "group": grp, "scale": sc, "offset": off, "unit": unit})
            self.ch_buf[name] = ([], [], [])
            added = True
        if added:
            self._refresh_ch_tree()
            self.update_block_info()
            if self.mode == "replay":
                self._plot_replay()

    def _refresh_ch_tree(self):
        self.ch_tree.delete(*self.ch_tree.get_children())
        for i, c in enumerate(self.channels):
            u = c["unit"] or ("x%g" % c["scale"] if c["scale"] != 1.0 else "")
            self.ch_tree.insert("", tk.END, iid=str(i), values=(c["name"], c["group"], u))
        names = [c["name"] for c in self.channels]
        self.trig_src_cb["values"] = tuple(names)
        if names and self.trig_src.get() not in names:
            self.trig_src.set(names[0])

    def edit_selected_channel(self, _event=None):
        sel = self.ch_tree.selection()
        if not sel:
            return
        c = self.channels[int(sel[0])]
        self.ed_scale.set("%.6g" % c["scale"])
        self.ed_offset.set("%.6g" % c["offset"])
        self.ed_group.set(str(c["group"]))
        self.ed_unit.set(c["unit"])

    def apply_channel_edit(self):
        sel = self.ch_tree.selection()
        if not sel:
            return
        c = self.channels[int(sel[0])]
        try:
            c["scale"] = float(self.ed_scale.get())
            c["offset"] = float(self.ed_offset.get())
            c["group"] = max(1, min(MAX_GROUPS, int(self.ed_group.get())))
            c["unit"] = self.ed_unit.get().strip()
        except ValueError:
            messagebox.showwarning("提示", "倍率/偏移/分组请输入有效数字")
            return
        self._refresh_ch_tree()
        self.ch_tree.selection_set(str(self.channels.index(c)))

    def move_channel(self, d):
        sel = self.ch_tree.selection()
        if not sel:
            return
        i = int(sel[0])
        j = i + d
        if 0 <= j < len(self.channels):
            self.channels[i], self.channels[j] = self.channels[j], self.channels[i]
            self._refresh_ch_tree()
            self.ch_tree.selection_set(str(j))

    def remove_selected_channel(self):
        sel = self.ch_tree.selection()
        if not sel:
            return
        c = self.channels.pop(int(sel[0]))
        self.ch_buf.pop(c["name"], None)
        self._refresh_ch_tree()
        self.update_block_info()

    def clear_channels(self):
        self.channels = []
        self.ch_buf.clear()
        self._refresh_ch_tree()
        self.update_block_info()

    def apply_preset(self, idx):
        label, names, groups = PRESETS[idx]
        self.clear_channels()
        # When user changes channels, also drop stale trigger-source selection
        added_any = False
        for name, g in zip(names, groups):
            if name not in self.symbols_info:
                continue
            sc, off, unit = default_unit(name, self.symbols_info)
            self.channels.append({"name": name, "group": g, "scale": sc, "offset": off, "unit": unit})
            self.ch_buf[name] = ([], [], [])
            added_any = True
        if not added_any:
            messagebox.showwarning("提示", "当前 AXF 中未找到该预设的变量，请先「载入符号」对应工程的 AXF。")
        self._refresh_ch_tree()
        self.update_block_info()
        # auto-set a sensible trigger level if current source preset relevant? leave manual.

    def clear_buffers(self):
        for k in self.ch_buf:
            self.ch_buf[k] = ([], [], [])
        self.cursor_a = self.cursor_b = None
        for ln in self.cursor_lines:
            try:
                ln.remove()
            except Exception:
                pass
        self.cursor_lines = []
        self._draw_cursor_labels()

    # ================= J-Link connect =================
    def is_connected(self):
        return self.worker.stats.get("connected", False)

    def _connect_jlink_impl(self):
        if self.mode == "replay":
            self.back_to_live()
        dll = DEFAULT_DLL
        sn = self.worker.submit(self.worker.connect_jlink, dll, self.dev_var.get().strip() or "Cortex-M0",
                                int(self.swd_var.get()), "SWD").result(timeout=20)
        self.conn_lbl.configure(text="● 已连接 (SN %s)" % sn, foreground="#1a9c3c")
        self.btn_conn.configure(text="断开 J-Link")
        self.refresh_motor_status()
        return sn

    def toggle_connect(self):
        if self.is_connected():
            self.stop_sampling()
            self.worker.submit(self.worker.disconnect_jlink).result(timeout=5)
            self.conn_lbl.configure(text="● 未连接", foreground="#999999")
            self.btn_conn.configure(text="连接 J-Link")
        else:
            try:
                self._connect_jlink_impl()
            except Exception as e:
                messagebox.showerror("连接 J-Link 失败",
                                     str(e) + "\n\n注意：J-Link 同一时刻只能被一个程序独占使用。\n请先关闭 LKScope、Keil Debug 会话或官方 J-Scope，再重试。")
                self.conn_lbl.configure(text="● 未连接", foreground="#cc3333")

    # ================= Sampling control =================
    def _make_trig_cfg(self):
        if not self.trig_en.get():
            return None
        src = self.trig_src.get()
        if src not in [c["name"] for c in self.channels]:
            raise ValueError("触发源变量必须先在通道列表中")
        mlabel = self.trig_mode_lbl.get()
        mmode = dict(TRIG_MODES)[mlabel]
        level = float(self.trig_lvl.get())
        pre_pct = max(5.0, min(85.0, float(self.trig_pre.get())))
        win_s = float(self.trig_win.get())
        return {"name": src, "mode": mmode, "level": level, "pre_ratio": pre_pct / 100.0,
                "window_s": win_s, "auto_rearm": bool(self.trig_rearm.get())}

    def _start_sampling_impl(self, clear=True):
        """Start sampling without messagebox popups; raises on error (used by AI bridge)."""
        if not self.is_connected():
            raise RuntimeError("请先连接 J-Link")
        names = [c["name"] for c in self.channels]
        if not names:
            raise RuntimeError("请先选择要观测的通道")
        if self.mode == "replay":
            self.back_to_live()
        tcfg = self._make_trig_cfg()
        rate_txt = self.rate_var.get()
        target_hz = 0 if rate_txt == "自动" else int(rate_txt)
        self.clear_buffers()
        self._reset_timestamps = True
        hz_set, desc = self.worker.submit(self.worker.start_sampling, names, self.symbols_info,
                                          target_hz, tcfg).result(timeout=5)
        self.sampling_ui = True
        self.btn_start.configure(state=tk.DISABLED)
        self.btn_stop.configure(state=tk.NORMAL)
        self.stat_lbl.configure(text="采样中：设定 %.0f Hz | %s" % (hz_set, desc))
        if tcfg:
            self.trig_state_lbl.configure(text="触发：已布防，等待触发条件（%s %g）…" % (self.trig_mode_lbl.get(), tcfg["level"]),
                                          foreground="#b8860b")
        return hz_set, desc

    def start_sampling(self, clear=True):
        if not self.is_connected():
            messagebox.showwarning("提示", "请先点击「连接 J-Link」")
            return
        names = [c["name"] for c in self.channels]
        if not names:
            messagebox.showwarning("提示", "请先选择要观测的通道（可用预设一键添加）")
            return
        try:
            self._start_sampling_impl(clear=clear)
        except Exception as e:
            messagebox.showerror("启动采样失败", str(e))
            return

    def stop_sampling(self):
        if self.sampling_ui:
            try:
                self.worker.submit(self.worker.stop_sampling).result(timeout=3)
            except Exception:
                pass
        self.sampling_ui = False
        self.btn_start.configure(state=tk.NORMAL)
        self.btn_stop.configure(state=tk.DISABLED)
        if self.trig_en.get() and self.worker.stats.get("trig_state") != "done":
            self.trig_state_lbl.configure(text="触发：已手动停止", foreground="#555555")
        if self.rec_file is not None:
            self.toggle_recording()

    def arm_trigger_and_start(self):
        self.trig_en.set(True)
        # guard: verify trigger source exists (auto-pick if current invalid)
        names = [c["name"] for c in self.channels]
        if not self.trig_src.get() or self.trig_src.get() not in names:
            if names:
                self.trig_src.set(names[0])
        # sensible default threshold = half of recent observed range if possible, else 0
        self.start_sampling(clear=True)

    def toggle_pause(self):
        self.paused_plot = not self.paused_plot
        self.btn_pause.configure(text="恢复显示" if self.paused_plot else "暂停显示")

    # ================= Motor variable writes =================
    def _confirm_motor_write(self):
        if self.motor_write_confirmed:
            return True
        ok = messagebox.askokcancel("安全确认", "即将通过 SWD 直接写入电机控制变量（run_req / spd_ref）。\n\n"
                                              "请确认电机当前安装与供电安全，允许软件启停和调速。\n本会话后续写入不再弹窗确认。")
        if ok:
            self.motor_write_confirmed = True
        return ok

    def write_motor_var(self, name, value):
        if not self.is_connected():
            messagebox.showwarning("提示", "请先连接 J-Link")
            return
        if not self._confirm_motor_write():
            return
        try:
            rb = self.worker.submit(self.worker.write_var, name, value, self.symbols_info).result(timeout=5)
            # refresh whole status line right after write
            self.refresh_motor_status(force=True)
            return rb
        except Exception as e:
            messagebox.showerror("写入失败", str(e))

    def refresh_motor_status(self, force=False):
        if not self.is_connected():
            return
        if self._status_fut is not None and not self._status_fut.done():
            return  # previous status read still in flight

        def job():
            names = [n for n in ("spd_ref", "run_req", "g_board.moe_on", "fault_code", "g_spd.speed_fb_rpm", "stop_reason")
                     if n in self.symbols_info]
            if not names:
                return {}
            return self.worker.submit(self.worker.read_vars, names, self.symbols_info)

        fut = job()
        self._status_fut = fut
        self.root.after(30, self._poll_status_fut)

    def _poll_status_fut(self):
        fut = self._status_fut
        if fut is None:
            return
        if not fut.done():
            self.root.after(50, self._poll_status_fut)
            return
        self._status_fut = None
        try:
            v = fut.result()
        except Exception:
            return
        self.mc_state_lbl.configure(text="spd_ref=%(spd_ref)s  run_req=%(run_req)s  moe=%(g_board.moe_on)s  fault=%(fault_code)s  spd=%(g_spd.speed_fb_rpm)s" % {
            k: v.get(k, "?") for k in ("spd_ref", "run_req", "g_board.moe_on", "fault_code", "g_spd.speed_fb_rpm")
        })

    # ================= Recording / Export / Replay =================
    def toggle_recording(self):
        if self.rec_file is not None:
            try:
                self.rec_file.close()
            except Exception:
                pass
            n = self.rec_count
            self.rec_file = None
            self.rec_writer = None
            self.btn_rec.configure(text="● 录制 CSV")
            messagebox.showinfo("录制完成", "已保存 %d 个采样点到 CSV。" % n)
            return
        names = [c["name"] for c in self.channels]
        if not names:
            messagebox.showwarning("提示", "请先添加通道")
            return
        path = filedialog.asksaveasfilename(title="保存录制 CSV", defaultextension=".csv",
                                            initialfile="jscope_%s.csv" % time.strftime("%Y%m%d_%H%M%S"),
                                            filetypes=[("CSV", "*.csv")])
        if not path:
            return
        try:
            f = open(path, "w", newline="", encoding="utf-8-sig")
            w = csv.writer(f)
            w.writerow(["t_s", "seq"] + names)
            f.flush()
            self.rec_file = f
            self.rec_writer = w
            self.rec_names = list(names)
            self.rec_count = 0
            self.rec_t0 = None
            self.rec_last_flush = time.time()
            self.btn_rec.configure(text="■ 停止录制")
        except Exception as e:
            messagebox.showerror("创建文件失败", str(e))

    def _record_rows(self, batch):
        if self.rec_writer is None:
            return
        for seq, t_rel, vals in batch:
            if self.rec_t0 is None:
                self.rec_t0 = t_rel
            self.rec_writer.writerow(["%.6f" % (t_rel - self.rec_t0), seq] + list(vals))
            self.rec_count += 1
        if time.time() - self.rec_last_flush > 1.0:
            self.rec_file.flush()
            self.rec_last_flush = time.time()

    def export_buffer_csv(self):
        names = [c["name"] for c in self.channels]
        if not names:
            messagebox.showwarning("提示", "当前没有通道数据")
            return
        if self.mode == "replay" and self.replay:
            t, data = self.replay[0], self.replay[1]
            path = filedialog.asksaveasfilename(defaultextension=".csv", filetypes=[("CSV", "*.csv")])
            if not path:
                return
            with open(path, "w", newline="", encoding="utf-8-sig") as f:
                w = csv.writer(f)
                cols = list(data.keys())
                w.writerow(["t_s"] + cols)
                for i in range(len(t)):
                    w.writerow(["%.6f" % t[i]] + [data[k][i] for k in cols])
            messagebox.showinfo("导出完成", "已导出回放数据到：\n" + path)
            return

        path = filedialog.asksaveasfilename(defaultextension=".csv", initialfile="export_buffer.csv",
                                            filetypes=[("CSV", "*.csv")])
        if not path:
            return
        # use first channel's timestamps as common time base, align other channels by index/nearest
        base_ts, _r, _s = self.ch_buf[names[0]]
        if not base_ts:
            messagebox.showinfo("提示", "缓冲区为空")
            return
        with open(path, "w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "seq"] + names)
            for i, tv in enumerate(base_ts):
                row = []
                for n in names:
                    ts, rs, _ss = self.ch_buf[n]
                    if i < len(rs):
                        row.append(rs[i])
                    else:
                        idx = max(0, min(len(ts) - 1, bisect.bisect_left(ts, tv)))
                        row.append(rs[idx] if rs else "")
                w.writerow(["%.6f" % (tv - base_ts[0]), i] + row)
        messagebox.showinfo("导出完成", "已导出最近 %d 个采样点到：\n%s" % (len(base_ts), path))

    def open_replay(self):
        path = filedialog.askopenfilename(title="选择要回放的 CSV / data.txt",
                                          filetypes=[("Data files", "*.csv *.txt"), ("All", "*.*")])
        if not path:
            return
        self.load_replay(path)

    def load_replay(self, path):
        try:
            t, data, choices, picks, note = load_replay_file(path)
        except Exception as e:
            messagebox.showerror("回放文件读取失败", str(e))
            return
        if self.sampling_ui:
            self.stop_sampling()
        self.mode = "replay"
        self.replay = (t, data, {k: k for k in choices}, note)
        self.replay_choices = choices
        self.clear_channels()
        for i, name in enumerate(picks):
            grp = (i // 2) + 1  # pair 2 traces per group for compact view
            self.channels.append({"name": name, "group": grp, "scale": 1.0, "offset": 0.0, "unit": "raw"})
            self.ch_buf[name] = ([], [], [])
        self._refresh_ch_tree()
        self.refresh_symbol_list()
        self.sym_tree.selection_set(picks[:1])
        self.btn_back_live.configure(state=tk.NORMAL)
        self.est_lbl.configure(text="回放中：%s | %d 点 | %s" % (os.path.basename(path), len(t), note))
        self._plot_replay()

    def back_to_live(self):
        self.mode = "live"
        self.replay = None
        self.replay_choices = None
        self.clear_channels()
        self._refresh_ch_tree()
        self.refresh_symbol_list()
        self.btn_back_live.configure(state=tk.DISABLED)
        self.est_lbl.configure(text="已返回实时模式，请重新选择通道或点预设")
        for ax in self.axes:
            ax.clear()
        self.canvas.draw_idle()

    # ================= Main periodic GUI tick =================
    def _tick(self):
        try:
            self._process_sample_queue()
            if self.mode == "live" and not self.paused_plot:
                self._plot_live()
            self._update_stat_strip()
        except Exception as e:
            self.stat_lbl.configure(text="GUI 更新异常: %s" % e)
        finally:
            self.root.after(50, self._tick)

    def _process_sample_queue(self):
        q = self.worker.sample_q
        for _ in range(200):  # bounded drain per tick
            try:
                kind_payload = q.get_nowait()
            except Exception:
                break
            kind = kind_payload[0]
            if kind == "live":
                batch = kind_payload[1]
                # ensure channel buffers exist even if user changed selection order
                wnames = self.worker.names
                for seq, t_rel, vals in batch:
                    for idx, name in enumerate(wnames):
                        if name in self.ch_buf:
                            ts, rs, ss = self.ch_buf[name]
                            ts.append(t_rel)
                            rs.append(vals[idx])
                # prune memory
                for name in list(self.ch_buf.keys()):
                    ts = self.ch_buf[name][0]
                    if len(ts) > MAX_BUF:
                        keep_from = MAX_BUF // 2
                        self.ch_buf[name] = (ts[keep_from:], self.ch_buf[name][1][keep_from:], [])
                self._record_rows(batch)
            elif kind == "capture":
                cap, trig_pos = kind_payload[1], kind_payload[2]
                # freeze: stop sampling UI state and load capture into buffers (time rebased to trigger point)
                self.sampling_ui = False
                self.btn_start.configure(state=tk.NORMAL)
                self.btn_stop.configure(state=tk.DISABLED)
                self.clear_buffers()
                wnames = self.worker.names
                # find trigger source index to compute t relative to trigger
                t_trig_est = cap[trig_pos][1] if (cap and 0 <= trig_pos < len(cap)) else (cap[0][1] if cap else 0.0)
                for _seq, t_rel, vals in cap:
                    for idx, name in enumerate(wnames):
                        if name in self.ch_buf:
                            ts, rs, _ = self.ch_buf[name]
                            ts.append(t_rel - t_trig_est)
                            rs.append(vals[idx])
                            self.ch_buf[name][2].append(vals[idx])
                self.trig_state_lbl.configure(text="已触发！捕获窗口已冻结（点「清空波形」或「布防触发并开始」继续）",
                                              foreground="#1a9c3c")
                self.paused_plot = False
                self._plot_live(force_full=True)
            elif kind == "error":
                self.stat_lbl.configure(text="采集线程错误: " + str(kind_payload[1]))

    def _update_stat_strip(self):
        st = self.worker.stats
        if st.get("error"):
            self.stat_lbl.configure(text="J-Link 状态异常: %s" % st["error"], foreground="#cc3333")
        elif st.get("running"):
            self.stat_lbl.configure(
                text="采样中  实测 %.1f Hz（设定 %.0f） | 间隔抖动 %.3f ms | 累计 %d 点 | 超拍 %d | 队列丢弃 %d | 缓冲保留 %.1f 秒" % (
                    st.get("rate_actual", 0.0), st.get("rate_set", 0.0), st.get("jitter_ms", 0.0),
                    st.get("count", 0), st.get("overruns", 0), st.get("dropped_q", 0),
                    (self.ch_buf[self.channels[0]["name"]][0][-1] - self.ch_buf[self.channels[0]["name"]][0][0])
                    if self.channels and self.ch_buf.get(self.channels[0]["name"], ([],))[0] else 0.0),
                foreground="#1a5c9a")
        if st.get("trig_state") == "done" and not st.get("running"):
            pass

    def _ch_lookup(self, name):
        for c in self.channels:
            if c["name"] == name:
                return c
        return {"name": name, "group": 1, "scale": 1.0, "offset": 0.0, "unit": ""}

    def _plot_live(self, force_full=False):
        names = [c["name"] for c in self.channels]
        if not names or (self.paused_plot and not force_full):
            return
        win = float(self.win_var.get()) or 1.0
        mode = self.disp_mode.get()
        ngroups = 1 if mode == "全部叠加" else max(1, min(MAX_GROUPS, max(c["group"] for c in self.channels)))
        self._rebuild_axes_layout(ngroups)

        # find global t_max among first channel
        first_ts = self.ch_buf[names[0]][0]
        t_end = first_ts[-1] if first_ts else 0.0
        t_min_lim = t_end - win

        # use matplotlib lines persistent update for speed? Redraw cleanly per tick (few points per window)
        for ax in self.axes:
            ax.clear()
        plotted_any = False
        for i, name in enumerate(names):
            c = self._ch_lookup(name)
            ts, rs, _ = self.ch_buf.get(name, ([], [], []))
            if not ts:
                continue
            # binary search window slice
            i0 = bisect.bisect_left(ts, t_min_lim)
            arr_t = np.asarray(ts[i0:], dtype=float)
            arr_v = np.asarray(rs[i0:], dtype=float) * c["scale"] + c["offset"]
            if len(arr_t) == 0:
                continue
            plotted_any = True
            ax_idx = 0 if mode == "全部叠加" else (c["group"] - 1)
            ax = self.axes[ax_idx]
            lbl = "%s (x%.4g%s)" % (name, c["scale"], c["unit"]) if c["scale"] != 1.0 or c["offset"] else name
            if c["unit"] and c["scale"] != 1.0:
                lbl = "%s [%s]" % (name, c["unit"])
            ax.plot(arr_t, arr_v, color=PALETTE[i % len(PALETTE)], lw=1.2, label=lbl)
            ax.grid(True, alpha=0.25)

        for idx, ax in enumerate(self.axes[:ngroups]):
            ax.set_xlim(t_min_lim if t_end > 0 else 0.0, max(t_min_lim + win, t_end))
            t = self.group_titles.get(idx + 1, "")
            if t:
                ax.set_title(t, fontsize=9, pad=3)
            if ax.get_legend_handles_labels()[1]:
                ax.legend(loc="upper right", fontsize=8, ncol=2, framealpha=0.8)
            ax.tick_params(labelsize=8)
        self.axes[-1].set_xlabel("时间 t (s)（触发模式下 0 为触发时刻）", fontsize=8)
        self._draw_cursor_lines()
        self.canvas.draw_idle()

    def _plot_replay(self):
        if not self.replay:
            return
        t, data = self.replay[0], self.replay[1]
        mode = self.disp_mode.get()
        ngroups = 1 if mode == "全部叠加" else max(1, min(MAX_GROUPS, max(c["group"] for c in self.channels)))
        self._rebuild_axes_layout(ngroups)
        for ax in self.axes:
            ax.clear()
        for i, c in enumerate(self.channels):
            name = c["name"]
            if name not in data:
                continue
            ax = self.axes[0 if mode == "全部叠加" else c["group"] - 1]
            ax.plot(t, data[name] * c["scale"] + c["offset"], color=PALETTE[i % len(PALETTE)], lw=1.0, label=name)
            ax.grid(True, alpha=0.25)
            ax.legend(loc="upper right", fontsize=8)
        self.canvas.draw_idle()

    # ================= Cursors =================
    def _on_click(self, event):
        if event.xdata is None or not self.axes:
            return
        if self.toolbar.mode != "":
            return  # user is zooming/panning
        if event.button == 1:
            self.cursor_a = float(event.xdata)
        elif event.button == 3:
            self.cursor_b = float(event.xdata)
        else:
            self.cursor_a = self.cursor_b = None
        self._draw_cursor_lines()
        self._draw_cursor_labels()

    def _draw_cursor_lines(self):
        for ln in self.cursor_lines:
            try:
                ln.remove()
            except Exception:
                pass
        self.cursor_lines = []
        for x, col, txt in ((self.cursor_a, "#ff8800", "A"), (self.cursor_b, "#0088cc", "B")):
            if x is not None:
                for ax in self.axes:
                    self.cursor_lines.append(ax.axvline(x, color=col, lw=1.2, ls="--"))
        self.canvas.draw_idle()

    def _value_at(self, ts, vs, x):
        if not ts:
            return None
        i = bisect.bisect_left(ts, x)
        if i <= 0:
            return vs[0]
        if i >= len(ts):
            return vs[-1]
        t0, t1 = ts[i - 1], ts[i]
        v0, v1 = vs[i - 1], vs[i]
        if t1 == t0:
            return v0
        return v0 + (v1 - v0) * (x - t0) / (t1 - t0)

    def _draw_cursor_labels(self):
        self.cursor_lbl.configure(state=tk.NORMAL)
        self.cursor_lbl.delete("1.0", tk.END)
        if self.cursor_a is None and self.cursor_b is None:
            self.cursor_lbl.insert(tk.END, "光标：左键放置 A，右键放置 B，中键清除。放置后这里显示各通道读数与 Δt 测量。")
        else:
            lines = []
            if self.cursor_a is not None and self.cursor_b is not None:
                dt = abs(self.cursor_b - self.cursor_a)
                lines.append("tA=%.4fs  tB=%.4fs  |Δt|=%.4f ms (%.1f Hz)" % (self.cursor_a, self.cursor_b, dt * 1000.0, 1.0 / dt if dt > 1e-9 else 0))
            elif self.cursor_a is not None:
                lines.append("tA=%.4fs（再右键放置 B 可测 Δt）" % self.cursor_a)
            else:
                lines.append("tB=%.4fs（再左键放置 A 可测 Δt）" % self.cursor_b)
            for c in self.channels[:6]:
                name = c["name"]
                if self.mode == "replay" and self.replay and name in self.replay[1]:
                    tarr = self.replay[0].tolist()
                    varr = list(self.replay[1][name])
                else:
                    tarr, varr, _ = self.ch_buf.get(name, ([], [], []))
                va = self._value_at(tarr, varr, self.cursor_a) if self.cursor_a is not None else None
                vb = self._value_at(tarr, varr, self.cursor_b) if self.cursor_b is not None else None
                part = []
                if va is not None:
                    part.append("A=%.4g" % (va * c["scale"] + c["offset"]))
                if vb is not None:
                    part.append("B=%.4g" % (vb * c["scale"] + c["offset"]))
                if va is not None and vb is not None:
                    part.append("Δ=%.4g" % ((vb - va) * c["scale"]))
                lines.append("%s: %s %s" % (name, "  ".join(part), c["unit"]))
            self.cursor_lbl.insert(tk.END, "\n".join(lines[:5]))
        self.cursor_lbl.configure(state=tk.DISABLED)

    # periodic background status refresh when idle & connected
    def _status_tick(self):
        if self.mode == "live" and self.is_connected() and not self.worker.stats.get("running"):
            self.refresh_motor_status()
        self.root.after(600, self._status_tick)

    def on_close(self):
        self._stop_ai_bridge()
        try:
            if self.rec_file is not None:
                self.rec_file.close()
        except Exception:
            pass
        self.stop_sampling()
        try:
            self.worker.submit(self.worker.disconnect_jlink).result(timeout=3)
        except Exception:
            pass
        self.worker.close_async()
        self.root.destroy()


def main():
    root = tk.Tk()
    app = App(root)
    if "--selftest" in sys.argv:
        root.withdraw()
        print("selftest: symbols =", len(app.symbols_info))
        app.apply_preset(0)
        assert len(app.channels) >= 3, app.channels
        # inject synthetic rows into queue
        batch = []
        for i in range(2000):
            import math
            t = i * 0.001
            vals = [100 * math.sin(2 * math.pi * 30 * t), 50 + i * 0.02, 20 * math.cos(2 * math.pi * 30 * t), 10]
            # pad to match channel count
            while len(vals) < len(app.channels):
                vals.append(i)
            batch.append((i, t, vals[:len(app.channels)]))
        app.worker.names = [c["name"] for c in app.channels]
        app.worker.sample_q.put(("live", batch[:500]))
        app._process_sample_queue()
        app._plot_live()
        # cursor readout test
        app.cursor_a = 0.1
        app.cursor_b = 0.2
        app._draw_cursor_labels()
        app.canvas.draw()
        # replay desktop data.txt test
        sample = r"C:\Users\Administrator\Desktop\data.txt"
        if os.path.isfile(sample):
            app.load_replay(sample)
            app.canvas.draw()
            assert app.mode == "replay"
            app.back_to_live()
        # trigger decoder synthetic check
        # AI AUTO bridge in-process loopback check (no J-Link required)
        app.ai_auto_var.set(True)
        app.toggle_ai_auto()
        assert app.ai_bridge is not None and app.ai_bridge.port
        import threading
        import ai_client

        def bridge_test():
            try:
                r = ai_client.send("ping")
                assert r.get("ok") and r["result"]["ai_auto"], r
                r = ai_client.send("set_channels", {
                    "channels": [{"name": "spd_ref", "group": 1}, {"name": "g_il.iq", "group": 2}],
                    "titles": {"1": "转速 rpm", "2": "电流 A"}, "window_s": 2.0})
                assert r.get("ok") and r["result"]["n_channels"] == 2, r
                assert len(app.group_titles) == 2
                r = ai_client.send("batch", {"commands": [
                    {"cmd": "read", "args": {"names": ["spd_ref"]}},
                    {"cmd": "snapshot", "args": {"seconds": 1.0}}]})
                # read fails because J-Link not connected -> batch reports step error cleanly
                assert not r.get("ok"), r
                app._bridge_test_ok = True
            except Exception as e:
                app._bridge_test_err = repr(e)

        app._bridge_test_ok = False
        app._bridge_test_err = None
        th = threading.Thread(target=bridge_test, daemon=True)
        th.start()
        for _ in range(100):
            root.update()
            if th.is_done() if hasattr(th, "is_done") else not th.is_alive():
                break
            time.sleep(0.03)
        assert app._bridge_test_ok, app._bridge_test_err
        app.ai_auto_var.set(False)
        app.toggle_ai_auto()
        assert app.ai_bridge is None
        print("selftest OK")
        app.on_close()
        return
    root.mainloop()


if __name__ == "__main__":
    main()
