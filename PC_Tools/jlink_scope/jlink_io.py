# -*- coding: utf-8 -*-
"""Non-invasive J-Link SWD memory sampling backend (J-Scope principle).

Reads target RAM directly through J-Link's background AHB-AP access via
JLink_x64.dll. Never halts or resets the MCU, never requires target code.
All DLL calls happen inside ONE worker thread; the GUI communicates via queues.
"""
import ctypes
import glob
import os
import queue
import struct
import threading
import time
from concurrent.futures import Future

DEFAULT_DLL_GLOB = [
    r"D:\Soft\J-Link\JLink_V798\JLink_x64.dll",
    r"D:\Soft\J-Link\*\JLink_x64.dll",
    r"C:\Program Files\SEGGER\JLink*\JLink_x64.dll",
    os.path.join(os.environ.get("ProgramFiles", r"C:\Program Files"), "SEGGER", "JLink*", "JLink_x64.dll"),
]

# Measured on this bench PC + J-Link (SN 69408899):
#   32B block read ~0.73 ms, 64B ~0.94 ms, 128B ~1.30 ms (fixed ~0.58ms USB overhead per call)
USB_OVERHEAD_S = 0.00058
PER_BYTE_S = 0.0000045

MAX_BLOCK_BYTES = 128
MAX_MERGE_GAP = 64  # merging a <=64B gap costs <0.3ms, cheaper than a 0.6ms extra block call


def find_jlink_dll():
    env_p = os.environ.get("JLINK_DLL")
    if env_p and os.path.isfile(env_p):
        return env_p
    for pat in DEFAULT_DLL_GLOB:
        hits = sorted(glob.glob(pat), reverse=True)
        for h in hits:
            if os.path.isfile(h):
                return h
    raise FileNotFoundError("找不到 JLink_x64.dll（64 位 J-Link 驱动库），请确认已安装 J-Link 软件包或设置环境变量 JLINK_DLL")


class JLinkLowLevel:
    """Thin ctypes wrapper around legacy non-handle JLINKARM_* exports (not thread-safe alone)."""

    def __init__(self, dll_path=None):
        self.dll_path = dll_path or find_jlink_dll()
        L = ctypes.CDLL(self.dll_path)
        self.L = L
        L.JLINKARM_Open.restype = ctypes.c_int
        L.JLINKARM_Open.argtypes = []
        L.JLINKARM_Close.restype = None
        L.JLINKARM_Close.argtypes = []
        L.JLINKARM_IsOpen.restype = ctypes.c_int
        L.JLINKARM_IsOpen.argtypes = []
        L.JLINKARM_ExecCommand.restype = ctypes.c_int
        L.JLINKARM_ExecCommand.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_int]
        L.JLINKARM_TIF_Select.restype = ctypes.c_int
        L.JLINKARM_TIF_Select.argtypes = [ctypes.c_int]
        L.JLINKARM_SetSpeed.restype = ctypes.c_int
        L.JLINKARM_SetSpeed.argtypes = [ctypes.c_int]
        L.JLINKARM_Connect.restype = ctypes.c_int
        L.JLINKARM_Connect.argtypes = []
        L.JLINKARM_ReadMem.restype = ctypes.c_int
        L.JLINKARM_ReadMem.argtypes = [ctypes.c_ulonglong, ctypes.c_int, ctypes.c_void_p]
        L.JLINKARM_WriteMem.restype = ctypes.c_int
        L.JLINKARM_WriteMem.argtypes = [ctypes.c_ulonglong, ctypes.c_int, ctypes.c_void_p]
        L.JLINKARM_GetSN.restype = ctypes.c_longlong
        L.JLINKARM_GetSN.argtypes = []
        self.connected = False
        self.buf = (ctypes.c_ubyte * MAX_BLOCK_BYTES)()

    def open(self, device="Cortex-M0", speed_khz=8000, interface="SWD"):
        r = self.L.JLINKARM_Open()
        if r != 0:
            raise RuntimeError("JLINKARM_Open 失败 (%d)：J-Link 可能被占用（请关闭 LKScope / Keil Debug / 官方 J-Scope）" % r)
        if self.L.JLINKARM_IsOpen() != 1:
            raise RuntimeError("J-Link 打开失败，可能被其它程序独占（请关闭 LKScope、Keil Debug 窗口）")
        cmd = ("device = %s" % device).encode("ascii")
        self.L.JLINKARM_ExecCommand(cmd, None, 0)
        # interface: SWD = 1, JTAG = 0
        self.L.JLINKARM_TIF_Select(1 if interface.upper() == "SWD" else 0)
        self.L.JLINKARM_SetSpeed(int(speed_khz))
        # JLINKARM_Connect attaches via debug port without resetting the CPU
        c = self.L.JLINKARM_Connect()
        if c != 0:
            self.L.JLINKARM_Close()
            raise RuntimeError("JLINKARM_Connect 失败 (%d)：请检查 J-Link 接线与目标板供电（确认未与其它调试软件冲突）" % c)
        self.connected = True
        return int(self.L.JLINKARM_GetSN())

    def read(self, addr, size):
        if size > MAX_BLOCK_BYTES:
            raise ValueError("single block > %d bytes" % MAX_BLOCK_BYTES)
        r = self.L.JLINKARM_ReadMem(int(addr), int(size), self.buf)
        if r < 0:
            raise RuntimeError("ReadMem(0x%X, %d) 失败 (%d)" % (addr, size, r))
        return bytes(self.buf[:size])

    def write(self, addr, data_bytes):
        b = bytes(data_bytes)
        arr = (ctypes.c_ubyte * len(b)).from_buffer_copy(b)
        r = self.L.JLINKARM_WriteMem(int(addr), len(b), arr)
        if r != len(b):
            raise RuntimeError("WriteMem(0x%X, %d) 失败 (%d)" % (addr, len(b), r))

    def close(self):
        if self.connected:
            try:
                self.L.JLINKARM_Close()
            finally:
                self.connected = False


def pack_blocks(symbols_info, names, max_block=MAX_BLOCK_BYTES, max_gap=MAX_MERGE_GAP):
    """Group requested variables into minimal contiguous SWD read blocks.

    Returns list of blocks: [{'addr': base, 'size': n, 'items': [(ch_idx, byte_off, size, signed), ...]}]
    """
    items = []
    for idx, name in enumerate(names):
        s = symbols_info[name]
        items.append((s["addr"], s["size"], idx, s["signed"]))
    items.sort(key=lambda x: x[0])

    # Build raw intervals and merge overlaps / small gaps, splitting into <= max_block chunks.
    merged = []  # [start, end]
    for addr, size, _idx, _sg in items:
        a0, a1 = addr, addr + size
        if merged and a0 - merged[-1][1] <= max_gap and (max(a1, merged[-1][1]) - merged[-1][0]) <= max_block:
            merged[-1][1] = max(merged[-1][1], a1)
        else:
            merged.append([a0, a1])

    blocks = []
    for b0, b1 in merged:
        # If a contiguous run exceeds max_block, slice at clean boundaries
        chunks = []
        s = b0
        while s < b1:
            e = min(b1, s + max_block)
            chunks.append((s, e))
            s = e
        for c0, c1 in chunks:
            blk_items = []
            for addr, size, idx, sg in items:
                if addr >= c0 and addr + size <= c1:
                    blk_items.append((idx, addr - c0, size, sg))
            blocks.append({"addr": c0, "size": c1 - c0, "items": blk_items})
    return blocks


def estimate_rate_hz(blocks):
    per_sec = 0.0
    for b in blocks:
        per_sec += USB_OVERHEAD_S + PER_BYTE_S * b["size"]
    est = per_sec * 1.12  # 12% margin for jitter
    return 1.0 / max(est, 1e-4) if per_sec > 0 else 1000.0


class ScopeWorker(threading.Thread):
    """Single-owner J-Link worker: runs non-invasive scheduled sampling and queued tasks."""

    def __init__(self):
        super().__init__(daemon=True, name="JLinkScopeWorker")
        self.cmd_q = queue.Queue()       # (Future, callable(low), args, kwargs)
        self.sample_q = queue.Queue(maxsize=400)  # list of (seq, t_rel, values_list) or special ('capture', data)
        self.stop_all = threading.Event()

        self.connected = False
        self.low = None
        self.sn = 0

        # sampling configuration (set via task queue before starting)
        self.running = False
        self.names = []
        self.symbols = {}
        self.blocks = []
        self.target_hz = 0.0  # 0 = auto
        self._active_hz = 0.0

        # trigger configuration
        self.trig_cfg = None  # dict or None; see set_trigger

        # status snapshot shared with GUI (atomic reference swap)
        self.stats = {
            "connected": False, "sn": 0, "running": False,
            "rate_actual": 0.0, "rate_set": 0.0, "jitter_ms": 0.0,
            "count": 0, "overruns": 0, "dropped_q": 0,
            "trig_state": "off", "trig_count": 0, "error": None,
            "blocks_desc": "",
        }

        # monitor variables periodically refreshed when idle / spare time (for status panel)
        self._sym_db = {}
        self.monitor_values = {}  # name -> value

    # ---------------- public API (GUI thread) ----------------
    def submit(self, fn, *args, **kwargs):
        fut = Future()
        self.cmd_q.put((fut, fn, args, kwargs))
        return fut

    def post_task(self, fn, *args, **kwargs):
        self.cmd_q.put((None, fn, args, kwargs))

    def close_async(self):
        self.running = False
        self.stop_all.set()
        # make sure thread wakes to exit
        self.cmd_q.put(None)

    # ---------------- worker-side methods (submitted via submit / post_task) ----------------
    def connect_jlink(self, dll_path=None, device="Cortex-M0", speed_khz=8000, interface="SWD"):
        if self.connected and self.low:
            try:
                self.low.close()
            except Exception:
                pass
            self.connected = False
        low = JLinkLowLevel(dll_path)
        sn = low.open(device=device, speed_khz=speed_khz, interface=interface)
        self.low = low
        self.sn = sn
        self.connected = True
        self.stats = dict(self.stats, connected=True, sn=sn, error=None)
        return sn

    def disconnect_jlink(self):
        self.running = False
        if self.low:
            try:
                self.low.close()
            except Exception:
                pass
        self.low = None
        self.connected = False
        self.stats = dict(self.stats, connected=False, running=False)

    def start_sampling(self, names, symbols_info, target_hz=0, trig_cfg=None):
        if not self.connected or not self.low:
            raise RuntimeError("请先连接 J-Link")
        self.names = list(names)
        self._sess_gen = getattr(self, "_sess_gen", 0) + 1
        self.symbols = symbols_info
        self._sym_db = symbols_info
        self.blocks = pack_blocks(symbols_info, self.names) if self.names else []
        est_hz = estimate_rate_hz(self.blocks)
        self._est_hz = est_hz
        if target_hz and target_hz > 0:
            hz = min(float(target_hz), est_hz * 0.97)
        else:
            cap = est_hz * 0.90
            for nice in (1000, 800, 600, 500, 400, 300, 250, 200, 100, 50):
                if nice <= cap:
                    hz = float(nice)
                    break
            else:
                hz = max(10.0, round(cap))
        self.target_hz = hz
        self._active_hz = hz
        self.trig_cfg = trig_cfg
        desc = "%d 个内存块共 %d 字节" % (len(self.blocks), sum(b["size"] for b in self.blocks))
        self.stats = dict(self.stats, running=True, rate_set=hz, error=None,
                          trig_state=("armed" if trig_cfg else "off"),
                          blocks_desc=desc + "，估算上限 %.0f Hz" % est_hz)
        self.running = True
        return hz, self.stats["blocks_desc"]

    def stop_sampling(self):
        self._sess_gen = getattr(self, "_sess_gen", 0) + 1
        self.running = False
        self.stats = dict(self.stats, running=False, trig_state="stopped" if self.trig_cfg else "off")

    def set_trigger(self, cfg):
        self.trig_cfg = cfg
        self.stats = dict(self.stats, trig_state="armed" if cfg else "off")

    def _read_sym(self, name):
        # Prefer the latest symbol DB explicitly passed to read_vars/write_var (_sym_db).
        # self.symbols may hold an older AXF's addresses from a previous start_sampling().
        s = self._sym_db.get(name) or self.symbols.get(name)
        if not s:
            raise KeyError("未知符号: " + name)
        raw = self.low.read(s["addr"], s["size"])
        if s.get("float"):
            import struct as _st
            return _st.unpack("<f" if s["size"] == 4 else "<d", raw)[0]
        return int.from_bytes(raw, "little", signed=s["signed"])

    def read_vars(self, names, symbols_info=None):
        if symbols_info is not None:
            self._sym_db = symbols_info
        return {n: self._read_sym(n) for n in names}

    def write_var(self, name, value, symbols_info=None):
        if symbols_info is not None:
            self._sym_db = symbols_info
        s = self._sym_db.get(name) if hasattr(self, "_sym_db") else None
        if not s and self.symbols:
            s = self.symbols.get(name)
        if not s:
            raise KeyError("未知符号: " + name)
        if s.get("float"):
            import struct as _st
            data = _st.pack("<f", float(value))
        else:
            size = s["size"]
            v = int(round(float(value)))
            lo = -(1 << (size * 8 - 1)) if s["signed"] else 0
            hi = (1 << (size * 8 - 1)) - 1 if s["signed"] else (1 << (size * 8)) - 1
            v = max(lo, min(hi, v))
            data = v.to_bytes(size, "little", signed=s["signed"])
        self.low.write(s["addr"], data)
        return self._read_sym(name)

    # ---------------- main loop ----------------
    def run(self):
        low = None
        local_err = None
        try:
            while not self.stop_all.is_set():
                # drain queued commands (priority before each sample tick)
                self._drain_cmds()

                if not (self.connected and self.low and self.running):
                    # idle loop: also serve periodic monitor reads submitted via commands
                    time.sleep(0.004)
                    continue

                self._run_sampling_session()

            # cleanup on exit
            if self.low:
                try:
                    self.low.close()
                except Exception:
                    pass
        except Exception as e:  # fatal worker error
            local_err = str(e)
            self.stats = dict(self.stats, running=False, connected=self.connected, error=local_err)
            try:
                self.sample_q.put_nowait(("error", local_err))
            except Exception:
                pass

    def _drain_cmds(self):
        while True:
            try:
                item = self.cmd_q.get_nowait()
            except queue.Empty:
                return
            if item is None:
                continue
            fut, fn, args, kwargs = item
            try:
                res = fn(*args, **kwargs)
                if fut is not None:
                    fut.set_result(res)
            except Exception as e:
                if fut is not None:
                    fut.set_exception(e)
                else:
                    self.stats = dict(self.stats, error=str(e))

    def _sample_burst(self, blocks):
        low = self.low
        raws = [low.read(b["addr"], b["size"]) for b in blocks]
        return self._decode_blocks(raws, len(self.names))

    def _decode_blocks(self, raw_blocks, n_channels):
        vals = [0] * n_channels
        blocks = self._cur_blocks
        for raw, blk in zip(raw_blocks, blocks):
            for idx, off, size, signed in blk["items"]:
                vals[idx] = int.from_bytes(raw[off:off + size], "little", signed=signed)
        return vals

    def _trigger_hit(self, cfg, prev_val, cur_val, armed_state):
        mode = cfg["mode"]
        level = cfg["level"]
        if mode == "rising":
            return armed_state, (prev_val < level <= cur_val)
        if mode == "falling":
            return armed_state, (prev_val > level >= cur_val)
        if mode == "above":
            armed = cur_val < level
            return armed, (armed_state and cur_val >= level)
        if mode == "below":
            armed = cur_val > level
            return armed, (armed_state and cur_val <= level)
        return armed_state, False

    def _run_sampling_session(self):
        """Continuous fixed-rate acquisition loop; returns when stopped or trigger complete."""
        blocks = self.blocks
        self._cur_blocks = blocks
        n_ch = len(self.names)
        hz = self._active_hz
        period = 1.0 / hz
        t0 = time.perf_counter()
        next_tick = t0 + 0.02  # small warmup delay

        count = 0
        overruns = 0
        dropped_q = 0
        last_rate_t = t0
        last_rate_count = 0
        rate_actual = 0.0
        dts = []
        prev_t_rel = 0.0
        batch = []

        # trigger bookkeeping
        trig = self.trig_cfg
        trig_armed = True
        prev_trig_val = None
        trig_idx = -1
        trig_name_idx = -1
        pre_buf = []
        capture_buf = []
        post_need = 0
        trig_count = 0
        if trig and trig["name"] in self.names:
            trig_name_idx = self.names.index(trig["name"])
            win_n = max(20, int(trig["window_s"] * hz))
            pre_n = max(2, min(win_n - 10, int(win_n * trig.get("pre_ratio", 0.3))))
            trig_idx = pre_n  # index within capture window
        else:
            trig = None

        # dt deque bounded for jitter stats
        from collections import deque
        dts = deque(maxlen=200)
        stat_batch_t = time.perf_counter()

        session_names = list(self.names)
        session_blocks = list(blocks)
        sess_gen = getattr(self, "_sess_gen", 0)

        while self.running and not self.stop_all.is_set():
            now = time.perf_counter()
            # sleep until ~2ms before next scheduled tick, then spin for accuracy
            delay = next_tick - now
            if delay > 0.003:
                time.sleep(min(delay - 0.002, 0.01))
                continue
            if now < next_tick:
                # spin-wait remaining <3ms
                while time.perf_counter() < next_tick:
                    if self.stop_all.is_set() or not self.running:
                        break
                if self.stop_all.is_set() or not self.running:
                    break
                # also allow urgent command drain if any (non-blocking, quick)
            t_now = time.perf_counter()
            if t_now > next_tick + period * 0.5:
                # missed tick (OS stall): skip to current future slot to avoid burst-catchup distortion
                missed = int((t_now - next_tick) / period)
                next_tick += (missed + 1) * period
                overruns += missed
            else:
                next_tick += period

            # burst read all blocks (non-invasive AHB-AP reads)
            try:
                raws = [self.low.read(b["addr"], b["size"]) for b in blocks]
            except Exception as e:
                self.running = False
                self.stats = dict(self.stats, running=False, error=str(e))
                return
            t_after = time.perf_counter()
            t_rel = t_after - t0
            vals = self._decode_blocks(raws, n_ch)

            if len(dts) > 0:
                dts.append(t_rel - prev_t_rel)
            else:
                dts.append(period)
            prev_t_rel = t_rel
            seq = count
            count += 1
            item = (seq, t_rel, vals)

            # feed batch for live view
            batch.append(item)
            if len(batch) >= max(8, int(hz * 0.03)):  # ~30ms batches for GUI
                try:
                    self.sample_q.put_nowait(("live", batch, session_names, sess_gen))
                except queue.Full:
                    dropped_q += len(batch)
                batch = []

            # trigger state machine
            if trig and trig_name_idx >= 0:
                tv = vals[trig_name_idx]
                if post_need == 0 and not capture_buf:
                    # searching for trigger
                    pre_buf.append(item)
                    max_pre = trig_idx + 1
                    if len(pre_buf) > max_pre:
                        pre_buf.pop(0)
                    if prev_trig_val is not None:
                        trig_armed, hit = self._trigger_hit(trig, prev_trig_val, tv, trig_armed)
                        if hit:
                            capture_buf = list(pre_buf)
                            trig_pos = len(pre_buf) - 1  # exact index of trigger sample
                            post_need = max(1, int(round(trig["window_s"] * hz)) - len(pre_buf))
                            self.stats = dict(self.stats, trig_state="capturing")
                else:
                    # in post-trigger capture
                    capture_buf.append(item)
                    post_need -= 1
                    if post_need <= 0:
                        trig_count += 1
                        cap = capture_buf
                        capture_buf = []
                        pre_buf = []
                        self.stats = dict(self.stats, trig_state="done", trig_count=trig_count)
                        try:
                            self.sample_q.put_nowait(("capture", cap, trig_pos))
                        except queue.Full:
                            pass
                        if trig.get("auto_rearm"):
                            trig_armed = True
                            prev_trig_val = tv
                            self.stats = dict(self.stats, trig_state="armed")
                        else:
                            # single-shot: pause sampling so waveform stays frozen
                            self.running = False
                            self.stats = dict(self.stats, running=False)
                            break
                prev_trig_val = tv

            # service queued commands (e.g. motor speed write) between bursts; skip heavy status reads if tight
            if self.cmd_q.qsize() > 0:
                self._drain_cmds()
            # 若会话号/通道列表/内存块配置在会话中途被 start_sampling 修改，立即退出本会话让外层按新配置重开
            # 注意：同名同通道重复 start_sampling 也会递增 _sess_gen，不检查 _sess_gen 会导致旧会话永远被泵丢弃
            if (sess_gen != getattr(self, "_sess_gen", sess_gen)
                    or list(self.names) != session_names
                    or list(self.blocks) != session_blocks):
                break

            # periodic stats update (~4Hz)
            if t_after - stat_batch_t >= 0.25:
                dt_win = t_after - last_rate_t
                if dt_win > 0:
                    rate_actual = (count - last_rate_count) / dt_win
                last_rate_t = t_after
                last_rate_count = count
                dlist = list(dts)
                mean_dt = sum(dlist) / len(dlist) if dlist else period
                var_dt = sum((x - mean_dt) ** 2 for x in dlist) / len(dlist) if dlist else 0.0
                jitter_ms = (var_dt ** 0.5) * 1000.0
                self.stats = dict(self.stats, rate_actual=rate_actual, jitter_ms=jitter_ms, count=count,
                                  overruns=overruns, dropped_q=dropped_q, running=self.running)
                stat_batch_t = t_after

        # flush any remaining live batch (tagged with its originating session)
        if batch:
            try:
                self.sample_q.put_nowait(("live", batch, session_names, sess_gen))
            except queue.Full:
                pass
        # 配置重启触发的退出不能覆盖 stats.running=True（否则新会话一启动就被判为未运行）
        self.stats = dict(self.stats, running=bool(self.running))


