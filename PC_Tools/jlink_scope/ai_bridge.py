# -*- coding: utf-8 -*-
"""AI AUTO 调试桥接：运行在 JLinkScope GUI 进程内部的本机控制接口。

安全设计：
1. 只有用户在顶栏勾选「AI AUTO 调试」（或启动带 --ai-auto）时才会监听端口，关闭开关立即停止。
2. 仅绑定 127.0.0.1（不对外网/局域网开放），每次启动生成随机 token 写入同目录隐藏端点文件。
3. 所有读写 GUI / J-Link 的动作都通过 root.after 切回 Tk 主线程串行执行，
   J-Link 连接和采样缓冲完全由这个 GUI 窗口独占持有，不会和后台脚本抢设备。
"""
import json
import os
import queue
import socket
import threading
import time
import uuid

import numpy as np

from axf_symbols import parse_dwarf_symbols
from jlink_io import find_jlink_dll

HERE = os.path.dirname(os.path.abspath(__file__))
ENDPOINT_FILE = os.path.join(HERE, ".ai_bridge_endpoint.json")
BASE_PORT = 18765
MAX_GROUPS = 6


class AiBridge:
    def __init__(self, app, host="127.0.0.1", base_port=BASE_PORT):
        self.app = app
        self.host = host
        self.base_port = base_port
        self.port = None
        self.token = uuid.uuid4().hex
        self._sock = None
        self._thread = None
        self._running = False
        self._tasks = queue.Queue()

    # ---------------- lifecycle ----------------
    def start(self):
        if self._running:
            return self.port
        last_err = None
        for p in range(self.base_port, self.base_port + 20):
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            try:
                s.bind((self.host, p))
                s.listen(8)
                s.settimeout(0.5)
                self._sock = s
                self.port = p
                break
            except OSError as e:
                last_err = e
                s.close()
        if self._sock is None:
            raise RuntimeError("AI 桥接端口 18765~18784 均被占用: %s" % last_err)
        self._running = True
        self._write_endpoint()
        # start periodic queue drain on Tk main thread (start() is always called on main thread)
        self.app.root.after(30, self._drain_tasks_main)
        self._thread = threading.Thread(target=self._serve_loop, name="AiBridge", daemon=True)
        self._thread.start()
        return self.port

    def _drain_tasks_main(self):
        if not self._running:
            return
        for _ in range(20):
            try:
                fn, box, done = self._tasks.get_nowait()
            except queue.Empty:
                break
            try:
                box["res"] = fn()
                box["ok"] = True
            except Exception as e:
                box["ok"] = False
                box["err"] = "%s: %s" % (type(e).__name__, e)
            finally:
                done.set()
        self.app.root.after(30, self._drain_tasks_main)

    def stop(self):
        self._running = False
        if self._sock is not None:
            try:
                self._sock.close()
            except Exception:
                pass
            self._sock = None
        try:
            if os.path.isfile(ENDPOINT_FILE):
                with open(ENDPOINT_FILE, "r", encoding="utf-8") as f:
                    info = json.load(f)
                if info.get("token") == self.token:
                    os.remove(ENDPOINT_FILE)
        except Exception:
            pass

    def _write_endpoint(self):
        tmp = "%s.tmp.%d" % (ENDPOINT_FILE, os.getpid())
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump({"host": self.host, "port": self.port, "token": self.token, "pid": os.getpid()}, f)
        os.replace(tmp, ENDPOINT_FILE)

    # ---------------- socket server ----------------
    def _serve_loop(self):
        while self._running and self._sock is not None:
            try:
                conn, _addr = self._sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                conn.settimeout(45.0)
                buf = b""
                while b"\n" not in buf and len(buf) < 4 * 1024 * 1024:
                    chunk = conn.recv(65536)
                    if not chunk:
                        break
                    buf += chunk
                line = buf.split(b"\n", 1)[0]
                req = json.loads(line.decode("utf-8"))
                if req.get("token") != self.token:
                    resp = {"ok": False, "error": "token mismatch"}
                else:
                    resp = self._handle(req)
                payload = (json.dumps(resp, ensure_ascii=False, default=str) + "\n").encode("utf-8")
                conn.sendall(payload)
            except Exception as e:
                try:
                    payload = (json.dumps({"ok": False, "error": "%s: %s" % (type(e).__name__, e)},
                                          ensure_ascii=False) + "\n").encode("utf-8")
                    conn.sendall(payload)
                except Exception:
                    pass
            finally:
                try:
                    conn.close()
                except Exception:
                    pass

    def _on_main(self, fn, timeout=35.0):
        box = {}
        done = threading.Event()
        self._tasks.put((fn, box, done))
        if not done.wait(timeout):
            raise TimeoutError("GUI 主线程响应超时 (%.0fs)" % timeout)
        if not box.get("ok"):
            raise RuntimeError(box["err"])
        return box.get("res")

    def _note(self, text):
        # Always invoked from inside main-thread task handlers.
        ts = time.strftime("%H:%M:%S")
        msg = "%s  %s" % (ts, text)
        self.app.ai_last_lbl.configure(text="最近 AI 操作：" + msg)
        self.app.root.lift()
        return msg

    # ---------------- command dispatch ----------------
    def _handle(self, req):
        cmd = req.get("cmd", "")
        args = req.get("args") or {}
        t0 = time.time()
        try:
            if cmd == "batch":
                results = []
                steps = args.get("commands") or []
                for i, step in enumerate(steps):
                    r = self._handle({"cmd": step.get("cmd"), "args": step.get("args") or {}})
                    results.append(r)
                    if not r.get("ok"):
                        return {"ok": False,
                                "error": "batch 第 %d 步 (%s) 失败: %s" % (i + 1, step.get("cmd"), r.get("error")),
                                "results": results}
                return {"ok": True, "results": results, "elapsed_ms": round((time.time() - t0) * 1000, 1)}
            res = self._dispatch(cmd, args)
            return {"ok": True, "result": res, "elapsed_ms": round((time.time() - t0) * 1000, 1)}
        except Exception as e:
            return {"ok": False, "error": "%s: %s" % (type(e).__name__, e)}

    def _dispatch(self, cmd, args):
        if cmd == "ping":
            return self._on_main(self._ping_main)
        if cmd == "connect":
            return self._on_main(lambda: self._connect_main(args))
        if cmd == "disconnect":
            return self._on_main(self._disconnect_main)
        if cmd == "load_symbols":
            return self._on_main(lambda: self._load_symbols_main(args.get("path")))
        if cmd == "set_channels":
            return self._on_main(lambda: self._set_channels_main(args))
        if cmd == "start":
            return self._on_main(self._start_main)
        if cmd == "stop":
            return self._on_main(self._stop_main)
        if cmd == "clear_wave":
            return self._on_main(self._clear_wave_main)
        if cmd == "set_view":
            return self._on_main(lambda: self._set_view_main(args))
        if cmd == "read":
            return self._on_main(lambda: self._read_main(args))
        if cmd == "write":
            return self._on_main(lambda: self._write_main(args))
        if cmd == "snapshot":
            return self._on_main(lambda: self._snapshot_main(args))
        raise ValueError("未知 AI 指令: %s" % cmd)

    # ---------------- main-thread implementations ----------------
    def _ping_main(self):
        app = self.app
        st = app.worker.stats
        return {
            "ai_auto": True,
            "port": self.port,
            "mode": app.mode,
            "connected": app.is_connected(),
            "sampling": bool(app.sampling_ui and st.get("running")),
            "rate_actual": round(st.get("rate_actual", 0.0), 2),
            "rate_set": st.get("rate_set", 0.0),
            "window_s": app.win_var.get(),
            "disp_mode": app.disp_mode.get(),
            "axf": app.axf_var.get(),
            "n_symbols": len(app.symbols_info),
            "channels": [{"name": c["name"], "group": c["group"], "scale": c["scale"],
                          "offset": c["offset"], "unit": c["unit"]} for c in app.channels],
            "titles": {str(k): v for k, v in app.group_titles.items()},
        }

    def _load_symbols_main(self, path):
        app = self.app
        path = path or app.axf_var.get()
        if not path or not os.path.isfile(path):
            raise FileNotFoundError("AXF 文件不存在: %s" % path)
        syms = parse_dwarf_symbols(path)
        app.axf_var.set(path)
        app.symbols_info = syms
        if app.replay_choices is None:
            app.refresh_symbol_list()
        app.update_block_info()
        self._note("载入符号 %s（%d 个）" % (os.path.basename(path), len(syms)))
        return {"path": path, "count": len(syms)}

    def _connect_main(self, args):
        app = self.app
        if args.get("axf"):
            self._load_symbols_main(args["axf"])
        if not app.symbols_info:
            app.load_axf(app.axf_var.get(), silent=True)
        if not app.is_connected():
            try:
                app._connect_jlink_impl()
            except Exception as e:
                app.conn_lbl.configure(text="● 连接失败", foreground="#cc3333")
                self._note("连接 J-Link 失败：%s" % e)
                raise
            self._note("已连接 J-Link")
        return {"connected": app.is_connected(), "label": app.conn_lbl.cget("text")}

    def _disconnect_main(self):
        app = self.app
        app.stop_sampling()
        if app.is_connected():
            app.worker.submit(app.worker.disconnect_jlink).result(timeout=5)
        app.conn_lbl.configure(text="● 未连接", foreground="#999999")
        app.btn_conn.configure(text="连接 J-Link")
        self._note("已断开 J-Link")
        return {"connected": False}

    def _set_channels_main(self, args):
        app = self.app
        if app.mode == "replay" and args.get("live", True):
            app.back_to_live()
        raw_items = args.get("channels")
        if raw_items is None:
            raise ValueError("set_channels 需要 channels 列表")

        auto_groups = int(args.get("auto_groups", 4))
        default_group = int(args.get("default_group", 1))
        parsed = []
        missing = []
        seen = set()
        for idx, item in enumerate(raw_items):
            if isinstance(item, str):
                item = {"name": item}
            elif not isinstance(item, dict):
                continue
            name = str(item.get("name", "")).strip()
            if not name or name in seen:
                continue
            if app.mode == "live" and name not in app.symbols_info:
                missing.append(name)
                continue
            seen.add(name)
            g = item.get("group", None)
            if g is None or g == "auto":
                g = (idx % max(1, min(MAX_GROUPS, auto_groups))) + 1 if g == "auto" else default_group
            g = max(1, min(MAX_GROUPS, int(g)))
            sc, off, unit = default_unit(name, app.symbols_info) if app.mode == "live" else (1.0, 0.0, "raw")
            if item.get("scale") is not None:
                sc = float(item["scale"])
            if item.get("offset") is not None:
                off = float(item["offset"])
            if item.get("unit") is not None:
                unit = str(item["unit"])
            elif sc != 1.0 and unit in ("int", "uint", "raw"):
                unit = "raw"
            parsed.append({"name": name, "group": g, "scale": sc, "offset": off, "unit": unit})

        was_sampling = bool(app.sampling_ui)
        replace = bool(args.get("replace", True))
        if replace:
            app.clear_channels()
            app.group_titles = {}
        for c in parsed:
            if any(x["name"] == c["name"] for x in app.channels):
                continue
            app.channels.append(c)
            app.ch_buf[c["name"]] = ([], [], [])

        titles = args.get("titles")
        if titles:
            for k, v in titles.items():
                g = max(1, min(MAX_GROUPS, int(k)))
                if v:
                    app.group_titles[g] = str(v)
                elif g in app.group_titles:
                    del app.group_titles[g]

        if args.get("window_s") is not None:
            app.win_var.set(str(float(args["window_s"])))
        if args.get("rate_hz") is not None:
            rv = args["rate_hz"]
            app.rate_var.set("自动" if (rv == 0 or str(rv) == "自动") else str(int(rv)))
        if args.get("disp_mode") in ("分组显示", "全部叠加"):
            app.disp_mode.set(args["disp_mode"])

        app._refresh_ch_tree()
        app.update_block_info()
        app.clear_buffers()

        do_start = args.get("start")
        if do_start is None:
            do_start = True if was_sampling and args.get("restart", True) else False
        if do_start:
            self._start_main()
        else:
            self._note("摆放 %d 个变量到 %d 个子图%s" % (
                len(app.channels), len(set(c["group"] for c in app.channels)),
                ("，忽略缺失: " + ",".join(missing)) if missing else ""))

        hz_est, nbytes = (0.0, 0)
        try:
            import sys
            mod = sys.modules.get(type(app).__module__)
            hz_est, nbytes = mod.channel_hint_max_hz([c["name"] for c in app.channels], app.symbols_info)
        except Exception:
            pass
        return {
            "n_channels": len(app.channels),
            "channels": [c["name"] for c in app.channels],
            "groups": sorted(set(c["group"] for c in app.channels)),
            "missing": missing,
            "est_max_hz": round(hz_est, 1),
            "est_bytes": nbytes,
            "sampling": bool(app.sampling_ui),
        }

    def _start_main(self):
        app = self.app
        if app.sampling_ui:
            return {"sampling": True, "note": "已在采样中"}
        if not app.is_connected():
            self._connect_main({})
        app.trig_en.set(False)  # AI AUTO 默认连续实时观察，避免误停在布防等待
        app.paused_plot = False
        app.btn_pause.configure(text="暂停显示")
        app._start_sampling_impl(clear=True)
        st = app.worker.stats
        self._note("开始采样（%d 通道，窗口 %ss）" % (len(app.channels), app.win_var.get()))
        return {"sampling": True, "rate_set": st.get("rate_set", 0.0)}

    def _stop_main(self):
        app = self.app
        app.stop_sampling()
        self._note("停止采样")
        return {"sampling": False}

    def _clear_wave_main(self):
        app = self.app
        app.clear_buffers()
        app._plot_live(force_full=True)
        self._note("清空波形缓冲")
        return {"cleared": True}

    def _set_view_main(self, args):
        app = self.app
        if args.get("window_s") is not None:
            app.win_var.set(str(float(args["window_s"])))
        if args.get("disp_mode") in ("分组显示", "全部叠加"):
            app.disp_mode.set(args["disp_mode"])
        titles = args.get("titles")
        if titles is not None:
            if args.get("replace_titles", True):
                app.group_titles = {}
            for k, v in titles.items():
                g = max(1, min(MAX_GROUPS, int(k)))
                if v:
                    app.group_titles[g] = str(v)
        if args.get("paused") is not None:
            app.paused_plot = bool(args["paused"])
            app.btn_pause.configure(text="恢复显示" if app.paused_plot else "暂停显示")
        if not app.paused_plot:
            app._plot_live(force_full=True)
            app.canvas.draw_idle()
        self._note("调整波形视图（窗口 %ss）" % app.win_var.get())
        return {"window_s": app.win_var.get(), "titles": dict(app.group_titles), "paused": app.paused_plot}

    def _read_main(self, args):
        app = self.app
        if not app.is_connected():
            raise RuntimeError("J-Link 未连接，请先 connect")
        names = args.get("names") or [c["name"] for c in app.channels]
        names = [n for n in names if n in app.symbols_info]
        if not names:
            return {}
        vals = app.worker.submit(app.worker.read_vars, names, app.symbols_info).result(timeout=10)
        return vals

    def _write_main(self, args):
        app = self.app
        if not app.is_connected():
            raise RuntimeError("J-Link 未连接，请先 connect")
        writes = dict(args.get("writes") or {})
        if args.get("name"):
            writes[str(args["name"])] = args.get("value")
        if not writes:
            raise ValueError("write 需要 writes={name:value} 或 name/value")
        readback = {}
        for name, val in writes.items():
            if name not in app.symbols_info:
                raise KeyError("未知符号: " + name)
            rb = app.worker.submit(app.worker.write_var, name, val, app.symbols_info).result(timeout=5)
            readback[name] = rb
        if "spd_ref" in writes:
            app.spd_set.set(str(writes["spd_ref"]))
        app.refresh_motor_status(force=True)
        desc = ", ".join("%s=%s" % (k, v) for k, v in writes.items())
        self._note("写入电机变量：" + desc)
        return {"written": writes, "readback": readback}

    def _snapshot_main(self, args):
        app = self.app
        seconds = args.get("seconds")
        names = [c["name"] for c in app.channels]
        if not names:
            raise RuntimeError("当前没有通道")

        # global window end time across channels
        all_last = [app.ch_buf[n][0][-1] for n in names if app.ch_buf.get(n) and app.ch_buf[n][0]]
        t_end_global = max(all_last) if all_last else 0.0
        t_start_wanted = (t_end_global - float(seconds)) if seconds else -1e18

        stats = {}
        slice_ts = {}
        for c in app.channels:
            name = c["name"]
            ts, rs, _ = app.ch_buf.get(name, ([], [], []))
            idx0 = max(0, np.searchsorted(np.asarray(ts, dtype=float), t_start_wanted)) if ts else 0
            sub_t = ts[idx0:]
            sub_r = rs[idx0:]
            slice_ts[name] = (sub_t, sub_r)
            if sub_r:
                arr = np.asarray(sub_r, dtype=float) * c["scale"] + c["offset"]
                stats[name] = {
                    "n": int(len(arr)),
                    "unit": c["unit"],
                    "last": round(float(arr[-1]), 4),
                    "mean": round(float(arr.mean()), 4),
                    "std": round(float(arr.std()), 4),
                    "min": round(float(arr.min()), 4),
                    "max": round(float(arr.max()), 4),
                }
            else:
                stats[name] = {"n": 0, "unit": c["unit"]}

        motor_live = {}
        if app.is_connected():
            try:
                mnames = [n for n in ("spd_ref", "run_req", "g_board.moe_on", "g_spd.speed_fb_rpm",
                                      "fault_code", "stop_reason", "fault_flags", "udc_fault")
                          if n in app.symbols_info]
                motor_live = app.worker.submit(app.worker.read_vars, mnames, app.symbols_info).result(timeout=5)
            except Exception as e:
                motor_live = {"error": str(e)}

        csv_path = None
        if args.get("save_csv"):
            csv_path = args.get("path")
            if not csv_path:
                out_dir = os.path.join(HERE, "ai_captures")
                if not os.path.isdir(out_dir):
                    os.makedirs(out_dir)
                csv_path = os.path.join(out_dir, "ai_%s.csv" % time.strftime("%Y%m%d_%H%M%S"))
            base_name = names[0]
            base_t = slice_ts[base_name][0]
            with open(csv_path, "w", newline="", encoding="utf-8-sig") as f:
                import csv as _csv
                w = _csv.writer(f)
                w.writerow(["t_s", "seq"] + names)
                for i, tv in enumerate(base_t):
                    row = []
                    for n in names:
                        st_ts, st_r = slice_ts[n]
                        if not st_r:
                            row.append("")
                        elif i < len(st_r):
                            row.append(st_r[i])
                        else:
                            row.append(st_r[-1])
                    w.writerow(["%.6f" % (tv - (base_t[0] if base_t else 0.0)), i] + row)
            self._note("保存快照 CSV：%s" % os.path.basename(csv_path))

        rate_hz = app.worker.stats.get("rate_actual", 0.0)
        return {
            "sampling": bool(app.sampling_ui),
            "rate_actual": round(rate_hz, 1),
            "stats": stats,
            "motor": motor_live,
            "csv": csv_path,
        }


def default_unit(name, symbols_info):
    # 复用宿主 GUI 模块中的单位规则，避免循环导入
    import sys
    for mod in (sys.modules.get("app"), sys.modules.get("__main__")):
        if mod is not None and hasattr(mod, "default_unit") and hasattr(mod, "UNIT_RULES"):
            return mod.default_unit(name, symbols_info)
    return 1.0, 0.0, ""
