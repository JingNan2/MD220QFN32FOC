# -*- coding: utf-8 -*-
"""
Analyze deviation between Hall actual edges and firmware estimated angle (s_angle_q16).
Uses 16kHz internal synchronized snapshots via JLinkScope Web API (non-intrusive).
"""
import urllib.request
import json
import time
import math
import csv
import os
import io

NEW = r"D:\project\MCU\YS32\FOC学习\MD220QFN32FOC-mainV0.2\MD220QFN32FOC_2026-12-29_HallSelfLearn_Package\MD220QFN32FOC-main"
HERE = NEW + r"\PC_Tools\jlink_scope"


def api(path, body=None, timeout=15):
    url = "http://127.0.0.1:8766" + path
    if body is None:
        with urllib.request.urlopen(url, timeout=timeout) as r:
            return json.loads(r.read().decode("utf-8"))
    data = json.dumps(body).encode("utf-8")
    req = urllib.request.Request(url, data=data, headers={"Content-Type": "application/json"}, method="POST")
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def readv(names):
    return api("/api/ui", {"cmd": "read", "args": {"names": names}})["result"]


def wrap_deg(x):
    return (x + 180.0) % 360.0 - 180.0


st0 = api("/api/state")["result"]
orig_ch = [{"name": c["name"], "group": c.get("group", 1)} for c in st0.get("channels", [])]
orig_rate = st0.get("rate_set", 1000)

rv = readv([
    "s_step_map[0]", "s_step_map[1]", "s_step_map[2]", "s_step_map[3]", "s_step_map[4]", "s_step_map[5]", "s_step_map[6]",
    "hall_compensation",
    "hall_step_ofs_q16[0]", "hall_step_ofs_q16[1]", "hall_step_ofs_q16[2]",
    "hall_step_ofs_q16[3]", "hall_step_ofs_q16[4]", "hall_step_ofs_q16[5]",
    "s_phase_adv_q16", "s_cl_offset_q16", "g_spd.speed_fb_rpm"
])
smap = [rv["s_step_map[%d]" % i] for i in range(7)]
comp = rv["hall_compensation"]


def s16(x):
    return x - 65536 if x >= 32768 else x


ofs = [s16(rv["hall_step_ofs_q16[%d]" % i]) for i in range(6)]
phase_adv = rv["s_phase_adv_q16"]
cl_off = s16(rv["s_cl_offset_q16"])
print("comp=%d phase_adv=%d cl_off=%d ofs=%s rpm=%s" % (comp, phase_adv, cl_off, ofs, rv["g_spd.speed_fb_rpm"]))

# Expected angle (in s_angle_q16 coordinates) at entry of sector step
# S3_StepToDAxis(step) = step*10923 + ofs[step]
base_fw = [(s * 10923 + ofs[s]) & 0xFFFF for s in range(6)]
exp_edge = [(base_fw[s] + comp + phase_adv + cl_off) & 0xFFFF for s in range(6)]

csv_files = []
batches = []
try:
    for _ in range(48):
        r = api("/api/ui", {"cmd": "snap_capture", "args": {
            "sources": ["angle", "hall", "iq", "ud"], "decim": 1, "pre": 2,
            "trig_mode": "auto", "timeout_s": 1.0}})
        if not r.get("ok"):
            continue
        p = r["result"]["csv_path"]
        csv_files.append(p)
        with open(p, newline="", encoding="utf-8-sig") as f:
            rows = [(int(round(float(d["angle"]))) & 0xFFFF, int(round(float(d["hall"]))),
                     float(d["iq"])) for d in csv.DictReader(f)]
        batches.append(rows)
finally:
    # Return Web UI back to live view & user channels immediately
    api("/api/ui", {"cmd": "stop", "args": {}})
    api("/api/ui", {"cmd": "back_to_live", "args": {}})
    if orig_ch:
        api("/api/ui", {"cmd": "set_channels", "args": {"channels": orig_ch, "replace": True}})
    api("/api/ui", {"cmd": "set_rate", "args": {"rate_hz": orig_rate or 1000}})
    api("/api/ui", {"cmd": "start", "args": {"rate_hz": orig_rate or 1000}})

for p in set(csv_files):
    try:
        os.remove(p)
    except Exception:
        pass

# Collect segments between consecutive Hall edges
segs = []  # dict: step, i0_rel, span_ticks, angle_series (unwrapped from 0), hall_series
durs_by_step = {s: [] for s in range(6)}
chord_err_by_step = {s: [] for s in range(6)}
pre_edge_rem_by_step = {s: [] for s in range(6)}  # (exp_edge[next] - angle[i-1]) wrapped

for rows in batches:
    edges = [i for i in range(1, len(rows)) if rows[i][1] != rows[i - 1][1]]
    for k in range(len(edges) - 1):
        i0, i1 = edges[k], edges[k + 1]
        span = i1 - i0
        h0 = rows[i0][1]
        h1 = rows[i1][1]
        if not (1 <= h0 <= 6 and 1 <= h1 <= 6):
            continue
        s0 = smap[h0]
        s1 = smap[h1]
        ang = [0.0]
        for i in range(i0 + 1, i1 + 1):
            d = rows[i][0] - rows[i - 1][0]
            if d > 32768:
                d -= 65536
            elif d < -32768:
                d += 65536
            ang.append(ang[-1] + d)
        total = ang[-1] - ang[0]
        if total < 3000 or span < 12 or span > 200:
            continue
        durs_by_step[s0].append(span)
        # chord connecting true Hall boundary crossings (angle[i0] and angle[i1])
        errs = []
        for j in range(span + 1):
            chord = total * (j / float(span))
            e = (ang[j] - chord) / 65536.0 * 360.0
            if 2 <= j <= span - 2:
                chord_err_by_step[s0].append(e)
            errs.append(e)
        # remaining angle from last tick before new edge to new sector boundary
        rem = wrap_deg(((exp_edge[s1] - rows[i1 - 1][0] + 32768) % 65536 - 32768) / 65536.0 * 360.0)
        pre_edge_rem_by_step[s1].append(rem)
        segs.append({"s": s0, "span": span, "ang": ang, "errs": errs, "total_deg": total / 65536.0 * 360.0})

mean_dur = [sum(durs_by_step[s]) / len(durs_by_step[s]) for s in range(6)]
tot_mean = sum(mean_dur)
true_w = [d / tot_mean * 360.0 for d in mean_dur]
deg_per_tick = 360.0 / tot_mean

print("\n=== 1. Hall mechanical sector placement vs firmware learned base (relative to step0) ===")
cum = 0.0
fw_base_rel = [0.0] * 6
true_base_rel = [0.0] * 6
for s in range(6):
    fw_b = ((base_fw[s] - base_fw[0]) % 65536) / 65536.0 * 360.0
    if fw_b > 180:
        fw_b -= 360
    fw_base_rel[s] = fw_b
print("step | true_width(deg) | fw_width(deg) | fw_bound_dev_vs_60(deg) | sector_period_ticks(mean) | edge_period_scatter_deg(std / max_abs)")
for s in range(6):
    # expected cumulative boundary deviation of fw base relative to ideal s*60 and true cumulative
    # compute cumulative true vs ideal boundary deviation directly from true_w:
    pass

# Recompute cumulative boundary deviations cleanly
cum_true = 0.0
cum_fw = 0.0
for s in range(6):
    dev_true_b = cum_true - s * 60.0
    fw_b_rel = ((base_fw[s] - base_fw[0]) % 65536) / 65536.0 * 360.0
    dev_fw_b = wrap_deg(fw_b_rel - s * 60.0)
    durs = durs_by_step[s]
    m = mean_dur[s]
    sd_d = math.sqrt(sum((x - m) ** 2 for x in durs) / len(durs))
    max_dev = max(abs(x - m) for x in durs) * deg_per_tick
    print("  %d  |     %6.2f      |    %6.2f     |        %+6.2f (true %+6.2f)     |         %6.2f            |       %.2f deg / %.2f deg (n=%d)" % (
        s, true_w[s], 360.0 * mean_dur[s] / tot_mean,
        dev_fw_b, dev_true_b, m, sd_d * deg_per_tick, max_dev, len(durs)))
    cum_true += true_w[s]

print("\n=== 2. Estimated angle deviation inside sector (vs chord between actual Hall edges) ===")
all_e = [e for s in range(6) for e in chord_err_by_step[s]]
me = sum(all_e) / len(all_e)
sde = math.sqrt(sum((x - me) ** 2 for x in all_e) / len(all_e))
print("OVERALL chord deviation: mean=%+.2f deg, std=%.2f deg, min=%+.2f, max=%+.2f, pk-pk=%.2f deg" % (
    me, sde, min(all_e), max(all_e), max(all_e) - min(all_e)))
print("step | mean_err(deg) | std(deg) | min..max(deg) | pre-edge remaining to next boundary(deg, ideal≈1 tick=%.2f) mean±std" % deg_per_tick)
for s in range(6):
    E = chord_err_by_step[s]
    R = pre_edge_rem_by_step[s]
    mE = sum(E) / len(E)
    sdE = math.sqrt(sum((x - mE) ** 2 for x in E) / len(E))
    mR = sum(R) / len(R)
    sdR = math.sqrt(sum((x - mR) ** 2 for x in R) / len(R))
    print("  %d  |    %+6.2f     |   %.2f   |  %+6.2f .. %+6.2f |  %+.2f ± %.2f deg (min %.2f, max %.2f)" % (
        s, mE, sdE, min(E), max(E), mR, sdR, min(R), max(R)))

# Save raw unwrapped series of best batch for plotting
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties

fp_path = r"C://Windows//Fonts//msyh.ttc"
fp = FontProperties(fname=fp_path) if os.path.exists(fp_path) else FontProperties()

best_batch = max(batches, key=lambda b: sum(1 for i in range(1, len(b)) if b[i][1] != b[i - 1][1]))
rows = best_batch
N = len(rows)
ang_un = [float(rows[0][0])]
for i in range(1, N):
    d = rows[i][0] - rows[i - 1][0]
    if d > 32768:
        d -= 65536
    elif d < -32768:
        d += 65536
    ang_un.append(ang_un[-1] + d)
ang_deg = [a / 65536.0 * 360.0 for a in ang_un]
edge_idx = [i for i in range(1, N) if rows[i][1] != rows[i - 1][1]]

chord_err_series = [None] * N
for k in range(len(edge_idx) - 1):
    i0, i1 = edge_idx[k], edge_idx[k + 1]
    for j in range(i0, i1 + 1):
        frac = (j - i0) / float(i1 - i0)
        chord = ang_deg[i0] + (ang_deg[i1] - ang_deg[i0]) * frac
        chord_err_series[j] = ang_deg[j] - chord

fig, axes = plt.subplots(4, 1, figsize=(12, 13))

# Panel 1: phase deviation of estimated angle vs uniform-speed reference over full batch
ax = axes[0]
tm = (N - 1) / 2.0
ym = sum(ang_deg) / N
sxy = sum((i - tm) * (ang_deg[i] - ym) for i in range(N))
sxx = sum((i - tm) ** 2 for i in range(N))
slope_fit = sxy / sxx
res_fit = [(ang_deg[i] - (ym + slope_fit * (i - tm)) + 180.0) % 360.0 - 180.0 for i in range(N)]
t_all_ms = [i / 16.0 for i in range(N)]
ax.plot(t_all_ms, res_fit, "-", color="#1f77b4", linewidth=1.4, label="估算角 s_angle_q16 相对整圈匀速基准的相位偏差")
ax.axhline(0, color="black", linewidth=0.8)
for i in edge_idx:
    ax.axvline(i / 16.0, color="red", linestyle=":", alpha=0.45)
ax.set_title("① 估算角整体相位波动（相对匀速直线基准，蓝线；红虚线 = 霍尔实际跳变时刻）— 范围 %+.2f° ~ %+.2f°" % (min(res_fit), max(res_fit)), fontproperties=fp, fontsize=12)
ax.set_xlabel("时间 (ms)", fontproperties=fp)
ax.set_ylabel("相位偏差 (电角度 °)", fontproperties=fp)
ax.legend(prop=fp, loc="upper right")
ax.grid(alpha=0.3)

# Panel 2: chord deviation over ~12 sectors (~2 electrical revolutions)
ax = axes[1]
mid_k = len(edge_idx) // 2
i_a = edge_idx[max(0, mid_k - 6)]
i_b = edge_idx[min(len(edge_idx) - 1, mid_k + 6)]
xs2 = [i for i in range(i_a, i_b) if chord_err_series[i] is not None]
t2 = [(i - i_a) / 16.0 for i in xs2]
y2 = [chord_err_series[i] for i in xs2]
ax.plot(t2, y2, "-", linewidth=1.0, color="#1f77b4")
ax.plot(t2, y2, ".", markersize=3, color="#1f77b4")
ax.axhline(0, color="black", linewidth=0.8)
for i in edge_idx:
    if i_a <= i <= i_b:
        ax.axvline((i - i_a) / 16.0, color="red", linestyle=":", alpha=0.5)
ax.set_title("② 扇区内插值相位偏差（估算角 − 相邻两次真实霍尔边沿连线，红线 = 霍尔跳变沿）", fontproperties=fp, fontsize=12)
ax.set_xlabel("时间 (ms)", fontproperties=fp)
ax.set_ylabel("角度偏差 (电角度 °)", fontproperties=fp)
ax.grid(alpha=0.3)

# Panel 3: per-step mean and min/max bar chart
ax = axes[2]
s_idx = list(range(6))
means = [sum(chord_err_by_step[s]) / len(chord_err_by_step[s]) for s in s_idx]
mins = [min(chord_err_by_step[s]) for s in s_idx]
maxs = [max(chord_err_by_step[s]) for s in s_idx]
w_hi = [x - m for x, m in zip(maxs, means)]
w_lo = [m - x for x, m in zip(mins, means)]
ax.bar(s_idx, means, width=0.5, color="#4c9aff", alpha=0.85, label="扇区内平均偏差")
ax.errorbar(s_idx, means, yerr=[w_lo, w_hi], fmt="none", ecolor="black", capsize=5, label="瞬时最小~最大范围")
for s, m in zip(s_idx, means):
    ax.text(s, m + 0.18 if m >= 0 else m - 0.45, "%+.2f°" % m, ha="center", fontproperties=fp, fontsize=10)
ax.axhline(0, color="black", linewidth=0.8)
ax.set_xticks(s_idx)
ax.set_xticklabels(["扇区 %d\n(宽 %.1f°)" % (s, true_w[s]) for s in s_idx], fontproperties=fp)
ax.set_ylabel("角度偏差 (°)", fontproperties=fp)
ax.set_ylim(-4.0, 4.5)
ax.set_title("③ 各扇区插值偏差统计（%d 帧 16kHz 快照，共 %d 个完整扇区）" % (len(batches), len(segs)), fontproperties=fp, fontsize=12)
ax.legend(prop=fp)
ax.grid(alpha=0.3, axis="y")

# Panel 4: pre-edge remaining angle to target boundary
ax = axes[3]
data_box = [pre_edge_rem_by_step[s] for s in s_idx]
bp = ax.boxplot(data_box, positions=s_idx, widths=0.5, patch_artist=True)
for patch in bp["boxes"]:
    patch.set_facecolor("#ffd966")
ax.axhline(deg_per_tick, color="green", linestyle="--", label="理想值：恰好 1 拍角度 = %.2f°（跳变前一拍还差 1 拍就到边界）" % deg_per_tick)
ax.set_xticks(s_idx)
ax.set_xticklabels(["进入扇区 %d 前" % s for s in s_idx], fontproperties=fp)
ax.set_ylabel("距新扇区边界还差 (°)", fontproperties=fp)
ax.set_title("④ 霍尔跳变前一拍的外推残差（反映插值斜率误差 + PWM 整拍采样量化）", fontproperties=fp, fontsize=11)
ax.legend(prop=fp)
ax.grid(alpha=0.3, axis="y")

plt.tight_layout()
out_png = HERE + r"\hall_vs_est_angle_err_%s.png" % time.strftime("%H%M%S")
plt.savefig(out_png, dpi=130)
print("Saved figure:", out_png)
