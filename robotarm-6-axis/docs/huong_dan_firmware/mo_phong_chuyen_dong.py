"""Mô phỏng lại ĐÚNG thuật toán chuyển động của firmware robotarmver2.ino (moveSynchronized + ProfileTask)
bằng Python để vẽ hình cho tài liệu. Không chạy động cơ thật."""
import math, os
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
OUT = os.path.dirname(os.path.abspath(__file__))
MICRO = [8, 8, 8, 16, 16, 16]; GEAR = [81, 108, 81, 5.181818, 2.5, 1.0]
SPD_DEG = [0, 20, 40, 90, 45, 0]; ACC_DEG = [0, 20, 60, 180, 90, 0]
SPD_STEP = [4800, 3200, 3200, 2000, 2200, 3000]; ACC_STEP = [8000, 4000, 4000, 800, 1000, 1800]
spdeg = [200 * m * g / 360 for m, g in zip(MICRO, GEAR)]
vmax = [min(SPD_DEG[i] * spdeg[i] if SPD_DEG[i] else SPD_STEP[i], 18000) for i in range(6)]
amax = [ACC_DEG[i] * spdeg[i] if ACC_DEG[i] else ACC_STEP[i] for i in range(6)]

def move_sync(q_from, q_to):
    """moveSynchronized(): trả về (đích bước, tốc độ đặt) từng khớp."""
    tgt = [round(q_to[i] * spdeg[i]) for i in range(6)]; cur = [round(q_from[i] * spdeg[i]) for i in range(6)]
    d = [abs(t - c) for t, c in zip(tgt, cur)]
    d = [0 if x <= (1 if GEAR[i] <= 1.5 else 2) else x for i, x in enumerate(d)]
    t_sync = max(d[i] / vmax[i] for i in range(6) if d[i] > 0)
    v = [max(150, min(vmax[i], d[i] / t_sync)) if d[i] else 0 for i in range(6)]
    return cur, tgt, v, t_sync

def profile(cur, tgt, vm, a, T=8.0, dt=0.001):
    """ProfileTask 1 kHz: v_des = sign(d)·min(vmax, sqrt(2a|d|)); v đổi tối đa a·dt mỗi ms. pos tích phân như ISR."""
    pos, v, ts, ps, vs = float(cur), 0.0, [], [], []
    for k in range(int(T / dt)):
        d = tgt - round(pos)
        vd = 0.0 if d == 0 else math.copysign(min(vm, math.sqrt(2 * a * abs(d)), 18000), d)
        dv = a * dt
        v = v + dv if vd > v + dv else (v - dv if vd < v - dv else vd)
        if d == 0 and abs(v) <= 2 * dv: v = 0
        pos += v * dt
        ts.append(k * dt); ps.append(pos); vs.append(v)
    return ts, ps, vs

# Hình 1: profile hình thang (J1 quay 68.6°) và tam giác (J1 quay 3°)
fig, axs = plt.subplots(1, 2, figsize=(10, 3.4))
for ax, ang, title in [(axs[0], 68.59, "J1 quay 68.6° → hình THANG"), (axs[1], 3.0, "J1 quay 3° → hình TAM GIÁC")]:
    t, p, v = profile(0, round(ang * spdeg[0]), vmax[0], amax[0], T=6.5 if ang > 10 else 0.8)
    ax.plot(t, [max(0.0, x) / spdeg[0] for x in v], color="#1f5fbf", lw=2)
    ax.set_title(title); ax.set_xlabel("thời gian (s)"); ax.set_ylabel("vận tốc khớp (°/s)"); ax.grid(alpha=.3)
    ax.axhline(vmax[0] / spdeg[0], ls="--", color="#c00", lw=1); ax.text(t[len(t)//2], vmax[0] / spdeg[0] * 1.02, "v_max", color="#c00")
fig.tight_layout(); fig.savefig(os.path.join(OUT, "hinh_profile_hinh_thang.png"), dpi=160)

# Hình 2: HOME → thùng Đồng bằng, đồng bộ 3 khớp
home = [0, 0, -10, 0, -10, 0]; dong_bang = [68.59, 0, -15.14, 0, -14.47, 0]
cur, tgt, v, ts = move_sync(home, dong_bang)
print("t_sync", round(ts, 3), "toc do dat (xung/s):", [round(x) for x in v], "delta buoc:", [abs(a - b) for a, b in zip(tgt, cur)])
fig, ax = plt.subplots(figsize=(8, 3.6))
for i, c in [(0, "#1f5fbf"), (2, "#26a269"), (4, "#e07a00")]:
    if v[i] == 0: continue
    t, p, _ = profile(cur[i], tgt[i], v[i], amax[i], T=6.5)
    frac = [(x - cur[i]) / (tgt[i] - cur[i]) * 100 for x in p]
    ax.plot(t, frac, color=c, lw=2, label=f"J{i+1}: {abs(tgt[i]-cur[i])} bước, đặt {v[i]:.0f} xung/s")
ax.set_xlabel("thời gian (s)"); ax.set_ylabel("% quãng đường đã đi"); ax.grid(alpha=.3); ax.legend(loc="lower right")
ax.set_title("HOME → thùng Đồng bằng: các khớp chạy đồng bộ (t_sync = %.2f s)" % ts)
fig.tight_layout(); fig.savefig(os.path.join(OUT, "hinh_dong_bo_khop.png"), dpi=160)

# Hình 3: DDA – ISR 40 kHz tạo xung
fig, ax = plt.subplots(figsize=(8, 2.4))
rate = int(5000 / 40000 * 65536); ph = 0; xs = []; ys = []; hi = False
for k in range(40):
    if hi: hi = False; y = 0
    else:
        ph += rate; y = 0
        if ph >= 65536: ph -= 65536; hi = True; y = 1
    xs += [k, k + 1]; ys += [y, y]
ax.plot([x * 25 for x in xs], ys, color="#1f5fbf"); ax.set_yticks([0, 1]); ax.set_yticklabels(["LOW", "HIGH"])
ax.set_xlabel("µs (mỗi tick ISR = 25 µs)"); ax.set_title("Chân STEP khi vận tốc = 5000 xung/s: cứ 8 tick (200 µs) tràn pha 1 lần → 1 xung")
ax.grid(alpha=.3); fig.tight_layout(); fig.savefig(os.path.join(OUT, "hinh_dda_xung.png"), dpi=160)
print("vmax xung/s:", [round(x) for x in vmax], "amax:", [round(x) for x in amax], "buoc/do:", [round(x, 3) for x in spdeg])
