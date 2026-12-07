import os, sys, json, math
import numpy as np
R = r"E:/UDMT/robotarm-6-axis"; sys.path.insert(0, R); os.chdir(R)
from kinematics_poe import build_model_from_robot_project
from dong_hoc_step import TOOL_LENGTH_MM, JOINT_POINTS, JOINT_AXES
from donghoc import HOME_JOINTS_DEG
m = build_model_from_robot_project(R, tool_length_m=TOOL_LENGTH_MM/1000)
m.lock_joint(1, 0.0)
out = {}
B = m.base_from_cad
pts = [(B @ np.append(p, 1))[:3]*1000 for p in JOINT_POINTS]
axs = [B[:3,:3] @ a for a in JOINT_AXES]
out["points_base_mm"] = [np.round(p,1).tolist() for p in pts]
out["axes_base"] = [np.round(a,3).tolist() for a in axs]
def tcp(q):
    T = m.fk_deg(q); z = T[:3,2]
    return np.round(T[:3,3]*1000,1).tolist(), round(math.degrees(math.acos(min(1,-z[2]))),1)
out["fk_q0"] = tcp([0]*6); out["fk_home"] = tcp(HOME_JOINTS_DEG)
DOWN = np.array([0,0,-1.0])
res = {}
for name, xyz in {"pick": [250,0,87], "pick_above": [250,0,147], "DONG_BANG": [100,255,140], "LOI": [220,170,150], "TRUNG_DU": [320,30,180]}.items():
    q, info = m.solve_ik(np.array(xyz)/1000, approach=DOWN, seed_deg=HOME_JOINTS_DEG)
    if q is None: res[name] = {"xyz": xyz, "ok": False, "reason": info.get("reason")}; continue
    p, tilt = tcp(q)
    res[name] = {"xyz": xyz, "q": np.round(q,2).tolist(), "fk": p, "tilt": tilt, "iters": info.get("iterations"), "err_mm": round(info.get("position_error_mm",0),3)}
out["ik"] = res
J = m.jacobian(np.radians(HOME_JOINTS_DEG)); s = np.linalg.svd(J[:3][:, [0,2,3,4,5]], compute_uv=False)
out["jac_home_sv"] = np.round(s,4).tolist()
# steps per degree
micro=[8,8,8,16,16,16]; gear=[81,108,81,5.181818,2.5,1]; spd=[20*0+0,20,40,90,45,0]
out["spdeg"] = [round(200*mi*g/360,3) for mi,g in zip(micro,gear)]
json.dump(out, open(R+"/.tmp/pdf_dong_hoc/so_lieu.json","w"), indent=1, ensure_ascii=False)
print(json.dumps(out, indent=1, ensure_ascii=False))
# --- hình 1: sơ đồ nhìn ngang (mặt phẳng XZ) ở HOME ---
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
def chain(q):
    T, fr = m.fk(np.radians(q), return_all_frames=True)
    P = [np.array([0,0,0.0])]
    for i,p in enumerate(JOINT_POINTS):
        Fi = fr[i]  # frame trước khớp i
        P.append((Fi @ np.append(B @ np.append(p,1) if False else (B@np.append(p,1))[:3],1))[:3] if False else (B @ (m.link_transforms_cad(np.radians(q))[i-1] if i>0 else np.eye(4)) @ np.append(p,1))[:3])
    P.append(T[:3,3]); return np.array(P)*1000
fig, ax = plt.subplots(figsize=(7,5))
for q, lab, c in [([0]*6, "q = 0 (Lưu Gốc)", "#999"), (HOME_JOINTS_DEG, "HOME [0,0,-10,0,-10,0]", "#1f5fbf")]:
    P = chain(q); r = P[:,0]; ax.plot(r, P[:,2], "-o", color=c, lw=2.5 if c!="#999" else 1.5, label=lab)
    if c != "#999":
        for i,(x,z) in enumerate(zip(r[1:7], P[1:7,2])): ax.annotate(f"J{i+1}", (x,z), xytext=(6,6), textcoords="offset points", fontsize=10, color=c)
        ax.annotate("TCP", (r[-1],P[-1,2]), xytext=(6,-12), textcoords="offset points", fontsize=10, color=c)
ax.axhline(0, color="k", lw=0.8); ax.set_xlabel("X (mm) – hướng ra băng tải"); ax.set_ylabel("Z (mm) – hướng lên")
ax.set_aspect("equal"); ax.grid(alpha=.3); ax.legend(); ax.set_title("Nhìn ngang mặt phẳng XZ (hệ BASE)")
fig.tight_layout(); fig.savefig(R+"/.tmp/pdf_dong_hoc/hinh_tu_the.png", dpi=160)
# --- hình 2: vùng với tới khi đầu hút thẳng đứng, J2 khóa ---
rs, zs, tl = [], [], []
for z in range(40, 200, 10):
    for r in range(200, 340, 5):
        q, info = m.solve_ik(np.array([r,0,z])/1000, approach=DOWN, seed_deg=HOME_JOINTS_DEG)
        if q is not None: rs.append(r); zs.append(z); tl.append(info["tilt_deg"])
fig, ax = plt.subplots(figsize=(7,4))
sc = ax.scatter(rs, zs, c=tl, cmap="viridis", s=28, vmin=0, vmax=15); fig.colorbar(sc, label="độ nghiêng đầu hút (°)")
for n,(x,y,zz) in {"Gắp":(250,0,87),"Đồng bằng":(100,255,140),"Lỗi":(220,170,150),"Trung du":(320,30,180)}.items():
    ax.plot(math.hypot(x,y), zz, "r*", ms=12); ax.annotate(n,(math.hypot(x,y),zz), xytext=(5,5), textcoords="offset points", color="r")
ax.set_xlabel("r = √(x²+y²) (mm)"); ax.set_ylabel("z (mm)"); ax.set_title("Điểm IK giải được (J2 khóa 0°, nghiêng ≤ 15°)"); ax.grid(alpha=.3)
fig.tight_layout(); fig.savefig(R+"/.tmp/pdf_dong_hoc/hinh_vung_voi.png", dpi=160)
