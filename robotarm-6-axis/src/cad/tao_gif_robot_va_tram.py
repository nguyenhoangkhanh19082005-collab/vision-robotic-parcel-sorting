"""Tạo ảnh động cho README GitHub (29/11/2026), render offscreen bằng PyVista từ đúng mesh CAD + mô hình động học PoE.

1. robot_chu_trinh_gap_tha.gif — robot chạy chu trình HOME → trên kiện → hút → nhấc → thùng Đồng bằng → nhả → HOME,
   góc khớp lấy từ IK (kinematics_poe, J2 khóa), vẽ vệt TCP và góc 6 khớp.
2. cad_tram_xoay_360.gif — mô hình toàn trạm (robot ở tư thế trưng bày SHOWCASE_DEG, băng tải, gá camera, đèn, cảm biến, cụm bơm) quay 360°.

Chạy:  E:\\UDMT\\.venv\\Scripts\\python.exe src\\cad\\tao_gif_robot_va_tram.py [thư_mục_ra]
"""
import json, math, os, sys
from pathlib import Path

import numpy as np
import pyvista as pv
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from kinematics_poe import build_model_from_robot_project  # noqa: E402
from dong_hoc_step import TOOL_LENGTH_MM  # noqa: E402
from donghoc import HOME_JOINTS_DEG  # noqa: E402

OUT = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "docs" / "media"
MESH = ROOT / "assets" / "ROBOTARM2_description" / "meshes"
EQUIP = ROOT.parent / "SortingStation" / "assets" / "station_equipment"
CONVEYOR = ROOT.parent / "SortingStation" / "assets" / "conveyor" / "conveyor.stl"
LINKS = ["base_link", "link_1_1", "link_2_1", "link_3_1", "link_4_1", "link_5_1", "link_6_1"]
COLORS = ["#c9ced6", "#e8883a", "#e8883a", "#e8883a", "#d9dde3", "#e8883a", "#d9dde3"]
SIZE = (960, 640)
# Tư thế trưng bày cho ảnh CAD toàn trạm (KHÔNG phải HOME thật): ở HOME mô hình cẳng tay sát đèn ring (khe 0.1 mm).
# J1 50° quay về phía thùng, J3 = J5 = −40° nâng tay, đầu hút vẫn chúc xuống; cách thiết bị gần nhất ≈ 43 mm.
SHOWCASE_DEG = [50.0, 0.0, -40.0, 0.0, -40.0, 0.0]


def load(path):
    m = pv.read(str(path)); m.points *= 0.001
    return m


def to_gif(frames, path, ms):
    imgs = [Image.fromarray(f).convert("P", palette=Image.ADAPTIVE, colors=160) for f in frames]
    imgs[0].save(path, save_all=True, append_images=imgs[1:], duration=ms, loop=0, optimize=True)
    print(f"{path.name}: {len(imgs)} khung, {path.stat().st_size / 2**20:.1f} MB")


def robot_scene(p, model):
    meshes = [load(MESH / f"{n}.stl") for n in LINKS]
    tools = [load(MESH / f"link_6_tool_{n}.stl") for n in ("ga", "giac_hut") if (MESH / f"link_6_tool_{n}.stl").is_file()]
    actors = [p.add_mesh(m, color=c, smooth_shading=True) for m, c in zip(meshes, COLORS)]
    actors += [p.add_mesh(t, color=c, smooth_shading=True) for t, c in zip(tools, ["#3b82f6", "#1f2937"])]

    def pose(q_deg):
        mats = model.link_transforms_base(np.radians(q_deg))
        for i, a in enumerate(actors):
            a.user_matrix = mats[min(i, 6)]
    return pose


def gif_robot(model):
    DOWN = np.array([0, 0, -1.0]); seed = list(HOME_JOINTS_DEG)

    def ik(xyz):
        nonlocal seed
        q, info = model.solve_ik(np.array(xyz) / 1000, approach=DOWN, seed_deg=seed)
        seed = list(q); return list(q)
    pick, drop = [250, 0, 87], [100, 255, 140]
    way = [(list(HOME_JOINTS_DEG), "HOME", 0), (ik([250, 0, 147]), "Tren kien +60 mm", 0), (ik(pick), "Hut kien", 1),
           (ik([250, 0, 147]), "Nhac len", 1), (ik([100, 255, 200]), "Tren thung Dong bang", 1), (ik(drop), "Nha kien", 2),
           (ik([100, 255, 200]), "Rut len", 0), (list(HOME_JOINTS_DEG), "Ve HOME", 0)]
    p = pv.Plotter(off_screen=True, window_size=SIZE)
    p.set_background("#0d1520", top="#1d2f42"); p.enable_anti_aliasing("ssaa")
    p.add_mesh(pv.Plane(center=(0.1, 0.05, -0.043), i_size=0.9, j_size=0.9, i_resolution=18, j_resolution=18),
               color="#2a3d50", style="wireframe")
    p.add_mesh(pv.Box((0.205, 0.295, -0.06, 0.06, 0.037, 0.087)), color="#d29922", opacity=0.9)   # kiện tại điểm gắp
    bx, by = 0.07, 0.22
    p.add_mesh(pv.Box((bx - 0.08, bx + 0.08, by - 0.07, by + 0.07, -0.043, 0.037)), color="#26a269", opacity=0.35)
    pose = robot_scene(p, model)
    p.camera_position = [(1.25, -1.05, 0.75), (0.12, 0.08, 0.13), (0, 0, 1)]
    trail, frames = [], []
    for k in range(len(way) - 1):
        (qa, _, _), (qb, label, tool) = way[k], way[k + 1]
        for s in np.linspace(0, 1, 14):
            w = (1 - math.cos(math.pi * s)) / 2                     # nội suy khớp mượt (giống profile hình thang)
            q = [a + (b - a) * w for a, b in zip(qa, qb)]
            pose(q)
            tcp = model.fk_deg(q)[:3, 3]; trail.append(tcp)
            if len(trail) > 1:
                p.add_mesh(pv.Line(trail[-2], trail[-1]), color="#38bdf8", line_width=3, name=f"tr{len(trail)}")
            txt = (f"{label}   |   giac hut: {['TAT', 'HUT', 'NHA'][tool]}\n"
                   f"J1 {q[0]:+6.1f}  J2 {q[1]:+5.1f} (khoa)  J3 {q[2]:+6.1f}  J4 {q[3]:+5.1f}  J5 {q[4]:+6.1f}  J6 {q[5]:+5.1f}\n"
                   f"TCP  x {tcp[0]*1000:5.0f}  y {tcp[1]*1000:5.0f}  z {tcp[2]*1000:5.0f} mm")
            p.add_text(txt, position="upper_left", font_size=10, color="white", name="hud")
            p.render(); frames.append(p.screenshot(return_img=True))
    p.close()
    to_gif(frames, OUT / "robot_chu_trinh_gap_tha.gif", 70)


def gif_station(model):
    p = pv.Plotter(off_screen=True, window_size=SIZE)
    p.set_background("#f4f6f8", top="#dfe6ee"); p.enable_anti_aliasing("ssaa")
    pose = robot_scene(p, model); pose(SHOWCASE_DEG)
    cfg = json.loads((EQUIP / "manifest.json").read_text(encoding="utf-8"))
    for part in cfg.get("parts", []):
        f = EQUIP / part["file"]
        if f.is_file():
            p.add_mesh(load(f), color=part.get("color", "#7a7f86"), smooth_shading=True)
    if CONVEYOR.is_file():
        p.add_mesh(load(CONVEYOR).translate((0.22, -0.10, -0.043), inplace=False), color="#4b5563", smooth_shading=True)
    for (cx, cy), c in [((0.07, 0.22), "#26a269"), ((0.24, 0.185), "#f85149"), ((0.37, 0.03), "#2f81f7")]:
        p.add_mesh(pv.Box((cx - 0.08, cx + 0.08, cy - 0.07, cy + 0.07, -0.043, 0.037)), color=c, opacity=0.35)
    p.add_mesh(pv.Box((0.175, 0.265, -0.06, 0.06, 0.039, 0.089)), color="#d29922")
    center = np.array([0.17, 0.05, 0.12]); frames = []
    for a in np.linspace(0, 2 * math.pi, 72, endpoint=False):
        eye = center + np.array([1.3 * math.cos(a - 0.9), 1.3 * math.sin(a - 0.9), 0.65])
        p.camera_position = [tuple(eye), tuple(center), (0, 0, 1)]
        p.render(); frames.append(p.screenshot(return_img=True))
    p.close()
    to_gif(frames, OUT / "cad_tram_xoay_360.gif", 80)


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    m = build_model_from_robot_project(ROOT, tool_length_m=TOOL_LENGTH_MM / 1000)
    m.lock_joint(1, 0.0)
    gif_robot(m)
    gif_station(m)
