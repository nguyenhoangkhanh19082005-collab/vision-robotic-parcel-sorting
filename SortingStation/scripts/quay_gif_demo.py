"""Quay ảnh động (GIF) GUI trạm hợp nhất ở chế độ MÔ PHỎNG cho README GitHub — không cần camera/robot/băng tải.

Chạy 2 chu trình gắp – thả mô phỏng:
  A. kiện ĐẠT → THÙNG ĐỒNG BẰNG, quay tab DIGITAL TWIN 3D
  B. kiện LỖI → THÙNG LỖI, quay tab VẬN HÀNH
rồi chụp ảnh tĩnh từng tab. Ảnh lưu vào thư mục truyền vào (mặc định reports/media_demo).

Dùng:  E:\\UDMT\\.venv\\Scripts\\python.exe scripts\\quay_gif_demo.py [thư_mục_ra]
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sorting_station.station_config import install_import_paths, load_station_config, resolve_paths  # noqa: E402

FPS_CAPTURE = 4          # khung/giây khi chụp
SPEEDUP = 3              # GIF chạy nhanh gấp 3 thời gian thực
GIF_WIDTH = 1100
# 29/11/2026: tư thế "nghỉ" CHỈ DÙNG KHI QUAY ẢNH (không đổi HOME thật trong station.yaml / donghoc.py).
# Ở HOME thật, mô hình cẳng tay chạm sát đèn ring (khe hở 0.1 mm, do vị trí đèn mới là ước lượng) → ảnh trông dính nhau.
# Tư thế này (trong giới hạn khớp, J5 ≥ −42°): tay quay 50° về phía thùng, nâng cao, đầu hút vẫn chúc xuống; cách thiết bị gần nhất ≈ 43 mm.
SHOWCASE_DEG = [50.0, 0.0, -40.0, 0.0, -40.0, 0.0]


def save_gif(frames, path: Path) -> None:
    from PIL import Image

    imgs = []
    for qimg in frames:
        qimg = qimg.convertToFormat(qimg.Format.Format_RGB888)
        w, h = qimg.width(), qimg.height()
        im = Image.frombuffer("RGB", (w, h), bytes(qimg.constBits().asstring(qimg.sizeInBytes())), "raw", "RGB",
                              qimg.bytesPerLine(), 1)
        im = im.resize((GIF_WIDTH, round(h * GIF_WIDTH / w)), Image.LANCZOS)
        imgs.append(im.convert("P", palette=Image.ADAPTIVE, colors=128))
    duration = int(1000 / FPS_CAPTURE / SPEEDUP)
    imgs[0].save(path, save_all=True, append_images=imgs[1:] + [imgs[-1]] * 6, duration=duration, loop=0,
                 optimize=True)
    print(f"GIF {path.name}: {len(imgs)} khung, {path.stat().st_size / 2**20:.1f} MB")


def main() -> int:
    out = Path(sys.argv[1] if len(sys.argv) > 1 else ROOT / "reports" / "media_demo")
    out.mkdir(parents=True, exist_ok=True)
    config = load_station_config()
    paths = resolve_paths(config)
    install_import_paths(paths)

    from PyQt6.QtWidgets import QApplication

    from machine_vision.app import build_pipeline
    from machine_vision.config import load_config
    from machine_vision.paths import asset_root, runtime_root
    from machine_vision.services.evidence import EvidenceWriter
    from sorting_station.main_window import IntegratedMainWindow

    app = QApplication(sys.argv[:1])
    mv_config = load_config(paths.machine_vision_config).raw
    pipeline, _warning = build_pipeline(mv_config, asset_root(paths.machine_vision_config), runtime_root())
    evidence = EvidenceWriter({"enabled": False}, runtime_root())
    window = IntegratedMainWindow(mv_config, pipeline, evidence, asset_root(paths.machine_vision_config), config, paths)
    window.resize(1600, 960)
    window.show()

    def pump(seconds: float) -> None:
        end = time.time() + seconds
        while time.time() < end:
            app.processEvents()
            time.sleep(0.01)

    def record(tab: int, decision: str, destination: str, waybill: str, name: str) -> None:
        window.workspace_tabs.setCurrentIndex(tab)
        pump(1.5)
        controller = window.sorting_controller
        controller.on_inspection(decision, destination, waybill, start=False)
        frames = [window.grab().toImage() for _ in range(2)]
        controller.trigger_last()
        t0 = time.time()
        while time.time() - t0 < 120:
            pump(1.0 / FPS_CAPTURE)
            frames.append(window.grab().toImage())
            if window.sequencer.state in ("DONE", "FAULT", "IDLE") and time.time() - t0 > 3:
                break
        pump(1.0)
        frames.append(window.grab().toImage())
        print(f"{name}: trạng thái {window.sequencer.state}, {time.time() - t0:.0f} s")
        save_gif(frames, out / f"{name}.gif")

    window.poses.settings.home_joints_deg = list(SHOWCASE_DEG)   # chu trình bắt đầu/kết thúc ở tư thế nghỉ
    window.poses.taught.pop("home", None)                        # chỉ trong bộ nhớ, không ghi file
    window.sequencer.message.connect(lambda t: print("[SEQ]", t) if "Lỗi" in t else None)
    window.robot_window._set_joints_exact(SHOWCASE_DEG)
    window.cell.set_robot_command(SHOWCASE_DEG)
    pump(2.0)
    record(1, "PASS", "LOCAL_TEST", "SPXVN000DEMO1", "tram_digital_twin_chu_trinh")
    record(0, "REJECT", "DEFECT", "SPXVN000DEMO2", "tram_van_hanh_kien_loi")
    for idx in range(window.workspace_tabs.count()):
        window.workspace_tabs.setCurrentIndex(idx)
        pump(1.2)
        label = window.workspace_tabs.tabText(idx).replace("&&", "va").replace(" ", "_").replace("/", "_")
        window.grab().save(str(out / f"tab_{idx + 1}_{label}.png"))
    window.close()
    app.quit()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
