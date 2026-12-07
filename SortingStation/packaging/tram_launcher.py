"""Launcher .exe cho trạm phân loại (đóng gói bằng PyInstaller, xem build_exe.bat).

File .exe chỉ chứa Python + thư viện (PyQt6, VTK/PyVista, OpenCV, zxing-cpp, pyserial, supabase...).
Mã nguồn, cấu hình, tư thế đã dạy, .env và log vẫn đọc/ghi ở thư mục dự án E:\\UDMT, nên sửa code hoặc
config không cần đóng gói lại. Thư mục dự án được tìm theo thứ tự:
  1. biến môi trường UDMT_STATION_ROOT (trỏ tới thư mục SortingStation);
  2. đi ngược lên từ vị trí file .exe, gặp thư mục chứa config/station.yaml hoặc SortingStation/config/station.yaml.
"""
from __future__ import annotations

import os
import sys
from pathlib import Path


def _station_root() -> Path:
    env = os.environ.get("UDMT_STATION_ROOT")
    if env and (Path(env) / "config" / "station.yaml").is_file():
        return Path(env).resolve()
    start = Path(sys.executable if getattr(sys, "frozen", False) else __file__).resolve().parent
    for folder in (start, *start.parents):
        for candidate in (folder, folder / "SortingStation"):
            if (candidate / "config" / "station.yaml").is_file() and (candidate / "sorting_station").is_dir():
                return candidate
    raise SystemExit("Không tìm thấy thư mục SortingStation (cần config/station.yaml). "
                     "Đặt biến môi trường UDMT_STATION_ROOT trỏ tới thư mục đó.")


def _show_fatal(message: str) -> None:
    try:
        import ctypes
        ctypes.windll.user32.MessageBoxW(None, message, "Trạm phân loại – lỗi khởi động", 0x10)
    except Exception:
        pass


def main() -> int:
    root = _station_root()
    # Thư mục tạm của dự án (không ghi ra ổ C)
    tmp = root.parent / ".tmp"
    tmp.mkdir(exist_ok=True)
    for key in ("TEMP", "TMP", "TMPDIR"):
        os.environ[key] = str(tmp)
    os.chdir(root)
    sys.path.insert(0, str(root))
    try:
        from sorting_station.app import main as station_main
        return station_main(sys.argv[1:])
    except SystemExit:
        raise
    except BaseException as exc:  # bản windowed không có console: báo lỗi bằng hộp thoại và ghi log
        import traceback
        log = root / "logs" / "launcher_error.log"
        log.parent.mkdir(exist_ok=True)
        log.write_text(traceback.format_exc(), encoding="utf-8")
        _show_fatal(f"{exc}\n\nChi tiết: {log}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())


# --- Chỉ để PyInstaller thấy các thư viện mà mã nguồn trên đĩa sẽ import lúc chạy (không bao giờ gọi) ---
def _bundle_dependencies() -> None:  # pragma: no cover
    import PyQt6.QtCore, PyQt6.QtGui, PyQt6.QtWidgets, PyQt6.QtOpenGL, PyQt6.QtOpenGLWidgets, PyQt6.QtSvg  # noqa: F401,E401
    import cv2, numpy, yaml, dotenv, zxingcpp  # noqa: F401,E401
    import serial, serial.tools.list_ports  # noqa: F401,E401
    import pyvista, pyvistaqt, vtk, vtkmodules.all, vtkmodules.qt.QVTKRenderWindowInteractor  # noqa: F401,E401
    import supabase, postgrest, httpx  # noqa: F401,E401
