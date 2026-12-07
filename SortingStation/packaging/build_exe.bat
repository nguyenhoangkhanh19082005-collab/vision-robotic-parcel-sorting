@echo off
REM Dong goi GUI tram thanh E:\UDMT\_exe\TramPhanLoai\TramPhanLoai.exe (PyInstaller, onedir).
REM File tam va cache dat tren o E. Chay lai file nay khi them thu vien moi (sua code/config thi KHONG can).
set "TEMP=E:\UDMT\.tmp"
set "TMP=E:\UDMT\.tmp"
set "PYINSTALLER_CONFIG_DIR=E:\UDMT\.tmp\pyinstaller"
cd /d "%~dp0"
"E:\UDMT\.venv\Scripts\python.exe" -m PyInstaller --noconfirm --clean --windowed ^
  --name TramPhanLoai ^
  --distpath "E:\UDMT\_exe" --workpath "E:\UDMT\.tmp\pyi_build" --specpath "E:\UDMT\.tmp\pyi_build" ^
  --collect-all pyvista --collect-all pyvistaqt --collect-submodules vtkmodules --collect-data vtkmodules ^
  --collect-all zxingcpp --collect-submodules supabase --collect-submodules postgrest ^
  --collect-submodules realtime --collect-submodules gotrue --collect-submodules storage3 ^
  --exclude-module torch --exclude-module matplotlib --exclude-module tkinter --exclude-module pytest ^
  tram_launcher.py
