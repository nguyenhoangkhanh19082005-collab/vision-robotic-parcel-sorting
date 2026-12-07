@echo off
REM Vision GUI: camera, kiem tra, bang tai, mo hinh 3D 1:1
cd /d "%~dp0"
set PYTHONPATH=%~dp0src;%PYTHONPATH%
if exist ..\..\..\.venv\Scripts\python.exe (set PY=..\..\..\.venv\Scripts\python.exe) else (set PY=.venv\Scripts\python.exe)
%PY% -m machine_vision.vision_gui --config config\default.yaml
