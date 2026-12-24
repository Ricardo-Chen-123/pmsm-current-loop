@echo off
rem 构建单文件 exe（需要 Python 3.10+，先 pip install -r requirements.txt pyinstaller）
pyinstaller --noconfirm --clean --onefile --windowed --name PMSM_Host ^
  --exclude-module PySide6.QtNetwork --exclude-module PySide6.QtQml ^
  --exclude-module PySide6.QtQuick --exclude-module PySide6.QtSql ^
  --exclude-module PySide6.QtTest pmsm_host.py
echo.
echo 输出: dist\PMSM_Host.exe
