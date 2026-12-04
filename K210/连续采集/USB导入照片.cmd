@echo off
python "%~dp0download_k210_usb.py"
if errorlevel 1 pause
