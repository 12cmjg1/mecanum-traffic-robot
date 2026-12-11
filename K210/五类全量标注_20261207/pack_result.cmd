@echo off
setlocal
set "ENV_DIR=D:\myprograms\ZJUDancer\.envs\labelImg"
if not exist "%ENV_DIR%\python.exe" (
  echo LabelImg runtime not found: %ENV_DIR%
  pause
  exit /b 1
)
set "PATH=%ENV_DIR%;%ENV_DIR%\Lib\site-packages\PyQt5\Qt5\bin;%ENV_DIR%\Library\bin;%ENV_DIR%\Scripts;%SystemRoot%\System32;%SystemRoot%"
set "PYTHONHOME=%ENV_DIR%"
set "PYTHONPATH="
set "QT_PLUGIN_PATH=%ENV_DIR%\Lib\site-packages\PyQt5\Qt5\plugins"
set "QT_QPA_PLATFORM_PLUGIN_PATH=%ENV_DIR%\Lib\site-packages\PyQt5\Qt5\plugins\platforms"
set "PYTHONIOENCODING=utf-8"
"%ENV_DIR%\python.exe" "%~dp0pack_annotation_result.py" %*
if errorlevel 1 (
  echo Program failed. Keep this window open for the error message.
  pause
  exit /b 1
)
