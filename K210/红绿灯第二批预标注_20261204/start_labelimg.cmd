@echo off
setlocal
set "ENV_DIR=D:\myprograms\ZJUDancer\.envs\labelImg"
if not exist "%ENV_DIR%\python.exe" (
    echo LabelImg environment not found.
    pause
    exit /b 1
)
set "PATH=%ENV_DIR%\Library\bin;%ENV_DIR%\Scripts;%ENV_DIR%;%PATH%"
"%ENV_DIR%\python.exe" "%~dp0launch_labelimg.py" %*
if errorlevel 1 pause
