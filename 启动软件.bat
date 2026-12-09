@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
set "APP_PYTHON=%~dp0.venv\Scripts\python.exe"
if not exist "%APP_PYTHON%" (
    echo 未找到软件运行环境：%APP_PYTHON%
    echo 请先恢复本软件的 .venv 环境。
    pause
    exit /b 1
)
if /I "%~1"=="--check" goto check
echo 正在启动现场装车作业系统，请勿关闭此窗口。
"%APP_PYTHON%" -B "%~dp0main.py"
set "APP_EXIT_CODE=%ERRORLEVEL%"
if not "%APP_EXIT_CODE%"=="0" (
    echo.
    echo 软件启动失败，请查看上方错误；同时确认 MySQL80 服务正在运行。
    pause
)
exit /b %APP_EXIT_CODE%

:check
"%APP_PYTHON%" -B -c "import main, ui; import lidar_monitor; import lidar_workspace; from lidar.itl_conversion_service import ItlConversionWatcher; from services.lidar_runtime import get_lidar_runtime; print('Startup imports OK; no UI, database changes or device operations started.')"
exit /b %ERRORLEVEL%
