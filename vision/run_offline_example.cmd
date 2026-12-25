@echo off
setlocal

rem ----------------------------- User settings ------------------------------
set "PYTHON_EXE=python"
set "DATASET=path\to\real_test_camera_v1"
set "STEM=cap_20260801_082106_0001"
rem --------------------------------------------------------------------------

cd /d "%~dp0"
set "YOLO_CONFIG_DIR=%~dp0.runtime_cache\ultralytics"

"%PYTHON_EXE%" --version >nul 2>&1
if errorlevel 1 (
  echo [ERROR] Python is not available: %PYTHON_EXE%
  echo Activate the perception environment or edit PYTHON_EXE in this script.
  pause
  exit /b 1
)
if not exist "%DATASET%" (
  echo [ERROR] Dataset directory not found: %DATASET%
  echo Edit DATASET and STEM in this script before running the offline example.
  pause
  exit /b 1
)

"%PYTHON_EXE%" -m perception_runtime.offline_demo ^
  --dataset "%DATASET%" ^
  --stem "%STEM%" ^
  --config "%~dp0configs\runtime.yaml" ^
  --profile dog ^
  --output "%~dp0offline_example"

echo.
echo Result: %~dp0offline_example
pause
endlocal
