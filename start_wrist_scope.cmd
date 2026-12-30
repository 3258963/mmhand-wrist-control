@echo off
setlocal DisableDelayedExpansion

if not defined MMHAND_PYTHON if exist "%~dp0.venv\Scripts\python.exe" set "MMHAND_PYTHON=%~dp0.venv\Scripts\python.exe"
if not defined MMHAND_PYTHON if defined VIRTUAL_ENV if exist "%VIRTUAL_ENV%\Scripts\python.exe" set "MMHAND_PYTHON=%VIRTUAL_ENV%\Scripts\python.exe"
if not defined MMHAND_PYTHON for /f "delims=" %%P in ('py -3 -c "import sys; print(sys.executable)" 2^>nul') do set "MMHAND_PYTHON=%%P"
if not defined MMHAND_PYTHON for /f "delims=" %%P in ('python -c "import sys; print(sys.executable)" 2^>nul') do set "MMHAND_PYTHON=%%P"

if not exist "%MMHAND_PYTHON%" (
    echo Python not found: "%MMHAND_PYTHON%"
    exit /b 1
)

pushd "%~dp0" || exit /b 1
"%MMHAND_PYTHON%" wrist_scope.py %*
set "result=%errorlevel%"
popd
exit /b %result%
