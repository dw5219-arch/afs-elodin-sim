@echo off
rem Double-click to open the ground station display.
rem Installs the Python packages the first time if they're missing, then starts the window without a console.
cd /d "%~dp0"
python -c "import dearpygui, serial" 2>nul || (
    echo Installing required Python packages...
    python -m pip install -r requirements.txt || (pause & exit /b 1)
)
start "" pythonw main.py
