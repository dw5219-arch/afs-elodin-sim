@echo off
rem Double-click to open the flight viewer, or drag CSV files onto this file to open them.
rem Installs the Python packages the first time if they're missing, then starts the window without a console.
cd /d "%~dp0"
python -c "import PySide6, pyqtgraph, pandas, numpy, scipy" 2>nul || (
    echo Installing required Python packages...
    python -m pip install -r requirements.txt || (pause & exit /b 1)
)
start "" pythonw "%~dp0flight_viewer.py" %*
