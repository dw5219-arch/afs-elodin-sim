@echo off
rem Double-click to open the flight replay simulator window (same as double-clicking sim_gui.pyw).
rem Needs CMake and Visual Studio 2022 with the C++ workload to build the simulator.
cd /d "%~dp0"
start "" pythonw sim_gui.pyw
