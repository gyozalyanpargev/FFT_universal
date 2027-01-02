@echo off
rem run_modelsim.bat run.do 4096
cd /d "%~dp0"
set VS=C:\intelFPGA_lite\18.1\modelsim_ase\win32aloem\vsim.exe
if not exist "%VS%" set VS=vsim.exe
"%VS%" -do "do %1 %2"
if errorlevel 1 pause
