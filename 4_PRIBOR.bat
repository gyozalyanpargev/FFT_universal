@echo off
cd /d "%~dp0pribor"
python fft_pribor.pyw
if errorlevel 1 pause
