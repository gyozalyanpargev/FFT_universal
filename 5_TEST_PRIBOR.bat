@echo off
cd /d "%~dp0pribor"
python -m unittest -v test_pribor
pause
