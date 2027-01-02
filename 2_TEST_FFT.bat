@echo off
set N=
set /p N=FFT 1024, 2048, 4096, 8192? 
if "%N%"=="" set N=8192
call "%~dp0cyclone\sim\run_modelsim.bat" run.do %N%
