@echo off
rem Compila src\main.c com SDCC e gera Caneta_Ultrassonica.hex
cd /d "%~dp0"
set SDCC=sdcc
set PACKIHX=packihx
where sdcc >nul 2>nul || set SDCC="C:\Program Files\SDCC\bin\sdcc.exe"
where packihx >nul 2>nul || set PACKIHX="C:\Program Files\SDCC\bin\packihx.exe"
if not exist build mkdir build
%SDCC% -mstm8 --std-sdcc99 --opt-code-size -o build\ src\main.c
if errorlevel 1 goto erro
%PACKIHX% build\main.ihx > Caneta_Ultrassonica.hex
if errorlevel 1 goto erro
echo.
echo OK: Caneta_Ultrassonica.hex gerado.
pause
exit /b 0
:erro
echo.
echo ERRO na compilacao.
pause
exit /b 1
