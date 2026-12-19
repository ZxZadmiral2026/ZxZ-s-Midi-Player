@echo off
rem Native Windows build. Easiest: install MSYS2 (msys2.org), then in its MINGW64 shell run:
rem   pacman -S mingw-w64-x86_64-gcc mingw-w64-x86_64-SDL2 make   and   make
rem This script does the same thing if gcc, pkg-config and SDL2 are already on PATH.
cd /d "%~dp0"
for /f "delims=" %%i in ('pkg-config --cflags --libs sdl2') do set SDL=%%i
gcc -O3 main.c -o APlusMidiPlayer.exe %SDL% -mwindows -lm
if errorlevel 1 (echo Build failed - see build.bat comments) else (echo Built APlusMidiPlayer.exe)
