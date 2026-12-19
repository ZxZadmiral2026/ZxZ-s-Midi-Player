@echo off
cd /d "%~dp0"
python -m ziglang cc -target x86_64-windows-gnu -O3 -s main.c -o APlusMidiPlayer.exe -ISDL2-2.30.11/x86_64-w64-mingw32/include/SDL2 -Dmain=SDL_main SDL2-2.30.11/x86_64-w64-mingw32/lib/libSDL2main.a SDL2-2.30.11/x86_64-w64-mingw32/lib/libSDL2.a -Wl,--subsystem,windows -lmingw32 -lm -ldinput8 -ldxguid -ldxerr8 -luser32 -lgdi32 -lwinmm -limm32 -lole32 -loleaut32 -lshell32 -lsetupapi -lversion -luuid -lcomdlg32 -ladvapi32
if errorlevel 1 (echo Build failed) else (echo Built APlusMidiPlayer.exe)
