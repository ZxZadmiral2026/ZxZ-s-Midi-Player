ZxZ's MIDI Player (A+ MIDI Player) - source code
Written in C with SDL2. SoundFont playback uses TinySoundFont (tsf.h, MIT license).

Files: main.c (the player), font.h (text font), tsf.h (TinySoundFont), build.sh / build.bat (build scripts)

Build for Windows: needs the SDL2 mingw libraries in a folder named SDL2-2.30.11 next to main.c, and: pip install ziglang
Then run: sh build.sh

Render MP4 needs ffmpeg.exe in the same folder as the program (not included). Get it from https://www.gyan.dev/ffmpeg/builds/ or https://github.com/BtbN/FFmpeg-Builds/releases
Optional: watermark.png next to the program is used if you choose the watermark option when rendering.

Credits: SDL2 (zlib license), TinySoundFont by Bernhard Schelling (MIT).
SoundFont Project CF-162 by Kryomel (CC BY): https://musical-artifacts.com/artifacts/8368 (not included)
