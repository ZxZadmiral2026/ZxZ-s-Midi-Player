# A+ MIDI Player - build with:  make            (Linux / macOS / MSYS2, needs SDL2 dev package)
#                               make windows    (cross-compile from Linux/macOS, needs mingw-w64 or zig)
#                               make run | clean
#
# Install SDL2 dev files:  Debian/Ubuntu: sudo apt install libsdl2-dev
#                          Fedora:        sudo dnf install SDL2-devel
#                          Arch:          sudo pacman -S sdl2
#                          macOS:         brew install sdl2
#                          MSYS2:         pacman -S mingw-w64-x86_64-SDL2 mingw-w64-x86_64-gcc

CC       ?= cc
CFLAGS   ?= -O3
#SRC      := main.c font.h tsf.h song.h events.h midi_load.h audio.h \
#            audio_config.h audio_midi.h audio_pool.h audio_steal.h \
#            audio_render.h draw_cpu.h ui.h
SRC	   := $(wildcard audio/*.h) $(wildcard midi/*.h) $(wildcard render/*.h)

SDL_CFLAGS := $(shell pkg-config --cflags sdl2 2>/dev/null || sdl2-config --cflags 2>/dev/null)
SDL_LIBS   := $(shell pkg-config --libs sdl2 2>/dev/null || sdl2-config --libs 2>/dev/null)

ifeq ($(OS),Windows_NT)
  EXE := .exe
  LDFLAGS_OS := -mwindows
endif

APlusMidiPlayer$(EXE): $(SRC)
	@test -n "$(SDL_LIBS)" || { echo "SDL2 development files not found - see the install list at the top of this Makefile"; exit 1; }
	$(CC) $(CFLAGS) main.c -o $@ $(SDL_CFLAGS) $(SDL_LIBS) $(LDFLAGS_OS) -lm -pthread

# Windows .exe from another OS. Uses mingw-w64 if present, otherwise `pip install ziglang`.
# SDL2 mingw libs are downloaded automatically into ./SDL2-win on first use.
SDL_VER := 2.30.11
WINSDL  := SDL2-win/SDL2-$(SDL_VER)/x86_64-w64-mingw32
WINCC   := $(shell command -v x86_64-w64-mingw32-gcc 2>/dev/null || echo python3 -m ziglang cc -target x86_64-windows-gnu)

windows: APlusMidiPlayer.exe
APlusMidiPlayer.exe: $(SRC) $(WINSDL)/lib/libSDL2.a
	$(WINCC) $(CFLAGS) -s main.c -o $@ -I$(WINSDL)/include/SDL2 $(WINSDL)/lib/libSDL2main.a $(WINSDL)/lib/libSDL2.a \
	  -Wl,--subsystem,windows -lmingw32 -lm -ldinput8 -ldxguid -luser32 -lgdi32 -lwinmm -limm32 -lole32 -loleaut32 \
	  -lshell32 -lsetupapi -lversion -luuid -lcomdlg32 -ladvapi32
$(WINSDL)/lib/libSDL2.a:
	mkdir -p SDL2-win && curl -fL https://github.com/libsdl-org/SDL/releases/download/release-$(SDL_VER)/SDL2-devel-$(SDL_VER)-mingw.tar.gz | tar xz -C SDL2-win

run: APlusMidiPlayer$(EXE)
	./APlusMidiPlayer$(EXE)

clean:
	rm -f APlusMidiPlayer APlusMidiPlayer.exe

.PHONY: windows run clean
