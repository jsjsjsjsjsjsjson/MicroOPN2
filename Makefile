# MicroOPN: All-Integer OPN2 (YM2612) + SN76489 (PSG) VGM Engine

CC       ?= gcc
CFLAGS   ?= -O3 -Wall -Wextra -pedantic -std=c99 -Iinclude

SRCS     = src/micro_opn2.c src/micro_sn76489.c src/micro_vgm.c
BIN_DIR  = bin

SDL2_AVAILABLE := $(shell pkg-config --exists sdl2 && echo 1 || echo 0)

ifeq ($(SDL2_AVAILABLE),1)
    PLAYER_CFLAGS += -DHAVE_SDL2=1 $(shell pkg-config --cflags sdl2)
    PLAYER_LIBS   += $(shell pkg-config --libs sdl2) -lm
else
    PLAYER_CFLAGS += -DHAVE_SDL2=0
    PLAYER_LIBS   += -lm
endif

all: directories $(BIN_DIR)/vgmplayer $(BIN_DIR)/vgm2wav

directories:
	@mkdir -p $(BIN_DIR)

$(BIN_DIR)/vgmplayer: $(SRCS) examples/vgmplayer/vgmplayer.c
	$(CC) $(CFLAGS) -Iexamples/vgmplayer $(PLAYER_CFLAGS) -o $@ $^ $(PLAYER_LIBS)

$(BIN_DIR)/vgm2wav: $(SRCS) examples/vgm2wav.c
	$(CC) $(CFLAGS) -o $@ $^

clean:
	rm -rf $(BIN_DIR) output.wav

.PHONY: all directories clean
