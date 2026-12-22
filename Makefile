# MicroOPN: All-Integer OPN2 (YM2612) + SN76489 (PSG) VGM/PGM Engine

CC       ?= gcc
CXX      ?= g++
CFLAGS   ?= -O3 -Wall -Wextra -pedantic -std=c99 -Iinclude
CXXFLAGS ?= -O3 -Wall -Wextra -std=c++17 -Iinclude -Isrc

C_SRCS   = src/micro_opn2.c src/micro_sn76489.c src/micro_vgm.c
CXX_SRCS = src/cpu6502.cpp src/micro_pgm.cpp
BIN_DIR  = bin
OBJ_DIR  = $(BIN_DIR)/obj

C_OBJS   = $(OBJ_DIR)/micro_opn2.o $(OBJ_DIR)/micro_sn76489.o $(OBJ_DIR)/micro_vgm.o
CXX_OBJS = $(OBJ_DIR)/cpu6502.o $(OBJ_DIR)/micro_pgm.o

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
	@mkdir -p $(BIN_DIR) $(OBJ_DIR)

$(OBJ_DIR)/micro_opn2.o: src/micro_opn2.c include/micro_opn2.h include/micro_opn_config.h | directories
	$(CC) $(CFLAGS) -c -o $@ $<

$(OBJ_DIR)/micro_sn76489.o: src/micro_sn76489.c include/micro_sn76489.h include/micro_opn_config.h | directories
	$(CC) $(CFLAGS) -c -o $@ $<

$(OBJ_DIR)/micro_vgm.o: src/micro_vgm.c include/micro_vgm.h include/micro_opn2.h include/micro_sn76489.h include/micro_opn_config.h | directories
	$(CC) $(CFLAGS) -c -o $@ $<

$(OBJ_DIR)/cpu6502.o: src/cpu6502.cpp src/cpu6502.hpp | directories
	$(CXX) $(CXXFLAGS) -c -o $@ $<

$(OBJ_DIR)/micro_pgm.o: src/micro_pgm.cpp include/micro_pgm.h src/cpu6502.hpp include/micro_opn2.h include/micro_sn76489.h | directories
	$(CXX) $(CXXFLAGS) -c -o $@ $<

$(OBJ_DIR)/vgm2wav.o: examples/vgm2wav.c include/micro_vgm.h include/micro_pgm.h | directories
	$(CC) $(CFLAGS) -c -o $@ $<

$(OBJ_DIR)/vgmplayer.o: examples/vgmplayer/vgmplayer.c include/micro_vgm.h include/micro_pgm.h | directories
	$(CC) $(CFLAGS) -Iexamples/vgmplayer $(PLAYER_CFLAGS) -c -o $@ $<

$(BIN_DIR)/vgmplayer: $(C_OBJS) $(CXX_OBJS) $(OBJ_DIR)/vgmplayer.o
	$(CXX) -o $@ $^ $(PLAYER_LIBS)

$(BIN_DIR)/vgm2wav: $(C_OBJS) $(CXX_OBJS) $(OBJ_DIR)/vgm2wav.o
	$(CXX) -o $@ $^

clean:
	rm -rf $(BIN_DIR) output.wav

.PHONY: all directories clean
