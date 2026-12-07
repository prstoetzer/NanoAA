# NanoAA host simulator and unit tests
CC      ?= gcc
CFLAGS  += -O2 -g -Wall -Wextra -Wno-unused-parameter -DAA_HOST -I. -I../aa
AA_SRC   = ../aa/aa_core.c ../aa/aa_fmt.c ../aa/aa_bands.c ../aa/aa_gfx.c ../aa/aa_fonts.c ../aa/aa_ui.c

all: sim test_core

sim: sim_main.c $(AA_SRC) ../aa/*.h sim_port.h
	$(CC) $(CFLAGS) -o $@ sim_main.c $(AA_SRC) -lm

test_core: test_core.c ../aa/aa_core.c ../aa/aa_fmt.c ../aa/aa_bands.c
	$(CC) $(CFLAGS) -o $@ test_core.c ../aa/aa_core.c ../aa/aa_fmt.c ../aa/aa_bands.c -lm

test: test_core
	./test_core

shots: sim
	rm -rf out && mkdir -p out
	for s in scripts/*.txt; do ./sim $$s out || exit 1; done
	python3 ppm2png.py out

clean:
	rm -rf sim test_core out
