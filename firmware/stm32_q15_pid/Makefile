CC ?= gcc
CFLAGS = -std=c99 -O2 -Wall -Wextra -Werror

all: q15_bench

q15_bench: q15_pid.c main_bench.c q15_pid.h
	$(CC) $(CFLAGS) -o $@ q15_pid.c main_bench.c

test: q15_bench
	./q15_bench

clean:
	rm -f q15_bench q15_bench.exe
