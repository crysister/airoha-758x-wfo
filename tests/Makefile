# SPDX-License-Identifier: GPL-2.0-only OR MIT
CC ?= gcc
CFLAGS := -std=c11 -Wall -Wextra -Werror -O2 -I../include -I../firmware

all: test_wfo_stub

test_wfo_stub: test_wfo_stub.c ../firmware/algo_wfo.c ../include/airoha_wfo_backend.h ../include/wfo_protocol.h ../include/wfo_layout.h ../firmware/algo_wfo.h
	$(CC) $(CFLAGS) test_wfo_stub.c ../firmware/algo_wfo.c -o $@

run: test_wfo_stub
	./test_wfo_stub

clean:
	rm -f test_wfo_stub

.PHONY: all run clean
