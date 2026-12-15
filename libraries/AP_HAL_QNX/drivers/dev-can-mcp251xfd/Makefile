# QNX SDP 8, aarch64: source ~/qnx800/qnxsdp-env.sh first
CC = qcc -Vgcc_ntoaarch64le
CFLAGS = -O2 -Wall -Wextra -Wno-unused-parameter -std=gnu11

all: dev-can-mcp251xfd cantest

dev-can-mcp251xfd: dev-can-mcp251xfd.c mcp251xfd.h
	$(CC) $(CFLAGS) -o $@ dev-can-mcp251xfd.c

cantest: cantest.c
	$(CC) $(CFLAGS) -o $@ cantest.c

clean:
	rm -f dev-can-mcp251xfd cantest

.PHONY: all clean
