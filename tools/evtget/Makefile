CC ?= gcc
CFLAGS ?= -O2 -Wall -Wextra -std=gnu11

all: evtget

evtget: evtget.c evt_parse.c evt_parse.h
	$(CC) $(CFLAGS) -o $@ evtget.c evt_parse.c -lpthread

test_parse: test_parse.c evt_parse.c evt_parse.h
	$(CC) $(CFLAGS) -o $@ test_parse.c evt_parse.c

test: test_parse
	./test_parse

clean:
	rm -f evtget test_parse

.PHONY: all test clean
