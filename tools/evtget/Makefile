CC ?= gcc
CFLAGS ?= -O2 -Wall -Wextra -std=gnu11

all: evtget

evtget: evtget.c evt_parse.c evt_parse.h
	$(CC) $(CFLAGS) -o $@ evtget.c evt_parse.c -lpthread

test_parse: test_parse.c evt_parse.c evt_parse.h
	$(CC) $(CFLAGS) -o $@ test_parse.c evt_parse.c

test: test_parse
	./test_parse
ifeq ($(shell uname -s),Linux)
	@set -e; bin=$$(mktemp); trap 'rm -f "$$bin"' EXIT; \
		$(CC) $(CFLAGS) -UNDEBUG -o "$$bin" test_writer.c evt_parse.c -lpthread -Wl,--wrap=write; \
		"$$bin"
endif

clean:
	rm -f evtget test_parse

.PHONY: all test clean
