# Host test of the KIMNET network port (../kimnet.c), using stand-ins for
# the Pico SDK (stubs/) and the real picowi headers.
CFLAGS = -Wall -Wextra -Wno-unused-parameter -g -Istubs -I.. -I../picowi

# kimnet.c is compiled from a copy here, so that its #include "config.h"
# finds the stand-in in stubs/ rather than the firmware's own.
kimnet_test: kimnet_test.c ../kimnet.c ../kimnet.h
	cp ../kimnet.c kimnet_copy.c
	$(CC) $(CFLAGS) -o $@ kimnet_test.c kimnet_copy.c

test: kimnet_test
	./kimnet_test

clean:
	rm -f kimnet_test kimnet_copy.c

.PHONY: test clean
