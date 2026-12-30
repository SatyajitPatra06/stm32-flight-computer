ROOT := ../..
C := $(ROOT)/firmware/common
CFLAGS := -std=c11 -g -O1 -Wall -Wextra -Werror -DFC_HOST_TEST -I$(C)/include -I$(C)/generated \
          -fsanitize=address,undefined -fno-sanitize-recover=undefined
SRC := $(wildcard *.c) $(wildcard $(C)/src/*.c) $(C)/generated/fc_bus.c

test: build/unit_tests
	./build/unit_tests

build/unit_tests: $(SRC) $(wildcard *.h) tests.def $(wildcard $(C)/include/*.h)
	mkdir -p build
	$(CC) $(CFLAGS) -o $@ $(SRC) -lm

clean:
	rm -rf build
.PHONY: test clean
