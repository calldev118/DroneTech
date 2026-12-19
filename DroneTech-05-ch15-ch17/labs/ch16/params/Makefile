# Host tests for the parameter store (Lab 16.2): gcc on the PC (WSL), no board.
#   make test      unit tests + power-cut torture, with address and UB sanitizers
#   make analyze   GCC's static analyser (-fanalyzer) on the store
#   make cppcheck  cppcheck with its MISRA C 2012 add-on (tools/cppcheck)
CC     = gcc
CFLAGS = -std=c11 -O1 -g -Wall -Wextra -Wconversion -Wshadow -Werror
SAN    = -fsanitize=address,undefined -fno-omit-frame-pointer
SRC    = param_store.c flash_sim.c naive_store.c test_param_store.c
ROOT  := $(abspath ../../..)
CPPCHECK = $(ROOT)/tools/cppcheck/run.sh

test: build/test
	./build/test

build/test: $(SRC) param_store.h flash.h flash_sim.h Makefile
	@mkdir -p build
	$(CC) $(CFLAGS) $(SAN) $(SRC) -o $@

analyze:
	$(CC) $(CFLAGS) -fanalyzer -c param_store.c -o /dev/null

# 8.7 is suppressed: checked alone, param_store.c's callers are in other files
cppcheck:
	$(CPPCHECK) --addon=misra --enable=warning,style --suppress=misra-c2012-8.7 \
	    --template='{file}:{line}: {id}: {message}' param_store.c

clean:
	rm -rf build
.PHONY: test analyze cppcheck clean
