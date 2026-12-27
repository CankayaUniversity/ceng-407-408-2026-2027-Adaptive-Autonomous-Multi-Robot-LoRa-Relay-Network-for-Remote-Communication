# make test   build and run the unit tests on a PC (gcc or clang)
CFLAGS ?= -std=c99 -O2 -g -Wall -Wextra -Wpedantic -fsanitize=undefined -fsanitize-undefined-trap-on-error
SRC := $(wildcard src/*.c)
HDR := $(wildcard include/*.h)

test: build/test_all build/test_esp32
	./build/test_all
	./build/test_esp32

build/test_all: test/test_all.c $(SRC) $(HDR)
	@mkdir -p build
	$(CC) $(CFLAGS) -Iinclude test/test_all.c $(SRC) -lm -o $@

# The Arduino firmware with fake hardware headers: checks logic, not libraries.
build/test_esp32: test/test_esp32.cpp esp32/src/main.cpp $(wildcard test/stubs/*.h) $(SRC) $(HDR)
	@mkdir -p build/obj
	cd build/obj && $(CC) $(CFLAGS) -I../../include -c $(addprefix ../../,$(SRC))
	$(CXX) -std=c++17 -O2 -g -Wall -Wextra -Itest/stubs -Iinclude $< $(patsubst src/%.c,build/obj/%.o,$(SRC)) -lm -o $@

clean:
	rm -rf build
.PHONY: test clean
