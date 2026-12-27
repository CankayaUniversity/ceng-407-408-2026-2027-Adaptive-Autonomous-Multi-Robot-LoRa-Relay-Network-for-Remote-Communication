# make          command-line experiments and the browser page
# make cli      build/lora_sim only (gcc or clang)
# make web      index.html (needs clang with the wasm32 target, wasm-ld, node)
ALG  := $(wildcard ../algorithms/src/*.c)
CORE := $(wildcard core/*.c)
HDR  := $(wildcard ../algorithms/include/*.h core/*.h)
INC  := -I../algorithms/include -Icore

all: cli web
cli: build/lora_sim
web: index.html

build/lora_sim: cli/main.c $(CORE) $(ALG) $(HDR)
	@mkdir -p build
	$(CC) -std=c11 -O2 -fno-math-errno -Wall -Wextra $(INC) cli/main.c $(CORE) $(ALG) -lm -lpthread -o $@

index.html: $(wildcard web/*) $(wildcard web/libc/*) $(CORE) $(ALG) $(HDR)
	node web/build.mjs

clean:
	rm -rf build
.PHONY: all cli web clean
