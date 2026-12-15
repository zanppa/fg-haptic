# Makefile to build the FG-haptic executable

srcdir = .
EXE ?=

PKGS = sdl2 SDL2_net

CC = gcc
CFLAGS = -O2 -Wall -std=c99 \
         $(shell pkg-config --cflags $(PKGS))

DEFS = -D_POSIX_C_SOURCE

ifeq ($(OS),Windows_NT)
	# Windows: statically link SDL2_net, dynamically link SDL2.
    CFLAGS += $(shell pkg-config --cflags sdl2-compat)

    LIBS = -Wl,-Bstatic -lSDL2_net -Wl,-Bdynamic \
           $(shell pkg-config --libs sdl2-compat) \
           -lws2_32 -liphlpapi -lm -static-libgcc -mconsole

else
	# Linux: use system-installed libraries.
    CFLAGS += $(shell pkg-config --cflags sdl2 SDL2_net)

    LIBS = $(shell pkg-config --libs sdl2 SDL2_net) \
           -L/usr/local/lib -Wl,-rpath,/usr/local/lib -lm

endif

ifeq ($(OS),Windows_NT)
TARGETS = \
	fg-haptic$(EXE)
else
TARGETS = \
    fg-haptic$(EXE) \
    test-haptic$(EXE) \
    js-send$(EXE)
endif

all: $(TARGETS)

fg-haptic$(EXE): $(srcdir)/fg-haptic.c $(srcdir)/fg-network.c $(srcdir)/fg-network.h $(srcdir)/fg-protocol.c $(srcdir)/fg-protocol.h $(srcdir)/fg-haptic-devices.c $(srcdir)/fg-haptic-devices.h $(srcdir)/fg-haptic-controller.c $(srcdir)/fg-haptic-controller.h
	$(CC) -o $@ $(srcdir)/fg-haptic.c $(srcdir)/fg-network.c $(srcdir)/fg-protocol.c $(srcdir)/fg-haptic-devices.c $(srcdir)/fg-haptic-controller.c $(DEFS) $(CFLAGS) $(LIBS)

test-network$(EXE): $(srcdir)/tests/test-fg-network.c $(srcdir)/fg-network.c $(srcdir)/fg-network.h
	$(CC) -o $@ $(srcdir)/tests/test-fg-network.c $(srcdir)/fg-network.c $(DEFS) $(CFLAGS) $(LIBS)

test-protocol$(EXE): $(srcdir)/tests/test-fg-protocol.c $(srcdir)/fg-network.c $(srcdir)/fg-network.h $(srcdir)/fg-protocol.c $(srcdir)/fg-protocol.h $(srcdir)/fg-haptic-devices.c $(srcdir)/fg-haptic-devices.h
	$(CC) -o $@ $(srcdir)/tests/test-fg-protocol.c $(srcdir)/fg-network.c $(srcdir)/fg-protocol.c $(srcdir)/fg-haptic-devices.c $(DEFS) $(CFLAGS) $(LIBS)

test-haptic-devices$(EXE): $(srcdir)/tests/test-fg-haptic-devices.c $(srcdir)/fg-haptic-devices.c $(srcdir)/fg-haptic-devices.h
	$(CC) -o $@ $(srcdir)/tests/test-fg-haptic-devices.c $(srcdir)/fg-haptic-devices.c $(DEFS) $(CFLAGS) $(LIBS)

test-haptic-controller$(EXE): $(srcdir)/tests/test-fg-haptic-controller.c $(srcdir)/fg-haptic-controller.c $(srcdir)/fg-haptic-controller.h $(srcdir)/fg-haptic-devices.c $(srcdir)/fg-haptic-devices.h $(srcdir)/fg-protocol.h
	$(CC) -o $@ $(srcdir)/tests/test-fg-haptic-controller.c $(srcdir)/fg-haptic-controller.c $(srcdir)/fg-haptic-devices.c $(DEFS) $(CFLAGS) $(LIBS)

check: test-network$(EXE) test-protocol$(EXE) test-haptic-devices$(EXE) test-haptic-controller$(EXE)
	./test-network$(EXE)
	./test-protocol$(EXE)
	./test-haptic-devices$(EXE)
	./test-haptic-controller$(EXE)

test-haptic$(EXE): $(srcdir)/tools/test-haptic.c
	$(CC) -o $@ $< $(DEFS) $(CFLAGS) $(LIBS)

js-send$(EXE): $(srcdir)/tools/js-send.c
	$(CC) -o $@ $< $(DEFS) $(CFLAGS) $(LIBS)

clean:
	rm -f $(TARGETS) test-network$(EXE) test-protocol$(EXE) test-haptic-devices$(EXE) test-haptic-controller$(EXE)

distclean: clean
	rm -f Makefile
	rm -f config.status config.cache config.log
	rm -rf $(srcdir)/autom4te*

.PHONY: all check clean distclean
