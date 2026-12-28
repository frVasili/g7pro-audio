CC      ?= cc
PKG     ?= pkg-config

CFLAGS  ?= -O2 -std=c11 -Wall -Wextra
CFLAGS  += $(shell $(PKG) --cflags libusb-1.0 libpipewire-0.3)
LDLIBS  := $(shell $(PKG) --libs libusb-1.0 libpipewire-0.3) -lm -lpthread

BIN     := g7pro-audio
PREFIX  ?= $(HOME)/.local

.PHONY: all clean install-user

all: $(BIN)

$(BIN): g7pro-audio.c
	$(CC) $(CFLAGS) -o $@ $< $(LDLIBS)

clean:
	rm -f $(BIN)

# Copy the binary to ~/.local/bin (no sudo). NOT run by `make` -- run it yourself.
install-user: $(BIN)
	mkdir -p $(PREFIX)/bin
	install -m 755 $(BIN) $(PREFIX)/bin/$(BIN)
	@echo "Installed $(PREFIX)/bin/$(BIN)"
