CC ?= gcc
CFLAGS ?= -O2 -Wall
LDLIBS = -lasound -lcodec2

all: c2streamer c2receiver

c2streamer: c2streamer.c
	$(CC) $(CFLAGS) -o $@ $< $(LDLIBS)

c2receiver: c2receiver.c
	$(CC) $(CFLAGS) -o $@ $< $(LDLIBS)

clean:
	rm -f c2streamer c2receiver
