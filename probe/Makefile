PROGS = dataqprobe
PKGS = gio-2.0 gio-unix-2.0
CFLAGS += -std=c11 -Wall -Wextra -Werror $(shell pkg-config --cflags $(PKGS))
LDLIBS += $(shell pkg-config --libs $(PKGS))

all: $(PROGS)

dataqprobe: main.c
	$(CC) $(CFLAGS) $(LDFLAGS) $< $(LDLIBS) -o $@

clean:
	rm -f $(PROGS) *.o