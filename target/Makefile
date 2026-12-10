CC = qcc
CFLAGS = -O2 -Wall -Wextra -I. -lsocket -lm

all: medbot_x86_64 medbot_aarch64le

medbot_x86_64: medbot_rt.c
	$(CC) -Vgcc_ntox86_64 $(CFLAGS) -o $@ $<

medbot_aarch64le: medbot_rt.c
	$(CC) -Vgcc_ntoaarch64le $(CFLAGS) -o $@ $<

clean:
	rm -f medbot_x86_64 medbot_aarch64le
