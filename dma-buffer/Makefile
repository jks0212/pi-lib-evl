obj-m += dma_buffer.o

KDIR := /lib/modules/$(shell uname -r)/build
PWD  := $(shell pwd)

all: modules userspace

modules:
	$(MAKE) -C $(KDIR) M=$(PWD) modules

userspace: read_dma_buffer

read_dma_buffer: read_dma_buffer.c
	gcc -Wall -O2 -o $@ $<

clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean
	rm -f read_dma_buffer
