# dma-buffer

`pi-dma-buffer` is a Linux kernel module for the Raspberry Pi that allocates and uses uncached memory. It reserves a fixed-size buffer of 1 MB by default, which can be modified by changing the `BUFFER_SIZE` in the source code.

Within this library only [`pwm`](../pwm/) and [`spi0`](../spi/) need it — they place DMA
control blocks and payloads in this buffer. [`i2c`](../i2c/) and [`spi1`](../spi/) run
without it: initialise them with `init_pilib(PIBASE_INIT_NONE)` and
`/dev/dma_buffer` is never opened.

Outside this library, bidirectional DShot in
[pi-dshot](https://github.com/jks0212/pi-dshot) opens the same device. The 1 MB is
split so the two never touch each other's part, whichever initialises first:

| Range | Size | User |
|---|---|---|
| `0x000000`–`0x001000` | 4 KB | spi0 |
| `0x001000`–`0x0F0000` | 956 KB | pwm |
| `0x0F0000`–`0x100000` | 64 KB | pi-dshot (bidirectional only) |

`init_pilib()` clears only the first two (`DMA_BUF_OWN_SIZE` in `pibase.h`).
Changing `BUFFER_SIZE` in the module, or the reserved 64 KB
(`DMA_BUF_RESERVED_TAIL` here, `DSHOT_DMA_BUF_BYTES` in pi-dshot), means changing both
libraries.

## Installation

1. Build the module:
 ```bash
 make
 ```

2. Insert the module into the kernel:
 ```bash
 sudo insmod dma_buffer.ko
 ```

## How to use

1. Open device:
 ```c
 int fd = open("/dev/dma_buffer", O_RDWR | O_SYNC);
 if (fd < 0) {
    perror("open error");
 }
 ```

2. Mapping on userspace:
 ```c
 void *virt_addr = mmap(NULL, BUFFER_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
 if (virt_addr == MAP_FAILED) {
    perror("mmap error");
 } else{
    printf("virt_addr = %p\n", virt_addr);
 }
 ```

3. Get physical address:
 ```c
 #define DMA_BUF_IOCTL_GET_PHYS_ADDR _IOR(0xF0, 1, uint32_t)
 
 uint32_t phys_addr;
 int ret = ioctl(fd, DMA_BUF_IOCTL_GET_PHYS_ADDR, &phys_addr);
 if (ret < 0) {
    perror("ioctl error");
 } else{
    printf("phys_addr = 0x%08x\n", phys_addr);
 }
 ```

4. Order the CPU's accesses against the DMA. Uncached is not ordered. Without
 a barrier before a start, a channel can run a control block as it was before
 the CPU's last stores to it. Without one after a channel is seen to have ended,
 the CPU can read what the channel stored as it was before. Use `dmb oshst`
 before each start and `dmb oshld` after each end on arm64, as
 `pibase_dma_wmb()` and `pibase_dma_rmb()` in [`pibase.h`](../pibase.h) do.

## Diagnostics — read_dma_buffer
```
./read_dma_buffer               # hexdump the first 256 bytes of the buffer
./read_dma_buffer -w 0x1000 64  # write a test pattern at offset 0x1000, then dump 64 bytes
./read_dma_buffer -h            # usage
```

Also prints the buffer's physical address — required when building hardware DMA
control blocks (CBs).

