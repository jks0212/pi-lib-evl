/*
 * MIT License
 *
 * Copyright (c) 2026 ksjo
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/ioctl.h>

#define DEVICE_PATH                 "/dev/dma_buffer"
#define BUFFER_SIZE                 (4096 * 256)    // 1 MB — must match driver
#define DMA_BUF_IOCTL_GET_PHYS_ADDR _IOR(0xF0, 1, uint32_t)

#define DEFAULT_DUMP_LEN    256
#define BYTES_PER_LINE      16

static void hexdump(const uint8_t *data, size_t base_offset, size_t len)
{
    for (size_t i = 0; i < len; i += BYTES_PER_LINE) {
        printf("%08zx  ", base_offset + i);

        for (int j = 0; j < BYTES_PER_LINE; j++) {
            if (i + j < len)
                printf("%02x ", data[i + j]);
            else
                printf("   ");
            if (j == 7)
                printf(" ");
        }

        printf(" |");
        for (int j = 0; j < BYTES_PER_LINE && i + j < len; j++) {
            uint8_t c = data[i + j];
            printf("%c", (c >= 0x20 && c < 0x7f) ? c : '.');
        }
        printf("|\n");
    }
}

static void usage(const char *prog)
{
    fprintf(stderr,
        "Usage: %s [options] [offset [length]]\n"
        "\n"
        "  offset   byte offset into the DMA buffer (default: 0, hex OK: 0x1000)\n"
        "  length   bytes to dump (default: %d)\n"
        "\n"
        "Options:\n"
        "  -w       write a test pattern before dumping\n"
        "  -h       show this help\n",
        prog, DEFAULT_DUMP_LEN);
}

int main(int argc, char *argv[])
{
    int write_pattern = 0;
    size_t dump_offset = 0;
    size_t dump_len = DEFAULT_DUMP_LEN;

    int opt;
    while ((opt = getopt(argc, argv, "wh")) != -1) {
        switch (opt) {
        case 'w': write_pattern = 1; break;
        case 'h': usage(argv[0]); return 0;
        default:  usage(argv[0]); return 1;
        }
    }

    if (optind < argc)
        dump_offset = strtoul(argv[optind++], NULL, 0);
    if (optind < argc)
        dump_len = strtoul(argv[optind], NULL, 0);

    if (dump_offset + dump_len > BUFFER_SIZE) {
        fprintf(stderr, "error: offset(0x%zx) + length(%zu) exceeds buffer size (0x%x)\n",
                dump_offset, dump_len, BUFFER_SIZE);
        return 1;
    }

    int fd = open(DEVICE_PATH, O_RDWR | O_SYNC);
    if (fd < 0) {
        perror("open " DEVICE_PATH);
        fprintf(stderr, "hint: sudo insmod dma_buffer.ko\n");
        return 1;
    }

    uint32_t phys_addr;
    if (ioctl(fd, DMA_BUF_IOCTL_GET_PHYS_ADDR, &phys_addr) < 0) {
        perror("ioctl DMA_BUF_IOCTL_GET_PHYS_ADDR");
        close(fd);
        return 1;
    }

    uint8_t *buf = mmap(NULL, BUFFER_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (buf == MAP_FAILED) {
        perror("mmap");
        close(fd);
        return 1;
    }

    printf("DMA buffer info:\n");
    printf("  phys addr : 0x%08x\n", phys_addr);
    printf("  virt addr : %p\n", (void *)buf);
    printf("  total size: %d bytes (0x%x)\n\n", BUFFER_SIZE, BUFFER_SIZE);

    if (write_pattern) {
        printf("Writing test pattern to [0x%zx, 0x%zx)...\n\n",
               dump_offset, dump_offset + dump_len);
        for (size_t i = 0; i < dump_len; i++)
            buf[dump_offset + i] = (uint8_t)((dump_offset + i) & 0xff);
    }

    printf("Hex dump [offset=0x%zx, length=%zu]:\n", dump_offset, dump_len);
    hexdump(buf + dump_offset, dump_offset, dump_len);

    munmap(buf, BUFFER_SIZE);
    close(fd);
    return 0;
}
