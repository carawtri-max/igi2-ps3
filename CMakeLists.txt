#include "recomp.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <malloc.h>

#ifdef __lv2ppu__
#include <sys/memory.h>
#define MEM_LOG_PATH "/dev_hdd0/game/IGI200000/USRDIR/igi2_mem.log"
#else
#define MEM_LOG_PATH "igi2_mem.log"
#endif

uint8_t *g_guest_pages[GUEST_NUM_PAGES];
uint32_t g_guest_committed_pages = 0;

static uint32_t g_heap_cursor = IGI2_HEAP_BASE;

static void mem_log(const char *msg) {
    FILE *f = fopen(MEM_LOG_PATH, "a");
    if (f) {
        fprintf(f, "%s\n", msg);
        fclose(f);
    }
    printf("[MEM] %s\n", msg);
}

int guest_mem_init(void) {
    memset(g_guest_pages, 0, sizeof(g_guest_pages));
    g_guest_committed_pages = 0;
    g_heap_cursor = IGI2_HEAP_BASE;
    guest_mem_log_stats("init");
    return 0;
}

uint8_t *guest_page_fault(uint32_t page_idx) {
    if (page_idx >= GUEST_NUM_PAGES) {
        mem_log("FATAL: Guest page index out of 256MB range!");
        abort();
    }
    if (g_guest_pages[page_idx]) {
        return g_guest_pages[page_idx];
    }
    if (g_guest_committed_pages >= GUEST_MAX_PHYS_MB) {
        char buf[160];
        snprintf(buf, sizeof(buf),
                 "WARN: Hit GUEST_MAX_PHYS_MB (%u MB) on page 0x%02X00000!",
                 GUEST_MAX_PHYS_MB, page_idx);
        mem_log(buf);
        guest_mem_log_stats("oom_limit");
    }

    uint8_t *mem = (uint8_t *)memalign(64, GUEST_PAGE_SIZE);
    if (!mem) {
        char buf[160];
        snprintf(buf, sizeof(buf),
                 "FATAL: XDR OOM allocating 1MB guest page 0x%02X00000 (committed=%u MB)",
                 page_idx, g_guest_committed_pages);
        mem_log(buf);
        guest_mem_log_stats("xdr_oom");
        abort();
    }
    memset(mem, 0, GUEST_PAGE_SIZE);
    g_guest_pages[page_idx] = mem;
    g_guest_committed_pages++;
    return mem;
}

static uint16_t read_le16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t read_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* Copies only raw PE headers & initialized section bytes into guest RAM.
 * The 127.78 MB zero-initialized .data BSS stays UNALLOCATED until touched! */
int guest_mem_load_pe(const char *exe_path) {
    FILE *f = fopen(exe_path, "rb");
    if (!f) {
        mem_log("ERROR: Could not open igi2.exe");
        return -1;
    }

    uint8_t hdr[0x1000];
    if (fread(hdr, 1, sizeof(hdr), f) < 0x400) {
        fclose(f);
        return -2;
    }

    uint32_t pe_off = read_le32(hdr + 0x3C);
    uint16_t num_sec = read_le16(hdr + pe_off + 6);
    uint16_t opt_sz  = read_le16(hdr + pe_off + 20);
    uint32_t img_base = read_le32(hdr + pe_off + 24 + 28);
    uint32_t hdr_sz   = read_le32(hdr + pe_off + 24 + 60);

    /* Copy PE headers */
    for (uint32_t i = 0; i < hdr_sz && i < sizeof(hdr); i++) {
        WR8(img_base + i, hdr[i]);
    }

    /* Copy ONLY raw initialized bytes of each section (skip zero BSS!) */
    uint32_t sec_off = pe_off + 24 + opt_sz;
    uint8_t *tmp = (uint8_t *)malloc(65536);
    if (!tmp) { fclose(f); return -3; }

    for (uint16_t s = 0; s < num_sec; s++) {
        const uint8_t *sh = hdr + sec_off + (s * 40);
        uint32_t va      = read_le32(sh + 12);
        uint32_t raw_sz  = read_le32(sh + 16);
        uint32_t raw_ptr = read_le32(sh + 20);
        if (raw_sz == 0) continue;

        fseek(f, (long)raw_ptr, SEEK_SET);
        uint32_t left = raw_sz;
        uint32_t dst_va = img_base + va;
        while (left > 0) {
            uint32_t chunk = (left > 65536u) ? 65536u : left;
            size_t got = fread(tmp, 1, chunk, f);
            if (got == 0) break;
            for (size_t i = 0; i < got; i++) {
                WR8(dst_va + (uint32_t)i, tmp[i]);
            }
            dst_va += (uint32_t)got;
            left   -= (uint32_t)got;
        }
    }

    free(tmp);
    fclose(f);
    guest_mem_log_stats("pe_loaded");
    return 0;
}

uint32_t guest_virt_alloc(uint32_t size) {
    uint32_t aligned = (size + 0xFFFu) & ~0xFFFu;
    uint32_t va = g_heap_cursor;
    g_heap_cursor += aligned;
    return va;
}

void guest_virt_free(uint32_t va) {
    (void)va; /* Phase 1 bump allocator; upgrade to free-list in Phase 2 */
}

void guest_mem_log_stats(const char *tag) {
    char buf[256];
#ifdef __lv2ppu__
    sys_memory_info_t info;
    sysMemoryGetUserMemorySize(&info);
    snprintf(buf, sizeof(buf),
             "[%s] guest_committed=%u MB | ps3_xdr_free=%u MB / total=%u MB",
             tag, g_guest_committed_pages,
             (unsigned)(info.available_user_memory >> 20),
             (unsigned)(info.total_user_memory >> 20));
#else
    snprintf(buf, sizeof(buf), "[%s] guest_committed=%u MB", tag, g_guest_committed_pages);
#endif
    mem_log(buf);
}
