/*
 * runtime/src/guest_mem.c - 1 MB Sparse Demand-Paged Guest RAM for I.G.I.-2 (PS3)
 *
 * Maps the 4 GB 32-bit x86 virtual address space into 4096 x 1 MB pages allocated
 * on first write (zero-page fast path on untouched reads). Prevents IGI 2's
 * 127.78 MB zero-BSS tail from exhausting PS3's 256 MB XDR RAM.
 *
 * Exports g_guest_pages[4096] and guest_page_fault() for libigi2_recomp.a (igi2_gptr).
 */

#include "recomp.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

/* Exported directly for libigi2_recomp.a inline igi2_gptr() */
uint8_t *g_guest_pages[GUEST_NUM_PAGES];
static uint32_t g_committed_pages = 0;
static uint32_t g_heap_cursor = IGI2_HEAP_BASE;

uint8_t *guest_page_fault(uint32_t page_idx) {
    if (page_idx >= GUEST_NUM_PAGES) {
        page_idx >>= GUEST_PAGE_SHIFT;
    }
    if (g_guest_pages[page_idx]) return g_guest_pages[page_idx];
    if (g_committed_pages >= GUEST_MAX_PHYS_MB) {
        printf("[IGI2-MEM] OOM: reached %u MB cap (page=0x%03X)\n",
               (unsigned)GUEST_MAX_PHYS_MB, (unsigned)page_idx);
        return g_guest_pages[0];
    }
    uint8_t *p = (uint8_t *)calloc(1u, GUEST_PAGE_SIZE);
    if (!p) {
        printf("[IGI2-MEM] calloc failed for 1 MB page 0x%03X\n", (unsigned)page_idx);
        return g_guest_pages[0];
    }
    g_guest_pages[page_idx] = p;
    g_committed_pages++;
    return p;
}

int guest_mem_init(void) {
    memset(g_guest_pages, 0, sizeof(g_guest_pages));
    g_committed_pages = 0;
    g_heap_cursor = IGI2_HEAP_BASE;
    /* Pre-allocate page 0 as safe zeroed guard page */
    guest_page_fault(0u);
    guest_mem_log_stats("init");
    return 0;
}

void guest_mem_log_stats(const char *tag) {
    printf("[IGI2-MEM] %s: committed=%u MB / %u MB max (heap=0x%08X)\n",
           tag ? tag : "?", (unsigned)g_committed_pages,
           (unsigned)GUEST_MAX_PHYS_MB, (unsigned)g_heap_cursor);
}

uint8_t igi2_rd8(uint32_t addr) {
    uint8_t *p = g_guest_pages[addr >> GUEST_PAGE_SHIFT];
    return p ? p[addr & GUEST_PAGE_MASK] : 0u;
}

uint16_t igi2_rd16(uint32_t addr) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    if (off <= GUEST_PAGE_SIZE - 2u) {
        uint8_t *p = g_guest_pages[addr >> GUEST_PAGE_SHIFT];
        if (!p) return 0u;
        return (uint16_t)p[off] | ((uint16_t)p[off + 1u] << 8);
    }
    return (uint16_t)igi2_rd8(addr) | ((uint16_t)igi2_rd8(addr + 1u) << 8);
}

uint32_t igi2_rd32(uint32_t addr) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    if (off <= GUEST_PAGE_SIZE - 4u) {
        uint8_t *p = g_guest_pages[addr >> GUEST_PAGE_SHIFT];
        if (!p) return 0u;
        return (uint32_t)p[off] |
               ((uint32_t)p[off + 1u] << 8) |
               ((uint32_t)p[off + 2u] << 16) |
               ((uint32_t)p[off + 3u] << 24);
    }
    return (uint32_t)igi2_rd8(addr) |
           ((uint32_t)igi2_rd8(addr + 1u) << 8) |
           ((uint32_t)igi2_rd8(addr + 2u) << 16) |
           ((uint32_t)igi2_rd8(addr + 3u) << 24);
}

uint64_t igi2_rd64(uint32_t addr) {
    uint64_t lo = (uint64_t)igi2_rd32(addr);
    uint64_t hi = (uint64_t)igi2_rd32(addr + 4u);
    return lo | (hi << 32);
}

void igi2_wr8(uint32_t addr, uint8_t val) {
    uint32_t idx = addr >> GUEST_PAGE_SHIFT;
    uint8_t *p = g_guest_pages[idx];
    if (!p) {
        if (val == 0u) return; /* zero write to unmapped page is a no-op */
        p = guest_page_fault(idx);
        if (!p) return;
    }
    p[addr & GUEST_PAGE_MASK] = val;
}

void igi2_wr16(uint32_t addr, uint16_t val) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    if (off <= GUEST_PAGE_SIZE - 2u) {
        uint32_t idx = addr >> GUEST_PAGE_SHIFT;
        uint8_t *p = g_guest_pages[idx];
        if (!p) {
            if (val == 0u) return;
            p = guest_page_fault(idx);
            if (!p) return;
        }
        p[off]      = (uint8_t)(val & 0xFFu);
        p[off + 1u] = (uint8_t)((val >> 8) & 0xFFu);
        return;
    }
    igi2_wr8(addr,      (uint8_t)(val & 0xFFu));
    igi2_wr8(addr + 1u, (uint8_t)((val >> 8) & 0xFFu));
}

void igi2_wr32(uint32_t addr, uint32_t val) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    if (off <= GUEST_PAGE_SIZE - 4u) {
        uint32_t idx = addr >> GUEST_PAGE_SHIFT;
        uint8_t *p = g_guest_pages[idx];
        if (!p) {
            if (val == 0u) return;
            p = guest_page_fault(idx);
            if (!p) return;
        }
        p[off]      = (uint8_t)(val & 0xFFu);
        p[off + 1u] = (uint8_t)((val >> 8) & 0xFFu);
        p[off + 2u] = (uint8_t)((val >> 16) & 0xFFu);
        p[off + 3u] = (uint8_t)((val >> 24) & 0xFFu);
        return;
    }
    igi2_wr8(addr,      (uint8_t)(val & 0xFFu));
    igi2_wr8(addr + 1u, (uint8_t)((val >> 8) & 0xFFu));
    igi2_wr8(addr + 2u, (uint8_t)((val >> 16) & 0xFFu));
    igi2_wr8(addr + 3u, (uint8_t)((val >> 24) & 0xFFu));
}

void igi2_wr64(uint32_t addr, uint64_t val) {
    igi2_wr32(addr,      (uint32_t)(val & 0xFFFFFFFFu));
    igi2_wr32(addr + 4u, (uint32_t)(val >> 32));
}

uint32_t guest_virt_alloc(uint32_t size) {
    if (size == 0u) size = 16u;
    uint32_t aligned = (size + 15u) & ~15u;
    uint32_t base = g_heap_cursor;
    g_heap_cursor += aligned;
    return base;
}

void guest_virt_free(uint32_t addr) {
    (void)addr;
}
