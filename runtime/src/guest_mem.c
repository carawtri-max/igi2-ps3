/*
 * runtime/src/guest_mem.c - 1 MB Sparse Demand-Paged Guest RAM for I.G.I.-2 (PS3)
 *
 * Uses direct PS3 LV2 sys_memory_allocate(..., SYS_MEMORY_PAGE_SIZE_1M) so every
 * 1 MB guest page consumes EXACTLY 1.000 MB of XDR RAM (zero dlmalloc/sbrk 2 MB
 * rounding waste that previously capped calloc() at 63 MB!).
 *
 * Automatic RAM Reclaimer (Mission 1+ XDR Rescue):
 *   - igi2.exe zero-fills ~112 MB of static .bss (pages 0x07..0x76) at startup,
 *     committing physical LV2 pages that remain 100% all-zero during gameplay.
 *   - guest_mem_reclaim_zero_pages() scans committed pages and returns any
 *     100%-zero 1 MB page back to PS3 LV2 via sys_memory_free() (100% lossless;
 *     re-faults cleanly on any future write/read).
 *   - guest_mem_release_range() unmaps full aligned 1 MB pages inside coalesced
 *     freed heap blocks (called from win32_stubs.c igi2_heap_free()).
 *
 * Matches recomp_cache/include/recomp.h ABI exactly:
 *   - 256 x 1 MB pages (0x00000000 .. 0x0FFFFFFF), index = (addr >> 20) & 255
 *   - Heap/stack starts at 0x09000000 (pages 144..255), cleanly above igi2.exe
 *     (0x00400000 .. 0x086761D6) with zero wrap-around aliasing.
 *   - Exports g_guest_pages[256] and guest_page_fault() for libigi2_recomp.a.
 */

#include "recomp.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#ifdef __lv2ppu__
#include <sys/memory.h>
#endif

extern void igi2_logf(const char *tag, const char *fmt, ...);

#define IGI2_VM_PAGES      256u
#define IGI2_VM_PAGE_MASK  (IGI2_VM_PAGES - 1u)
#define IGI2_SAFE_HEAP     0x09000000u /* pages 144..255: 112 MB clean virtual space */
#define IGI2_HEAP_LIMIT    0x0FF00000u /* hard ceiling below 256 MB wrap-around */
#define IGI2_PHYS_CAP_MB   192u        /* let PS3 LV2 be the real physical ceiling */
#define IGI2_STACK_PAGE    0x91u       /* 1 MB guest stack (0x09100000..0x091FFFFF) */

/* Exported directly for libigi2_recomp.a inline igi2_gptr() */
uint8_t *g_guest_pages[IGI2_VM_PAGES];
static uint8_t  g_page_is_lv2[IGI2_VM_PAGES];
static uint32_t g_committed_pages = 0;
static uint32_t g_heap_cursor = IGI2_SAFE_HEAP;
static uint32_t g_oom_logged = 0;
static uint32_t g_reclaim_next_mb = 152u;
static uint32_t g_sample_logged = 0;
static uint32_t g_heap_released_total = 0;

/* Emergency static guard page so guest_page_fault() NEVER returns NULL */
static uint8_t g_emergency_page[4096];

static uint8_t *alloc_1mb_zero_page(uint8_t *out_is_lv2) {
#ifdef __lv2ppu__
    sys_mem_addr_t addr = 0;
    if (sys_memory_allocate(GUEST_PAGE_SIZE, SYS_MEMORY_PAGE_SIZE_1M, &addr) == 0 && addr != 0) {
        uint8_t *p = (uint8_t *)(uintptr_t)addr;
        memset(p, 0, GUEST_PAGE_SIZE);
        if (out_is_lv2) *out_is_lv2 = 1u;
        return p;
    }
#endif
    if (out_is_lv2) *out_is_lv2 = 0u;
    return (uint8_t *)calloc(1u, GUEST_PAGE_SIZE);
}

static void free_1mb_page(uint32_t idx) {
    uint8_t *p = g_guest_pages[idx];
    if (!p) return;
    g_guest_pages[idx] = NULL;
    if (g_committed_pages > 0u) g_committed_pages--;
#ifdef __lv2ppu__
    if (g_page_is_lv2[idx]) {
        g_page_is_lv2[idx] = 0u;
        sys_memory_free((sys_mem_addr_t)(uintptr_t)p);
        return;
    }
#endif
    g_page_is_lv2[idx] = 0u;
    free(p);
}

static int page_is_all_zero(const uint8_t *p) {
    const uint64_t *q = (const uint64_t *)(const void *)p;
    const uint32_t n = GUEST_PAGE_SIZE / 8u;
    for (uint32_t i = 0; i < n; i++) {
        if (q[i] != 0ull) return 0;
    }
    return 1;
}

uint32_t guest_mem_reclaim_zero_pages(uint32_t keep_page) {
    uint32_t freed_bss = 0, freed_heap = 0;
    uint32_t bss_nz = 0, heap_nz = 0;

    for (uint32_t idx = 1u; idx < IGI2_VM_PAGES; idx++) {
        if (idx == keep_page) continue;
        if (idx >= 0x04u && idx <= 0x06u) continue; /* PE .text/.rdata/.data */
        if (idx == IGI2_STACK_PAGE) continue;       /* active guest stack */
        uint8_t *p = g_guest_pages[idx];
        if (!p) continue;
        if (page_is_all_zero(p)) {
            free_1mb_page(idx);
            if (idx < 0x90u) freed_bss++;
            else freed_heap++;
        } else {
            if (idx < 0x90u) bss_nz++;
            else heap_nz++;
        }
    }

    uint32_t freed_tot = freed_bss + freed_heap;
    igi2_logf("MEM", "RECLAIM: freed=%u MB (bss=%u heap=%u) | live=%u MB (bss_nz=%u heap_nz=%u heap_rel=%u)",
              (unsigned)freed_tot, (unsigned)freed_bss, (unsigned)freed_heap,
              (unsigned)g_committed_pages, (unsigned)bss_nz, (unsigned)heap_nz,
              (unsigned)g_heap_released_total);

    /* If .bss pages are non-zero, log a compact sample once so we know what's inside */
    if (freed_tot == 0u && bss_nz > 0u && g_sample_logged < 2u) {
        g_sample_logged++;
        uint32_t shown = 0;
        for (uint32_t idx = 0x07u; idx < 0x90u && shown < 6u; idx++) {
            const uint8_t *p = g_guest_pages[idx];
            if (!p) continue;
            const uint64_t *q = (const uint64_t *)(const void *)p;
            uint32_t nz_qw = 0, first_off = 0;
            uint64_t first_val = 0;
            for (uint32_t i = 0; i < GUEST_PAGE_SIZE / 8u; i++) {
                if (q[i] != 0ull) {
                    if (nz_qw == 0u) { first_off = i * 8u; first_val = q[i]; }
                    nz_qw++;
                }
            }
            if (nz_qw > 0u) {
                igi2_logf("MEM", "BSS_SAMPLE: p=0x%02X nz_qw=%u/131072 off=0x%05X val=0x%08X%08X",
                          (unsigned)idx, (unsigned)nz_qw, (unsigned)first_off,
                          (unsigned)(first_val >> 32), (unsigned)(first_val & 0xFFFFFFFFu));
                shown++;
            }
        }
    }
    return freed_tot;
}

/* Unmap any complete aligned 1 MB heap pages covered by a freed [start_va, end_va) range. */
void guest_mem_release_range(uint32_t start_va, uint32_t end_va) {
    if (start_va < IGI2_SAFE_HEAP) start_va = IGI2_SAFE_HEAP;
    if (end_va > IGI2_HEAP_LIMIT || end_va <= start_va) return;
    uint32_t p_first = (start_va + GUEST_PAGE_MASK) >> GUEST_PAGE_SHIFT;
    uint32_t p_end   = end_va >> GUEST_PAGE_SHIFT;
    if (p_first >= p_end) return;

    uint32_t released = 0;
    for (uint32_t idx = p_first; idx < p_end && idx < IGI2_VM_PAGES; idx++) {
        if (idx == 0u || idx == IGI2_STACK_PAGE) continue;
        if (g_guest_pages[idx]) {
            free_1mb_page(idx);
            released++;
            g_heap_released_total++;
        }
    }
    if (released >= 2u) {
        igi2_logf("MEM", "HEAP_UNMAP: freed=%u MB (0x%08X..0x%08X) live=%u MB",
                  (unsigned)released, (unsigned)(p_first << GUEST_PAGE_SHIFT),
                  (unsigned)(p_end << GUEST_PAGE_SHIFT), (unsigned)g_committed_pages);
    }
}

static uint8_t *get_guard_page(void) {
    if (g_guest_pages[0]) return g_guest_pages[0];
    uint8_t is_lv2 = 0;
    uint8_t *p = alloc_1mb_zero_page(&is_lv2);
    if (p) {
        g_guest_pages[0] = p;
        g_page_is_lv2[0] = is_lv2;
        g_committed_pages++;
        return p;
    }
    return g_emergency_page;
}

uint8_t *guest_page_fault(uint32_t page_idx) {
    page_idx &= IGI2_VM_PAGE_MASK;
    if (g_guest_pages[page_idx]) return g_guest_pages[page_idx];

    /* Proactive zero-page reclaim before hitting PS3 LV2 physical ceiling */
    if (g_committed_pages >= g_reclaim_next_mb) {
        uint32_t freed = guest_mem_reclaim_zero_pages(page_idx);
        if (freed > 0u) {
            g_reclaim_next_mb = g_committed_pages + 16u;
            if (g_reclaim_next_mb < 152u) g_reclaim_next_mb = 152u;
        } else {
            g_reclaim_next_mb = g_committed_pages + 8u;
        }
    }

    if (g_committed_pages >= IGI2_PHYS_CAP_MB) {
        guest_mem_reclaim_zero_pages(page_idx);
    }
    if (g_committed_pages >= IGI2_PHYS_CAP_MB) {
        if (g_oom_logged < 8u) {
            g_oom_logged++;
            igi2_logf("MEM", "OOM: reached %u MB cap (page=0x%02X heap=0x%08X)",
                      (unsigned)IGI2_PHYS_CAP_MB, (unsigned)page_idx,
                      (unsigned)g_heap_cursor);
        }
        return get_guard_page();
    }

    uint8_t is_lv2 = 0;
    uint8_t *p = alloc_1mb_zero_page(&is_lv2);
    if (!p) {
        /* Last-chance emergency reclaim on actual LV2 OOM */
        if (guest_mem_reclaim_zero_pages(page_idx) > 0u) {
            p = alloc_1mb_zero_page(&is_lv2);
        }
    }
    if (!p) {
        if (g_oom_logged < 8u) {
            g_oom_logged++;
            igi2_logf("MEM", "alloc_1mb FAILED for page 0x%02X (committed=%u MB)",
                      (unsigned)page_idx, (unsigned)g_committed_pages);
        }
        return get_guard_page();
    }

    g_guest_pages[page_idx] = p;
    g_page_is_lv2[page_idx] = is_lv2;
    g_committed_pages++;
    if ((g_committed_pages & 15u) == 0u) {
        igi2_logf("MEM", "committed=%u MB / %u MB (last_page=0x%02X heap=0x%08X)",
                  (unsigned)g_committed_pages, (unsigned)IGI2_PHYS_CAP_MB,
                  (unsigned)page_idx, (unsigned)g_heap_cursor);
    }
    return p;
}

int guest_mem_init(void) {
    memset(g_guest_pages, 0, sizeof(g_guest_pages));
    memset(g_page_is_lv2, 0, sizeof(g_page_is_lv2));
    g_committed_pages = 0;
    g_heap_cursor = IGI2_SAFE_HEAP;
    g_oom_logged = 0;
    g_reclaim_next_mb = 152u;
    g_sample_logged = 0;
    g_heap_released_total = 0;
    /* Pre-allocate page 0 as safe zeroed guard page */
    guest_page_fault(0u);
    guest_mem_log_stats("init-LV2-1M");
    return 0;
}

void guest_mem_log_stats(const char *tag) {
    igi2_logf("MEM", "%s: committed=%u MB / %u MB max (heap=0x%08X)",
              tag ? tag : "?", (unsigned)g_committed_pages,
              (unsigned)IGI2_PHYS_CAP_MB, (unsigned)g_heap_cursor);
}

uint8_t igi2_rd8(uint32_t addr) {
    uint8_t *p = g_guest_pages[(addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK];
    return p ? p[addr & GUEST_PAGE_MASK] : 0u;
}

uint16_t igi2_rd16(uint32_t addr) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    if (off <= GUEST_PAGE_SIZE - 2u) {
        uint8_t *p = g_guest_pages[(addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK];
        if (!p) return 0u;
        return (uint16_t)p[off] | ((uint16_t)p[off + 1u] << 8);
    }
    return (uint16_t)igi2_rd8(addr) | ((uint16_t)igi2_rd8(addr + 1u) << 8);
}

uint32_t igi2_rd32(uint32_t addr) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    if (off <= GUEST_PAGE_SIZE - 4u) {
        uint8_t *p = g_guest_pages[(addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK];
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
    uint32_t idx = (addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
    uint8_t *p = g_guest_pages[idx];
    if (!p) {
        if (val == 0u) return;
        p = guest_page_fault(idx);
        if (!p) return;
    }
    p[addr & GUEST_PAGE_MASK] = val;
}

void igi2_wr16(uint32_t addr, uint16_t val) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    if (off <= GUEST_PAGE_SIZE - 2u) {
        uint32_t idx = (addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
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
        uint32_t idx = (addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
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
    if (size > 0x07000000u) {
        igi2_logf("MEM", "REJECT huge alloc size=0x%08X (heap=0x%08X)",
                  (unsigned)size, (unsigned)g_heap_cursor);
        return 0u;
    }
    uint32_t aligned = (size + 15u) & ~15u;
    if (aligned < size || aligned > (IGI2_HEAP_LIMIT - g_heap_cursor)) {
        igi2_logf("MEM", "OOM_VIRT: size=0x%08X exceeds ceiling (heap=0x%08X)",
                  (unsigned)size, (unsigned)g_heap_cursor);
        return 0u;
    }
    uint32_t base = g_heap_cursor;
    g_heap_cursor += aligned;
    return base;
}

void guest_virt_free(uint32_t addr) {
    (void)addr;
}