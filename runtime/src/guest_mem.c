/*
 * runtime/src/guest_mem.c - 1 MB Sparse Demand-Paged Guest RAM for I.G.I.-2 (PS3)
 *
 * Uses direct PS3 LV2 sys_memory_allocate(..., SYS_MEMORY_PAGE_SIZE_1M) so every
 * 1 MB guest page consumes EXACTLY 1.000 MB of XDR RAM (zero dlmalloc/sbrk 2 MB
 * rounding waste that previously capped calloc() at 63 MB!).
 *
 * Automatic RAM Reclaimer + Lossless Sparse-Page Compressor (Mission 1+ XDR Rescue):
 *   - igi2.exe initializes ~112 MB of static .bss (pages 0x07..0x76) where each
 *     1 MB page holds only 5..16 non-zero uint64_t qwords (99.99% zeros!).
 *   - guest_mem_reclaim_pages() scans committed pages and:
 *       1) Frees 100%-zero 1 MB pages directly back to PS3 LV2 via sys_memory_free().
 *       2) Compresses sparse pages (<= 4096 non-zero qwords = <= 32 KB out of 1 MB)
 *          into a compact sorted (qidx, val) array in host heap (~256 B per page)
 *          and frees the 1 MB LV2 page back to PS3 XDR RAM (100% lossless!).
 *       3) Transparently decompresses on guest_page_fault() (for libigi2_recomp.a)
 *          and serves shim igi2_rd8/16/32() directly from the compressed store
 *          without even re-allocating the 1 MB page!
 *   - guest_mem_release_range() unmaps full aligned 1 MB pages (and discards any
 *     compressed state) inside coalesced freed heap blocks (from win32_stubs.c).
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

#define IGI2_VM_PAGES         256u
#define IGI2_VM_PAGE_MASK     (IGI2_VM_PAGES - 1u)
#define IGI2_SAFE_HEAP        0x09000000u /* pages 144..255: 112 MB clean virtual space */
#define IGI2_HEAP_LIMIT       0x0FF00000u /* hard ceiling below 256 MB wrap-around */
#define IGI2_PHYS_CAP_MB      192u        /* let PS3 LV2 be the real physical ceiling */
#define IGI2_STACK_PAGE       0x91u       /* 1 MB guest stack (0x09100000..0x091FFFFF) */
#define IGI2_RECLAIM_TRIG_MB  112u        /* proactive reclaim threshold (keeps >=55 MB XDR free) */
#define IGI2_SPARSE_MAX_QW    4096u       /* compress pages with <= 4096 non-zero qwords (<= 32 KB) */
#define IGI2_LRU_PROTECT      8u          /* protect 8 most recently faulted pages on normal sweeps */

typedef struct {
    uint32_t qidx;   /* qword index 0..131071 (byte offset = qidx * 8) */
    uint64_t val;    /* raw 8-byte host-order qword copied verbatim from page */
} SparseEntry;

typedef struct {
    SparseEntry *entries;
    uint32_t     count;
} SparsePage;

/* Exported directly for libigi2_recomp.a inline igi2_gptr() */
uint8_t *g_guest_pages[IGI2_VM_PAGES];
static uint8_t    g_page_is_lv2[IGI2_VM_PAGES];
static SparsePage g_sparse[IGI2_VM_PAGES];
static uint32_t   g_page_last_tick[IGI2_VM_PAGES];
static uint32_t   g_fault_tick = 0;

static uint32_t g_committed_pages = 0;
static uint32_t g_compressed_pages = 0;
static uint32_t g_compressed_bytes = 0;
static uint32_t g_heap_cursor = IGI2_SAFE_HEAP;
static uint32_t g_oom_logged = 0;
static uint32_t g_reclaim_next_mb = IGI2_RECLAIM_TRIG_MB;
static uint32_t g_reclaim_log_ok = 0;
static uint32_t g_reclaim_log_zero = 0;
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

static void discard_sparse_page(uint32_t idx) {
    if (g_sparse[idx].entries) {
        uint32_t bytes = g_sparse[idx].count * (uint32_t)sizeof(SparseEntry);
        if (g_compressed_bytes >= bytes) g_compressed_bytes -= bytes;
        else g_compressed_bytes = 0u;
        if (g_compressed_pages > 0u) g_compressed_pages--;
        free(g_sparse[idx].entries);
        g_sparse[idx].entries = NULL;
        g_sparse[idx].count = 0u;
    }
}

/* Count non-zero qwords up to (IGI2_SPARSE_MAX_QW + 1) with early exit */
static uint32_t count_nonzero_qwords_capped(const uint8_t *p) {
    const uint64_t *q = (const uint64_t *)(const void *)p;
    const uint32_t n = GUEST_PAGE_SIZE / 8u;
    uint32_t nz = 0u;
    for (uint32_t i = 0; i < n; i++) {
        if (q[i] != 0ull) {
            nz++;
            if (nz > IGI2_SPARSE_MAX_QW) return nz;
        }
    }
    return nz;
}

/* Compress a sparse committed 1 MB page into host heap and return 1 on success */
static int compress_1mb_page(uint32_t idx, uint32_t nz_count) {
    uint8_t *p = g_guest_pages[idx];
    if (!p || nz_count == 0u || nz_count > IGI2_SPARSE_MAX_QW) return 0;

    SparseEntry *arr = (SparseEntry *)malloc((size_t)nz_count * sizeof(SparseEntry));
    if (!arr) return 0;

    const uint64_t *q = (const uint64_t *)(const void *)p;
    const uint32_t n = GUEST_PAGE_SIZE / 8u;
    uint32_t out = 0u;
    for (uint32_t i = 0; i < n && out < nz_count; i++) {
        if (q[i] != 0ull) {
            arr[out].qidx = i;
            arr[out].val  = q[i];
            out++;
        }
    }

    discard_sparse_page(idx);
    g_sparse[idx].entries = arr;
    g_sparse[idx].count   = out;
    g_compressed_pages++;
    g_compressed_bytes += out * (uint32_t)sizeof(SparseEntry);

    free_1mb_page(idx);
    return 1;
}

/* Restore a compressed page into a freshly allocated zeroed 1 MB buffer */
static void restore_sparse_into(uint32_t idx, uint8_t *p) {
    if (!g_sparse[idx].entries || g_sparse[idx].count == 0u) return;
    uint64_t *q = (uint64_t *)(void *)p;
    const SparseEntry *arr = g_sparse[idx].entries;
    const uint32_t cnt = g_sparse[idx].count;
    for (uint32_t i = 0; i < cnt; i++) {
        q[arr[i].qidx] = arr[i].val;
    }
    discard_sparse_page(idx);
}

/* Endian-agnostic read of a single byte from a compressed page (zero allocation) */
static uint8_t sparse_read_byte(uint32_t idx, uint32_t off) {
    const SparseEntry *arr = g_sparse[idx].entries;
    uint32_t cnt = g_sparse[idx].count;
    if (!arr || cnt == 0u) return 0u;

    uint32_t target = off >> 3;
    uint32_t lo = 0u, hi = cnt;
    while (lo < hi) {
        uint32_t mid = lo + ((hi - lo) >> 1);
        if (arr[mid].qidx < target) lo = mid + 1u;
        else hi = mid;
    }
    if (lo < cnt && arr[lo].qidx == target) {
        uint8_t bytes[8];
        memcpy(bytes, &arr[lo].val, 8u);
        return bytes[off & 7u];
    }
    return 0u;
}

static uint32_t guest_mem_reclaim_pages(uint32_t keep_page, int emergency) {
    uint32_t freed_zero = 0u;
    uint32_t comp_bss   = 0u;
    uint32_t comp_heap  = 0u;
    uint32_t live_bss   = 0u;
    uint32_t live_heap  = 0u;

    for (uint32_t idx = 1u; idx < IGI2_VM_PAGES; idx++) {
        if (idx == keep_page) continue;
        if (idx >= 0x04u && idx <= 0x06u) continue; /* PE .text/.rdata/.data */
        if (idx == IGI2_STACK_PAGE) continue;       /* active guest stack */
        uint8_t *p = g_guest_pages[idx];
        if (!p) continue;

        /* On normal proactive sweeps, protect recently faulted pages against thrashing */
        if (!emergency && g_fault_tick > g_page_last_tick[idx] &&
            (g_fault_tick - g_page_last_tick[idx]) <= IGI2_LRU_PROTECT) {
            if (idx < 0x90u) live_bss++;
            else live_heap++;
            continue;
        }

        uint32_t nz = count_nonzero_qwords_capped(p);
        if (nz == 0u) {
            free_1mb_page(idx);
            freed_zero++;
        } else if (nz <= IGI2_SPARSE_MAX_QW) {
            /* Compress .bss freely; only compress heap pages on emergency OOM
             * (keeps audio sample buffers in heap safe for ps3_audio_thread). */
            if (idx < 0x90u || emergency) {
                if (compress_1mb_page(idx, nz)) {
                    if (idx < 0x90u) comp_bss++;
                    else comp_heap++;
                } else {
                    if (idx < 0x90u) live_bss++;
                    else live_heap++;
                }
            } else {
                live_heap++;
            }
        } else {
            if (idx < 0x90u) live_bss++;
            else live_heap++;
        }
    }

    uint32_t freed_tot = freed_zero + comp_bss + comp_heap;
    if ((freed_tot > 0u && g_reclaim_log_ok < 32u) ||
        (freed_tot == 0u && g_reclaim_log_zero < 4u)) {
        if (freed_tot > 0u) g_reclaim_log_ok++;
        else g_reclaim_log_zero++;
        igi2_logf("MEM",
                  "RECLAIM(%s): freed=%u MB (zero=%u comp_bss=%u comp_heap=%u) | live=%u MB | comp=%u pg (%u KB) | dense(bss=%u heap=%u)",
                  emergency ? "EMERG" : "PROACT",
                  (unsigned)freed_tot, (unsigned)freed_zero,
                  (unsigned)comp_bss, (unsigned)comp_heap,
                  (unsigned)g_committed_pages,
                  (unsigned)g_compressed_pages,
                  (unsigned)((g_compressed_bytes + 1023u) / 1024u),
                  (unsigned)live_bss, (unsigned)live_heap);
    }
    return freed_tot;
}

/* Public entry point kept compatible with existing callers */
uint32_t guest_mem_reclaim_zero_pages(uint32_t keep_page) {
    return guest_mem_reclaim_pages(keep_page, 0);
}

/* Unmap any complete aligned 1 MB heap pages covered by a freed [start_va, end_va) range. */
void guest_mem_release_range(uint32_t start_va, uint32_t end_va) {
    if (start_va < IGI2_SAFE_HEAP) start_va = IGI2_SAFE_HEAP;
    if (end_va > IGI2_HEAP_LIMIT || end_va <= start_va) return;
    uint32_t p_first = (start_va + GUEST_PAGE_MASK) >> GUEST_PAGE_SHIFT;
    uint32_t p_end   = end_va >> GUEST_PAGE_SHIFT;
    if (p_first >= p_end) return;

    uint32_t released = 0u;
    for (uint32_t idx = p_first; idx < p_end && idx < IGI2_VM_PAGES; idx++) {
        if (idx == 0u || idx == IGI2_STACK_PAGE) continue;
        discard_sparse_page(idx);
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
    uint8_t is_lv2 = 0u;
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

    g_fault_tick++;
    g_page_last_tick[page_idx] = g_fault_tick;

    /* Proactive zero + sparse-page reclaim before hitting PS3 LV2 physical ceiling */
    if (g_committed_pages >= g_reclaim_next_mb) {
        uint32_t freed = guest_mem_reclaim_pages(page_idx, 0);
        if (freed > 0u) {
            g_reclaim_next_mb = g_committed_pages + 24u;
            if (g_reclaim_next_mb < IGI2_RECLAIM_TRIG_MB) {
                g_reclaim_next_mb = IGI2_RECLAIM_TRIG_MB;
            }
        } else {
            g_reclaim_next_mb = g_committed_pages + 8u;
        }
    }

    if (g_committed_pages >= IGI2_PHYS_CAP_MB) {
        guest_mem_reclaim_pages(page_idx, 1);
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

    uint8_t is_lv2 = 0u;
    uint8_t *p = alloc_1mb_zero_page(&is_lv2);
    if (!p) {
        /* Last-chance emergency reclaim on actual LV2 OOM */
        if (guest_mem_reclaim_pages(page_idx, 1) > 0u) {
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

    /* Transparently restore compressed sparse data if this page was previously compressed */
    if (g_sparse[page_idx].count > 0u) {
        restore_sparse_into(page_idx, p);
    }

    g_guest_pages[page_idx] = p;
    g_page_is_lv2[page_idx] = is_lv2;
    g_committed_pages++;
    if ((g_committed_pages & 15u) == 0u) {
        igi2_logf("MEM", "committed=%u MB / %u MB (last_page=0x%02X comp=%u heap=0x%08X)",
                  (unsigned)g_committed_pages, (unsigned)IGI2_PHYS_CAP_MB,
                  (unsigned)page_idx, (unsigned)g_compressed_pages,
                  (unsigned)g_heap_cursor);
    }
    return p;
}

int guest_mem_init(void) {
    memset(g_guest_pages, 0, sizeof(g_guest_pages));
    memset(g_page_is_lv2, 0, sizeof(g_page_is_lv2));
    memset(g_sparse, 0, sizeof(g_sparse));
    memset(g_page_last_tick, 0, sizeof(g_page_last_tick));
    g_fault_tick = 0u;
    g_committed_pages = 0u;
    g_compressed_pages = 0u;
    g_compressed_bytes = 0u;
    g_heap_cursor = IGI2_SAFE_HEAP;
    g_oom_logged = 0u;
    g_reclaim_next_mb = IGI2_RECLAIM_TRIG_MB;
    g_reclaim_log_ok = 0u;
    g_reclaim_log_zero = 0u;
    g_heap_released_total = 0u;
    /* Pre-allocate page 0 as safe zeroed guard page */
    guest_page_fault(0u);
    guest_mem_log_stats("init-LV2-1M-SparseComp");
    return 0;
}

void guest_mem_log_stats(const char *tag) {
    igi2_logf("MEM", "%s: committed=%u MB / %u MB max (comp=%u pg %u KB, heap=0x%08X)",
              tag ? tag : "?", (unsigned)g_committed_pages,
              (unsigned)IGI2_PHYS_CAP_MB, (unsigned)g_compressed_pages,
              (unsigned)((g_compressed_bytes + 1023u) / 1024u),
              (unsigned)g_heap_cursor);
}

uint8_t igi2_rd8(uint32_t addr) {
    uint32_t idx = (addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
    uint8_t *p = g_guest_pages[idx];
    if (p) return p[addr & GUEST_PAGE_MASK];
    if (g_sparse[idx].count > 0u) return sparse_read_byte(idx, addr & GUEST_PAGE_MASK);
    return 0u;
}

uint16_t igi2_rd16(uint32_t addr) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    if (off <= GUEST_PAGE_SIZE - 2u) {
        uint32_t idx = (addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
        uint8_t *p = g_guest_pages[idx];
        if (p) {
            return (uint16_t)p[off] | ((uint16_t)p[off + 1u] << 8);
        }
        if (g_sparse[idx].count == 0u) return 0u;
    }
    return (uint16_t)igi2_rd8(addr) | ((uint16_t)igi2_rd8(addr + 1u) << 8);
}

uint32_t igi2_rd32(uint32_t addr) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    if (off <= GUEST_PAGE_SIZE - 4u) {
        uint32_t idx = (addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
        uint8_t *p = g_guest_pages[idx];
        if (p) {
            return (uint32_t)p[off] |
                   ((uint32_t)p[off + 1u] << 8) |
                   ((uint32_t)p[off + 2u] << 16) |
                   ((uint32_t)p[off + 3u] << 24);
        }
        if (g_sparse[idx].count == 0u) return 0u;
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
        if (val == 0u && g_sparse[idx].count == 0u) return;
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
            if (val == 0u && g_sparse[idx].count == 0u) return;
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
            if (val == 0u && g_sparse[idx].count == 0u) return;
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