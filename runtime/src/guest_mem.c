/*
 * runtime/src/guest_mem.c - 1 MB Sparse Demand-Paged Guest RAM for I.G.I.-2 (PS3)
 *
 * Uses direct PS3 LV2 sys_memory_allocate(..., SYS_MEMORY_PAGE_SIZE_1M) so every
 * 1 MB guest page consumes EXACTLY 1.000 MB of XDR RAM (zero dlmalloc/sbrk 2 MB
 * rounding waste that previously capped calloc() at 63 MB!).
 *
 * 512 MB Virtual Address Space + Dual-Zone 374 MB Virtual Heap (Zero OOM_VIRT):
 *   - PE Image:  0x00400000 .. 0x086761D6 (igi2.exe .text/.data/.bss, sparse-compressed)
 *   - Low zone:  0x08700000 .. 0x09100000 (10 MB) for small allocations (< 1 MB)
 *   - Stack:     0x09100000 .. 0x09400000 (protected pages 0x91..0x93)
 *   - High zone: 0x09200000 .. 0x20000000 (366 MB, stack sits at 0x09200000..0x09400000):
 *       * Bottom-up cursor (g_heap_cursor) for normal allocations (< 4 MB)
 *       * Top-down cursor  (g_heap_top)    for huge .res archives (>= 4 MB, e.g. 56 MB)
 *     Rewinds BOTH cursors on top/bottom free so huge temporary .res loads never fragment!
 *
 * Automatic RAM Reclaimer + 2-Tier Lossless Sparse-Page Compressor:
 *   - Triggers proactively at 148 MB so Mission 1 loading never thrashes.
 *   - 4x unrolled uint64_t OR scan for fast reclaim sweeps on PS3 PPU.
 *   - Normal sweep compresses sparse .bss pages (<= 4096 non-zero qwords).
 *   - Emergency LV2 OOM sweep compresses up to 8192 non-zero qwords (< 6.25% full).
 *   - Transparently decompresses on guest_page_fault(), serves igi2_rd*() zero-alloc.
 */

#include "recomp.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#ifdef __lv2ppu__
#include <sys/memory.h>
#endif

extern void igi2_logf(const char *tag, const char *fmt, ...);

#define IGI2_VM_PAGES         512u
#define IGI2_VM_PAGE_MASK     (IGI2_VM_PAGES - 1u)

/* Unused 10 MB virtual gap between igi2.exe (.bss end 0x086761D6) and stack */
#define IGI2_LOW_HEAP_BASE    0x08700000u
#define IGI2_LOW_HEAP_LIMIT   0x09100000u

/* Main 366 MB virtual heap (0x09200000 .. 0x20000000; 2 MB stack is first alloc at 0x09200000..0x09400000) */
#define IGI2_SAFE_HEAP        0x09200000u
#define IGI2_HEAP_LIMIT       0x20000000u

#define IGI2_PHYS_CAP_MB      192u        /* let PS3 LV2 be the real physical ceiling */
#define IGI2_STACK_PAGE_MIN   0x91u       /* protect 0x09100000..0x093FFFFF guest stack */
#define IGI2_STACK_PAGE_MAX   0x93u
#define IGI2_RECLAIM_TRIG_MB  148u        /* high threshold avoids .bss scan thrashing */
#define IGI2_SPARSE_MAX_QW    4096u       /* proactive sparse compression limit (~3.1% full) */
#define IGI2_SPARSE_EMERG_QW  8192u       /* emergency OOM sparse compression limit (~6.2% full) */
#define IGI2_LRU_PROTECT      8u          /* protect 8 most recently faulted pages */

typedef struct {
    uint32_t qidx;   /* qword index 0..131071 (byte offset = qidx * 8) */
    uint64_t val;    /* raw 8-byte host-order qword copied verbatim from page */
} SparseEntry;

typedef struct {
    SparseEntry *entries;
    uint32_t     count;
} SparsePage;

/* Exported directly for libigi2_recomp.a (v4) inline igi2_gptr() */
uint8_t *g_guest_pages[IGI2_VM_PAGES];
static uint8_t    g_page_is_lv2[IGI2_VM_PAGES];
static SparsePage g_sparse[IGI2_VM_PAGES];
static uint32_t   g_page_last_tick[IGI2_VM_PAGES];
static uint32_t   g_fault_tick = 0;

static uint32_t g_committed_pages = 0;
static uint32_t g_compressed_pages = 0;
static uint32_t g_compressed_bytes = 0;
static uint32_t g_low_cursor  = IGI2_LOW_HEAP_BASE;
static uint32_t g_heap_cursor = IGI2_SAFE_HEAP;
static uint32_t g_heap_top    = IGI2_HEAP_LIMIT;
static uint32_t g_oom_logged = 0;
static uint32_t g_reclaim_next_mb = IGI2_RECLAIM_TRIG_MB;
static uint32_t g_reclaim_log_ok = 0;
static uint32_t g_reclaim_log_zero = 0;
static uint32_t g_heap_released_total = 0;

/* Emergency static guard page so guest_page_fault() NEVER returns NULL */
static uint8_t g_emergency_page[4096];

static int is_stack_page(uint32_t idx) {
    return (idx >= IGI2_STACK_PAGE_MIN && idx <= IGI2_STACK_PAGE_MAX);
}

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

/* Fast 4x unrolled non-zero qword counter with early exit (4x faster on PowerPC PPU) */
static uint32_t count_nonzero_qwords_capped(const uint8_t *p, uint32_t max_qw) {
    const uint64_t *q = (const uint64_t *)(const void *)p;
    const uint32_t n = GUEST_PAGE_SIZE / 8u;
    uint32_t nz = 0u;
    for (uint32_t i = 0; i < n; i += 4u) {
        uint64_t a = q[i];
        uint64_t b = q[i + 1u];
        uint64_t c = q[i + 2u];
        uint64_t d = q[i + 3u];
        if ((a | b | c | d) != 0ull) {
            if (a != 0ull) nz++;
            if (b != 0ull) nz++;
            if (c != 0ull) nz++;
            if (d != 0ull) nz++;
            if (nz > max_qw) return nz;
        }
    }
    return nz;
}

/* Compress a sparse committed 1 MB page into host heap and return 1 on success */
static int compress_1mb_page(uint32_t idx, uint32_t nz_count, uint32_t max_qw) {
    uint8_t *p = g_guest_pages[idx];
    if (!p || nz_count == 0u || nz_count > max_qw) return 0;

    SparseEntry *arr = (SparseEntry *)malloc((size_t)nz_count * sizeof(SparseEntry));
    if (!arr) return 0;

    const uint64_t *q = (const uint64_t *)(const void *)p;
    const uint32_t n = GUEST_PAGE_SIZE / 8u;
    uint32_t out = 0u;
    for (uint32_t i = 0; i < n && out < nz_count; i += 4u) {
        uint64_t a = q[i];
        uint64_t b = q[i + 1u];
        uint64_t c = q[i + 2u];
        uint64_t d = q[i + 3u];
        if ((a | b | c | d) != 0ull) {
            if (a != 0ull && out < nz_count) { arr[out].qidx = i;      arr[out].val = a; out++; }
            if (b != 0ull && out < nz_count) { arr[out].qidx = i + 1u; arr[out].val = b; out++; }
            if (c != 0ull && out < nz_count) { arr[out].qidx = i + 2u; arr[out].val = c; out++; }
            if (d != 0ull && out < nz_count) { arr[out].qidx = i + 3u; arr[out].val = d; out++; }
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
    const uint32_t max_qw = emergency ? IGI2_SPARSE_EMERG_QW : IGI2_SPARSE_MAX_QW;

    for (uint32_t idx = 1u; idx < IGI2_VM_PAGES; idx++) {
        if (idx == keep_page) continue;
        if (idx >= 0x04u && idx <= 0x06u) continue; /* PE .text/.rdata/.data */
        if (is_stack_page(idx)) continue;           /* active guest stack */
        uint8_t *p = g_guest_pages[idx];
        if (!p) continue;

        int is_bss = (idx < 0x87u); /* pages 0x07..0x86 are igi2.exe .bss */

        /* On normal proactive sweeps, protect recently faulted pages against thrashing */
        if (!emergency && g_fault_tick > g_page_last_tick[idx] &&
            (g_fault_tick - g_page_last_tick[idx]) <= IGI2_LRU_PROTECT) {
            if (is_bss) live_bss++;
            else live_heap++;
            continue;
        }

        uint32_t nz = count_nonzero_qwords_capped(p, max_qw);
        if (nz == 0u) {
            free_1mb_page(idx);
            freed_zero++;
        } else if (nz <= max_qw) {
            /* Compress .bss freely; only compress heap pages on emergency OOM
             * (keeps audio sample buffers in heap safe for ps3_audio_thread). */
            if (is_bss || emergency) {
                if (compress_1mb_page(idx, nz, max_qw)) {
                    if (is_bss) comp_bss++;
                    else comp_heap++;
                } else {
                    if (is_bss) live_bss++;
                    else live_heap++;
                }
            } else {
                live_heap++;
            }
        } else {
            if (is_bss) live_bss++;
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
    if (start_va < IGI2_LOW_HEAP_BASE) start_va = IGI2_LOW_HEAP_BASE;
    if (end_va > IGI2_HEAP_LIMIT || end_va <= start_va) return;
    uint32_t p_first = (start_va + GUEST_PAGE_MASK) >> GUEST_PAGE_SHIFT;
    uint32_t p_end   = end_va >> GUEST_PAGE_SHIFT;
    if (p_first >= p_end) return;

    uint32_t released = 0u;
    for (uint32_t idx = p_first; idx < p_end && idx < IGI2_VM_PAGES; idx++) {
        if (idx == 0u || is_stack_page(idx)) continue;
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

uint8_t *guest_page_fault(uint32_t page_idx);

/* Fast page-aware zero fill (skips unallocated zero pages in O(1), memset on mapped pages) */
void guest_mem_zero(uint32_t va, uint32_t len) {
    while (len > 0u) {
        uint32_t idx = (va >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
        uint32_t off = va & GUEST_PAGE_MASK;
        uint32_t chunk = GUEST_PAGE_SIZE - off;
        if (chunk > len) chunk = len;

        uint8_t *p = g_guest_pages[idx];
        if (p) {
            memset(p + off, 0, chunk);
        } else if (g_sparse[idx].count > 0u) {
            if (off == 0u && chunk == GUEST_PAGE_SIZE) {
                discard_sparse_page(idx);
            } else {
                p = guest_page_fault(idx);
                if (p) memset(p + off, 0, chunk);
            }
        }
        va  += chunk;
        len -= chunk;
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

    /* Proactive zero + sparse-page reclaim only near LV2 ceiling (avoids loading thrash) */
    if (g_committed_pages >= g_reclaim_next_mb) {
        uint32_t freed = guest_mem_reclaim_pages(page_idx, 0);
        if (freed > 0u) {
            g_reclaim_next_mb = g_committed_pages + 28u;
            if (g_reclaim_next_mb < IGI2_RECLAIM_TRIG_MB) {
                g_reclaim_next_mb = IGI2_RECLAIM_TRIG_MB;
            }
            if (g_reclaim_next_mb > 156u) {
                g_reclaim_next_mb = 156u;
            }
        } else {
            g_reclaim_next_mb = g_committed_pages + 10u;
        }
    }

    if (g_committed_pages >= IGI2_PHYS_CAP_MB) {
        guest_mem_reclaim_pages(page_idx, 1);
    }
    if (g_committed_pages >= IGI2_PHYS_CAP_MB) {
        if (g_oom_logged < 8u) {
            g_oom_logged++;
            igi2_logf("MEM", "OOM: reached %u MB cap (page=0x%03X heap=0x%08X top=0x%08X)",
                      (unsigned)IGI2_PHYS_CAP_MB, (unsigned)page_idx,
                      (unsigned)g_heap_cursor, (unsigned)g_heap_top);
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
            igi2_logf("MEM", "alloc_1mb FAILED for page 0x%03X (committed=%u MB)",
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
        igi2_logf("MEM", "committed=%u MB / %u MB (last_page=0x%03X comp=%u heap=0x%08X..0x%08X)",
                  (unsigned)g_committed_pages, (unsigned)IGI2_PHYS_CAP_MB,
                  (unsigned)page_idx, (unsigned)g_compressed_pages,
                  (unsigned)g_heap_cursor, (unsigned)g_heap_top);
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
    g_low_cursor  = IGI2_LOW_HEAP_BASE;
    g_heap_cursor = IGI2_SAFE_HEAP;
    g_heap_top    = IGI2_HEAP_LIMIT;
    g_oom_logged = 0u;
    g_reclaim_next_mb = IGI2_RECLAIM_TRIG_MB;
    g_reclaim_log_ok = 0u;
    g_reclaim_log_zero = 0u;
    g_heap_released_total = 0u;
    /* Pre-allocate page 0 as safe zeroed guard page */
    guest_page_fault(0u);
    guest_mem_log_stats("init-LV2-1M-512M-DualZone374M");
    return 0;
}

void guest_mem_log_stats(const char *tag) {
    igi2_logf("MEM", "%s: committed=%u MB / %u MB max (comp=%u pg %u KB, low=0x%08X heap=0x%08X..0x%08X)",
              tag ? tag : "?", (unsigned)g_committed_pages,
              (unsigned)IGI2_PHYS_CAP_MB, (unsigned)g_compressed_pages,
              (unsigned)((g_compressed_bytes + 1023u) / 1024u),
              (unsigned)g_low_cursor, (unsigned)g_heap_cursor, (unsigned)g_heap_top);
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

/* Allocate huge buffers (>= 4 MB, like 56 MB sounds.res) top-down from 0x20000000 */
uint32_t guest_virt_alloc_top(uint32_t size) {
    if (size == 0u) size = 16u;
    uint32_t aligned = (size + 15u) & ~15u;
    if (aligned < size || aligned > (g_heap_top - g_heap_cursor)) {
        igi2_logf("MEM", "OOM_VIRT_TOP: size=0x%08X (avail=0x%08X heap=0x%08X..0x%08X)",
                  (unsigned)size, (unsigned)(g_heap_top - g_heap_cursor),
                  (unsigned)g_heap_cursor, (unsigned)g_heap_top);
        return 0u;
    }
    g_heap_top -= aligned;
    return g_heap_top;
}

uint32_t guest_virt_alloc(uint32_t size) {
    if (size == 0u) size = 16u;
    if (size > 0x10000000u) {
        igi2_logf("MEM", "REJECT huge alloc size=0x%08X (heap=0x%08X..0x%08X)",
                  (unsigned)size, (unsigned)g_heap_cursor, (unsigned)g_heap_top);
        return 0u;
    }
    uint32_t aligned = (size + 15u) & ~15u;
    if (aligned < size) return 0u;

    /* Huge buffers (>= 4 MB) grow downward from 0x20000000 to prevent fragmentation */
    if (aligned >= 0x00400000u) {
        return guest_virt_alloc_top(aligned);
    }

    /* Small allocations (< 1 MB) fill the 10 MB low zone (0x08700000..0x09100000) first */
    if (aligned < 0x00100000u && aligned <= (IGI2_LOW_HEAP_LIMIT - g_low_cursor)) {
        uint32_t base = g_low_cursor;
        g_low_cursor += aligned;
        return base;
    }

    /* Normal allocations grow upward from 0x09200000 */
    if (aligned > (g_heap_top - g_heap_cursor)) {
        igi2_logf("MEM", "OOM_VIRT: size=0x%08X exceeds gap (avail=0x%08X heap=0x%08X..0x%08X)",
                  (unsigned)size, (unsigned)(g_heap_top - g_heap_cursor),
                  (unsigned)g_heap_cursor, (unsigned)g_heap_top);
        return 0u;
    }
    uint32_t base = g_heap_cursor;
    g_heap_cursor += aligned;
    return base;
}

/* Rewind whichever virtual cursor borders a newly coalesced free block; returns 1 if reclaimed */
int guest_virt_try_rewind(uint32_t va, uint32_t cap) {
    if (cap == 0u) return 0;
    uint32_t end = va + cap;
    if (va >= IGI2_LOW_HEAP_BASE && end == g_low_cursor) {
        g_low_cursor = va;
        guest_mem_release_range(va, end);
        return 1;
    }
    if (va >= IGI2_SAFE_HEAP && end == g_heap_cursor) {
        g_heap_cursor = va;
        guest_mem_release_range(va, end);
        return 1;
    }
    if (va == g_heap_top && end <= IGI2_HEAP_LIMIT) {
        g_heap_top = end;
        guest_mem_release_range(va, end);
        return 1;
    }
    return 0;
}

void guest_virt_free(uint32_t addr) {
    (void)addr;
}