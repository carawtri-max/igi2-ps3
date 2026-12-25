/*
 * runtime/src/guest_mem.c - 1 MB Sparse Demand-Paged Guest RAM + LRU HDD Swap for I.G.I.-2 (PS3)
 *
 * Uses direct PS3 LV2 sys_memory_allocate(..., SYS_MEMORY_PAGE_SIZE_1M) so every
 * 1 MB guest page consumes EXACTLY 1.000 MB of XDR RAM.
 *
 * 512 MB Virtual Address Space + Dual-Zone 374 MB Virtual Heap + LRU 1 MB HDD Swap:
 *   - PE Image:  0x00400000 .. 0x086761D6 (igi2.exe .text/.data/.bss, sparse-compressed)
 *   - Low zone:  0x08700000 .. 0x09100000 (10 MB) for small allocations (< 1 MB)
 *   - Stack:     0x09100000 .. 0x09400000 (protected pages 0x91..0x93, never evicted)
 *   - High zone: 0x09200000 .. 0x20000000 (366 MB):
 *       * Bottom-up cursor (g_heap_cursor) for normal allocations (< 4 MB)
 *       * Top-down cursor  (g_heap_top)    for huge .res archives (>= 4 MB, e.g. 56 MB)
 *
 * PS3 GameOS Physical XDR Ceiling (~167 MB) Bypass via Compact LRU 1 MB HDD Swap:
 *   - Below 156 MB: zero HDD I/O (100% XDR RAM + lossless .bss sparse compressor).
 *   - At >= 156 MB (or on real LV2 OOM): evicts the coldest non-stack, non-pinned 1 MB
 *     page to a compact slot in /dev_hdd0/game/IGI200000/USRDIR/igi2_swap.bin and frees
 *     its 1 MB LV2 page, leaving >= 11 MB XDR headroom for RSX/audio/libc.
 *   - Transparently swaps pages back in on guest_page_fault() or igi2_rd*() / igi2_wr*().
 *   - Active audio sample pages are pinned via guest_mem_pin_range() and read lock-free
 *     by ps3_audio_thread via guest_mem_audio_rd8/16().
 */

#include "recomp.h"
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <stdio.h>

#ifdef __lv2ppu__
#include <sys/memory.h>
#include <rsx/rsx.h>
#include <sysutil/sysutil.h>
#endif

extern void igi2_logf(const char *tag, const char *fmt, ...);
void guest_mem_log_stats(const char *tag);

#define IGI2_VM_PAGES         512u
#define IGI2_VM_PAGE_MASK     (IGI2_VM_PAGES - 1u)

/* Unused 10 MB virtual gap between igi2.exe (.bss end 0x086761D6) and stack */
#define IGI2_LOW_HEAP_BASE    0x08700000u
#define IGI2_LOW_HEAP_LIMIT   0x09100000u

/* Main 366 MB virtual heap (0x09200000 .. 0x20000000; 2 MB stack is first alloc at 0x09200000..0x09400000) */
#define IGI2_SAFE_HEAP        0x09200000u
#define IGI2_HEAP_LIMIT       0x20000000u

#ifdef IGI2_TEST_PHYS_CAP_MB
#define IGI2_SWAP_SOFT_MB     ((uint32_t)(IGI2_TEST_PHYS_CAP_MB))
#define IGI2_PHYS_CAP_MB      ((uint32_t)(IGI2_TEST_PHYS_CAP_MB) + 2u)
#define IGI2_RECLAIM_TRIG_MB  ((uint32_t)(IGI2_TEST_PHYS_CAP_MB) > 2u ? ((uint32_t)(IGI2_TEST_PHYS_CAP_MB) - 2u) : 1u)
#else
#define IGI2_SWAP_SOFT_MB     166u        /* v62: 166 MiB dynamic cap (+6 MB freed by -Os EBOOT shrink) */
#define IGI2_PHYS_CAP_MB      186u        /* hard upper safety cap */
#define IGI2_RECLAIM_TRIG_MB  154u        /* v73: reclaim sparse pages early before hitting VRAM/HDD swap */
#endif

#define IGI2_STACK_PAGE_MIN   0x91u       /* protect 0x09100000..0x093FFFFF guest stack */
#define IGI2_STACK_PAGE_MAX   0x93u
#define IGI2_SPARSE_MAX_QW    4096u       /* proactive sparse compression limit (~3.1% full) */
#define IGI2_SPARSE_EMERG_QW  8192u       /* emergency OOM sparse compression limit (~6.2% full) */
#define IGI2_LRU_PROTECT      96u         /* protect 96 most recently faulted pages (covers 57 hot .bss pages) */
#ifdef IGI2_TEST_VRAM_SLOTS
#define IGI2_VRAM_SWAP_SLOTS  ((uint32_t)(IGI2_TEST_VRAM_SLOTS))
#else
#define IGI2_VRAM_SWAP_SLOTS  120u        /* Tier-1: 136 MB RSX GDDR3 VRAM swap (eliminates HDD swap!) */
#endif
#define IGI2_MAX_SWAP_SLOTS   384u        /* Tier-2: up to 384 MB compact swap file on PS3 HDD */

#ifdef __lv2ppu__
#define IGI2_SWAP_PATH        "/dev_hdd0/game/IGI200000/USRDIR/igi2_swap.bin"
#else
#define IGI2_SWAP_PATH        "/tmp/igi2_swap_test.bin"
#endif

typedef struct {
    uint32_t qidx;   /* qword index 0..131071 (byte offset = qidx * 8) */
    uint64_t val;    /* raw 8-byte host-order qword copied verbatim from page */
} SparseEntry;

typedef struct {
    SparseEntry *entries;
    uint32_t     count;
} SparsePage;

#define IGI2_ZRAM_MAX_BYTES   (384u * 1024u)
#define IGI2_ZRAM_POOL_BYTES  (14u * 1024u * 1024u)
typedef struct {
    uint32_t *data;
    uint32_t  bytes;
} ZramPage;
static ZramPage g_zram[IGI2_VM_PAGES];
static uint32_t g_zram_pages = 0;
static uint32_t g_zram_bytes = 0;

/* Exported directly for libigi2_recomp.a (v4) inline igi2_gptr() */
uint8_t *g_guest_pages[IGI2_VM_PAGES];
static uint8_t    g_page_is_lv2[IGI2_VM_PAGES];
static SparsePage g_sparse[IGI2_VM_PAGES];
static uint32_t   g_page_last_tick[IGI2_VM_PAGES];
static uint8_t    g_page_ref[IGI2_VM_PAGES];
static uint32_t   g_clock_hand = 1u;
static uint16_t   g_page_pinned[IGI2_VM_PAGES];
static int16_t    g_page_vram_slot[IGI2_VM_PAGES];
static uint8_t   *g_vram_slots[IGI2_VRAM_SWAP_SLOTS];
static uint8_t    g_vram_slot_used[IGI2_VRAM_SWAP_SLOTS];
static uint32_t   g_vram_swapped_pages = 0;
static uint32_t   g_vram_outs_total = 0;
static uint32_t   g_vram_ins_total = 0;
static int        g_vram_alloc_failed = 0;

static int16_t    g_page_swap_slot[IGI2_VM_PAGES];
static uint8_t    g_swap_slot_used[IGI2_MAX_SWAP_SLOTS];

static FILE      *g_swap_fp = NULL;
static int        g_swap_open_failed = 0;
static uint32_t   g_swapped_pages = 0;
static uint32_t   g_swap_outs_total = 0;
static uint32_t   g_swap_ins_total = 0;
static uint32_t   g_soft_cap_mb = IGI2_SWAP_SOFT_MB;

uint64_t g_mem_stall_us = 0;
uint32_t g_mem_vram_in_win = 0;
uint32_t g_mem_hdd_in_win = 0;
static inline uint64_t mem_now_us(void) { struct timeval tv; gettimeofday(&tv, NULL); return (uint64_t)tv.tv_sec * 1000000ULL + (uint64_t)tv.tv_usec; }
static uint32_t g_fault_tick = 0;
static uint32_t g_committed_pages = 0;
static uint32_t g_compressed_pages = 0;
static uint32_t g_compressed_bytes = 0;
static uint32_t g_low_cursor  = IGI2_LOW_HEAP_BASE;
static uint32_t g_heap_cursor = IGI2_SAFE_HEAP;
static uint32_t g_heap_top    = IGI2_HEAP_LIMIT;
static uint32_t g_oom_logged = 0;
static uint32_t g_oom_virt_logged = 0;
static uint32_t g_reclaim_next_mb = IGI2_RECLAIM_TRIG_MB;
static uint32_t g_last_emerg_tick = 0u;
static uint32_t g_reclaim_log_ok = 0;
static uint32_t g_reclaim_log_zero = 0;
static uint32_t g_heap_released_total = 0;

/* Emergency static guard page so guest_page_fault() NEVER returns NULL */
static uint8_t g_emergency_page[4096];

static int is_stack_page(uint32_t idx) {
    return (idx >= IGI2_STACK_PAGE_MIN && idx <= IGI2_STACK_PAGE_MAX);
}

static uint8_t *alloc_1mb_raw_page(uint8_t *out_is_lv2) {
#ifdef __lv2ppu__
    sys_mem_addr_t addr = 0;
    if (sys_memory_allocate(GUEST_PAGE_SIZE, SYS_MEMORY_PAGE_SIZE_1M, &addr) == 0 && addr != 0) {
        if (out_is_lv2) *out_is_lv2 = 1u;
        return (uint8_t *)(uintptr_t)addr;
    }
#endif
    if (out_is_lv2) *out_is_lv2 = 0u;
    return (uint8_t *)malloc(GUEST_PAGE_SIZE);
}

static uint8_t *alloc_1mb_zero_page(uint8_t *out_is_lv2) {
    uint8_t *p = alloc_1mb_raw_page(out_is_lv2);
    if (p) memset(p, 0, GUEST_PAGE_SIZE);
    return p;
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

static void discard_vram_page(uint32_t idx) {
    int16_t vslot = g_page_vram_slot[idx];
    if (vslot >= 0 && (uint32_t)vslot < IGI2_VRAM_SWAP_SLOTS) {
        g_vram_slot_used[vslot] = 0u;
        g_page_vram_slot[idx] = -1;
        if (g_vram_swapped_pages > 0u) g_vram_swapped_pages--;
    }
}

static void discard_swap_page(uint32_t idx) {
    discard_vram_page(idx);
    int16_t slot = g_page_swap_slot[idx];
    if (slot >= 0 && (uint32_t)slot < IGI2_MAX_SWAP_SLOTS) {
        g_swap_slot_used[slot] = 0u;
        g_page_swap_slot[idx] = -1;
        if (g_swapped_pages > 0u) g_swapped_pages--;
    }
}

typedef uint64_t igi2_v2u64 __attribute__((vector_size(16)));

/* 128-bit vector-unrolled 1 MB copy (emits AltiVec 16B loads/stores on Cell PPU,
 * halving uncached RSX VRAM read bus transactions vs 64-bit scalar loads). */
static void copy_1mb_fast(uint8_t *dst, const uint8_t *src) {
    if ((((uintptr_t)dst | (uintptr_t)src) & 15u) == 0u) {
        igi2_v2u64 *d = (igi2_v2u64 *)(void *)dst;
        const igi2_v2u64 *s = (const igi2_v2u64 *)(const void *)src;
        const uint32_t n = GUEST_PAGE_SIZE / 16u;
        for (uint32_t i = 0u; i < n; i += 4u) {
            igi2_v2u64 a = s[i];
            igi2_v2u64 b = s[i + 1u];
            igi2_v2u64 c = s[i + 2u];
            igi2_v2u64 e = s[i + 3u];
            d[i]      = a;
            d[i + 1u] = b;
            d[i + 2u] = c;
            d[i + 3u] = e;
        }
        return;
    }
    memcpy(dst, src, GUEST_PAGE_SIZE);
}

static int alloc_vram_slot(void) {
    /* First reuse an already-allocated free VRAM slot */
    for (uint32_t s = 0u; s < IGI2_VRAM_SWAP_SLOTS; s++) {
        if (!g_vram_slot_used[s] && g_vram_slots[s] != NULL) return (int)s;
    }
    if (g_vram_alloc_failed) return -1;
    /* Lazily allocate a fresh 1 MB slot in RSX GDDR3 VRAM */
    for (uint32_t s = 0u; s < IGI2_VRAM_SWAP_SLOTS; s++) {
        if (!g_vram_slot_used[s] && g_vram_slots[s] == NULL) {
#ifdef __lv2ppu__
            uint8_t *vp = (uint8_t *)rsxMemalign(128u, GUEST_PAGE_SIZE);
#else
            uint8_t *vp = (uint8_t *)malloc(GUEST_PAGE_SIZE);
#endif
            if (!vp) {
                g_vram_alloc_failed = 1;
                igi2_logf("MEM", "VRAM_SWAP_CAP: stopped at %u MB VRAM slots", (unsigned)s);
                return -1;
            }
            g_vram_slots[s] = vp;
            return (int)s;
        }
    }
    return -1;
}

static int restore_vram_into(uint32_t idx, uint8_t *p) {
    int16_t vslot = g_page_vram_slot[idx];
    if (vslot < 0 || (uint32_t)vslot >= IGI2_VRAM_SWAP_SLOTS || !g_vram_slots[vslot]) return 0;

#ifdef __lv2ppu__
    if ((g_mem_vram_in_win & 15u) == 0u) cellSysutilCheckCallback();
#endif
    uint64_t t0 = mem_now_us();
    copy_1mb_fast(p, g_vram_slots[vslot]);
    g_mem_stall_us += (mem_now_us() - t0);
    g_mem_vram_in_win++;
    g_vram_slot_used[vslot] = 0u;
    g_page_vram_slot[idx]   = -1;
    if (g_vram_swapped_pages > 0u) g_vram_swapped_pages--;
    g_vram_ins_total++;

    if (g_vram_ins_total <= 4u || (g_vram_ins_total & 63u) == 0u) {
        igi2_logf("MEM", "VRAM_IN  #%u: page=0x%03X vslot=%d | live=%u MB vram=%u MB hdd=%u MB",
                  (unsigned)g_vram_ins_total, (unsigned)idx, (int)vslot,
                  (unsigned)g_committed_pages, (unsigned)g_vram_swapped_pages, (unsigned)g_swapped_pages);
    }
    return 1;
}

static int ensure_swap_file(void) {
    if (g_swap_fp) return 1;
    if (g_swap_open_failed) return 0;
    g_swap_fp = fopen(IGI2_SWAP_PATH, "wb+");
    if (!g_swap_fp) {
        g_swap_open_failed = 1;
        igi2_logf("MEM", "SWAP_OPEN_FAIL: cannot create %s", IGI2_SWAP_PATH);
        return 0;
    }
    setvbuf(g_swap_fp, NULL, _IONBF, 0);
    igi2_logf("MEM", "SWAP_INIT: opened %s (max=%u MB, unbuffered)", IGI2_SWAP_PATH, (unsigned)IGI2_MAX_SWAP_SLOTS);
    return 1;
}

static int alloc_swap_slot(void) {
    for (uint32_t s = 0u; s < IGI2_MAX_SWAP_SLOTS; s++) {
        if (!g_swap_slot_used[s]) return (int)s;
    }
    return -1;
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

/* Evict the coldest non-stack, non-PE, non-pinned 1 MB page to PS3 HDD swap.
 * Tiered priority keeps hot engine .bss & low-zone objects (0x07..0x90) in RAM:
 *   Tier 0: Top-down .res archive pages (0x100..0x1FF) - read once, rarely reused
 *   Tier 1: Upper normal heap pages     (0x094..0x0FF)
 *   Tier 2: Hot .bss & low-zone pages   (0x007..0x090) - last resort only
 */
static void discard_zram_page(uint32_t idx) {
    if (g_zram[idx].data) {
        free(g_zram[idx].data);
        g_zram[idx].data = NULL;
        if (g_zram_bytes >= g_zram[idx].bytes) g_zram_bytes -= g_zram[idx].bytes;
        else g_zram_bytes = 0u;
        g_zram[idx].bytes = 0u;
        if (g_zram_pages > 0u) g_zram_pages--;
    }
}

static uint32_t g_zram_scratch[(IGI2_ZRAM_MAX_BYTES / 4u) + 64u];

/* Fast 64-bit Qword-RLE compressor (~1ms per 1MB on Cell PPU; 100% lossless) */
static int try_zram_compress(uint32_t idx, const uint8_t *p) {
    if (g_zram_bytes >= IGI2_ZRAM_POOL_BYTES) return 0;
    const uint64_t *q = (const uint64_t *)(const void *)p;
    const uint32_t n = GUEST_PAGE_SIZE / 8u; /* 131072 qwords */
    const uint32_t max_u32 = IGI2_ZRAM_MAX_BYTES / 4u;
    uint32_t out = 0u;
    uint32_t i = 0u;
    while (i < n) {
        uint64_t v = q[i];
        uint32_t run = 1u;
        while (i + run < n && run < 32767u && q[i + run] == v) run++;
        if (run >= 2u) {
            if (out + 3u > max_u32) return 0;
            g_zram_scratch[out++] = 0x80000000u | run;
            g_zram_scratch[out++] = (uint32_t)(v & 0xFFFFFFFFULL);
            g_zram_scratch[out++] = (uint32_t)(v >> 32);
            i += run;
            if (i >= 8192u && out > (i * 3u) / 4u) return 0; /* v74: allow up to 37.5% ratio before VRAM fallback */
        } else {
            uint32_t lit_start = i;
            i++;
            while (i < n && (i - lit_start) < 32767u) {
                if (i + 1u < n && q[i] == q[i + 1u]) break;
                i++;
            }
            uint32_t lcnt = i - lit_start;
            if (out + 1u + lcnt * 2u > max_u32) return 0;
            if (i >= 8192u && out > (i * 3u) / 4u) return 0; /* v74: allow up to 37.5% ratio on dense page */
            g_zram_scratch[out++] = lcnt;
            for (uint32_t k = 0u; k < lcnt; k++) {
                uint64_t lv = q[lit_start + k];
                g_zram_scratch[out++] = (uint32_t)(lv & 0xFFFFFFFFULL);
                g_zram_scratch[out++] = (uint32_t)(lv >> 32);
            }
        }
    }
    uint32_t bytes = out * 4u;
    if (g_zram_bytes + bytes > IGI2_ZRAM_POOL_BYTES) return 0;
    uint32_t *buf = (uint32_t *)malloc(bytes);
    if (!buf) return 0;
    memcpy(buf, g_zram_scratch, bytes);
    discard_zram_page(idx);
    g_zram[idx].data  = buf;
    g_zram[idx].bytes = bytes;
    g_zram_pages++;
    g_zram_bytes += bytes;
    return 1;
}

static int restore_zram_into(uint32_t idx, uint8_t *p) {
    if (!g_zram[idx].data || g_zram[idx].bytes == 0u) return 0;
    uint64_t t0 = mem_now_us();
    const uint32_t *in = g_zram[idx].data;
    uint32_t in_n = g_zram[idx].bytes / 4u;
    uint64_t *q = (uint64_t *)(void *)p;
    const uint32_t n = GUEST_PAGE_SIZE / 8u;
    uint32_t pos = 0u, o = 0u;
    while (pos < in_n && o < n) {
        uint32_t hdr = in[pos++];
        if (hdr & 0x80000000u) {
            uint32_t run = hdr & 0x7FFFu;
            if (pos + 2u > in_n) break;
            uint64_t v = (uint64_t)in[pos] | ((uint64_t)in[pos + 1u] << 32);
            pos += 2u;
            if (o + run > n) run = n - o;
            for (uint32_t k = 0u; k < run; k++) q[o++] = v;
        } else {
            uint32_t lcnt = hdr & 0x7FFFu;
            if (pos + lcnt * 2u > in_n) break;
            if (o + lcnt > n) lcnt = n - o;
            for (uint32_t k = 0u; k < lcnt; k++) {
                q[o++] = (uint64_t)in[pos] | ((uint64_t)in[pos + 1u] << 32);
                pos += 2u;
            }
        }
    }
    discard_zram_page(idx);
    g_mem_stall_us += (mem_now_us() - t0);
    return 1;
}

static int swap_out_lru_page_inner(uint32_t keep_page);
static int swap_out_lru_page(uint32_t keep_page) { uint64_t t0 = mem_now_us(); int r = swap_out_lru_page_inner(keep_page); g_mem_stall_us += (mem_now_us() - t0); return r; }
static int swap_out_lru_page_inner(uint32_t keep_page) {
    uint32_t best_idx = 0u;

    /* True Clock (Second-Chance) LRU:
     * g_page_ref[idx] is set to 1 on every igi2_rd32/wr32 and page fault.
     * Hot active pages (0x007..0x0C5 engine/.bss AND 0x1DF..0x1FF mission)
     * get a second chance and stay in RAM, while genuinely cold pages are evicted. */
    /* v73: 3-Tier Clock LRU (evict cold .res 0x100..0x1FF first, then heap 0x094..0x0FF, then .bss 0x007..0x093) */
    static const uint32_t tier_lo[3] = { 0x100u, 0x094u, 0x007u };
    static const uint32_t tier_hi[3] = { IGI2_VM_PAGES, 0x100u, 0x094u };
    /* v74: 6-pass sweep: passes 0..2 respect IGI2_LRU_PROTECT (1 pass/tier); passes 3..5 allow recent */
    for (int pass = 0; pass < 6 && best_idx == 0u; pass++) {
        int allow_recent = (pass >= 3);
        int t = pass % 3;
        uint32_t lo = tier_lo[t];
        uint32_t hi = tier_hi[t];
        uint32_t span = (hi > lo) ? (hi - lo) : 0u;
        if (span == 0u) continue;
        uint32_t start = (g_clock_hand >= lo && g_clock_hand < hi) ? g_clock_hand : lo;
        for (uint32_t steps = 0u; steps < span; steps++) {
            uint32_t idx = lo + ((start - lo + steps) % span);
            if (idx == 0u || idx == keep_page) continue;
            if (idx >= 0x04u && idx <= 0x06u) continue; /* PE .text/.rdata/.data */
            if (is_stack_page(idx)) continue;           /* active guest stack */
            if (g_page_pinned[idx] > 0u) continue;      /* active audio sample buffer */
            if (!g_guest_pages[idx]) continue;
            if (!allow_recent && g_fault_tick > g_page_last_tick[idx] &&
                (g_fault_tick - g_page_last_tick[idx]) <= IGI2_LRU_PROTECT) continue;

            if (g_page_ref[idx] != 0u) {
                g_page_ref[idx]--;
                continue;
            }
            best_idx = idx;
            g_clock_hand = (idx + 1u < hi) ? (idx + 1u) : lo;
            break;
        }
    }
    if (best_idx == 0u) return 0;

    g_page_ref[best_idx] = 0u;
    uint8_t *p = g_guest_pages[best_idx];

    /* If the coldest page is actually all-zero, drop it for free without touching VRAM/HDD */
    if (count_nonzero_qwords_capped(p, 1u) == 0u) {
        discard_sparse_page(best_idx);
        discard_swap_page(best_idx);
        free_1mb_page(best_idx);
        return 1;
    }

#ifdef __lv2ppu__
    if ((g_vram_outs_total & 15u) == 0u) cellSysutilCheckCallback();
#endif

    /* Tier-0: Fast in-RAM 64-bit Qword-RLE ZRAM (~1ms restore vs ~49ms VRAM_IN!) */
    if (try_zram_compress(best_idx, p)) {
        discard_sparse_page(best_idx);
        discard_swap_page(best_idx);
        free_1mb_page(best_idx);
        return 1;
    }

    /* Tier-1: Fast RSX GDDR3 VRAM swap (zero HDD I/O!) */
    int vslot = alloc_vram_slot();
    if (vslot >= 0) {
        copy_1mb_fast(g_vram_slots[vslot], p);
        discard_sparse_page(best_idx);
        discard_swap_page(best_idx);
        g_vram_slot_used[vslot]    = 1u;
        g_page_vram_slot[best_idx] = (int16_t)vslot;
        g_vram_swapped_pages++;
        g_vram_outs_total++;
        free_1mb_page(best_idx);

        if (g_vram_outs_total <= 4u || (g_vram_outs_total & 63u) == 0u) {
            igi2_logf("MEM", "VRAM_OUT #%u: page=0x%03X vslot=%d | live=%u MB vram=%u MB hdd=%u MB",
                      (unsigned)g_vram_outs_total, (unsigned)best_idx, vslot,
                      (unsigned)g_committed_pages, (unsigned)g_vram_swapped_pages, (unsigned)g_swapped_pages);
        }
        return 1;
    }

    /* Tier-2: Fallback to PS3 HDD swap only when all 64 MB VRAM slots are full */
    if (!ensure_swap_file()) return 0;
    int slot = alloc_swap_slot();
    if (slot < 0) return 0;

    long off = (long)slot * (long)GUEST_PAGE_SIZE;
    if (fseek(g_swap_fp, off, SEEK_SET) != 0) return 0;
    if (fwrite(p, 1u, GUEST_PAGE_SIZE, g_swap_fp) != GUEST_PAGE_SIZE) return 0;

    discard_sparse_page(best_idx);
    discard_swap_page(best_idx);
    g_swap_slot_used[slot]    = 1u;
    g_page_swap_slot[best_idx] = (int16_t)slot;
    g_swapped_pages++;
    g_swap_outs_total++;

    free_1mb_page(best_idx);

    if (g_swap_outs_total <= 4u || (g_swap_outs_total & 15u) == 0u) {
        igi2_logf("MEM", "SWAP_OUT #%u: page=0x%03X slot=%d | live=%u MB vram=%u MB hdd=%u MB",
                  (unsigned)g_swap_outs_total, (unsigned)best_idx, slot,
                  (unsigned)g_committed_pages, (unsigned)g_vram_swapped_pages, (unsigned)g_swapped_pages);
    }
    return 1;
}

/* Restore a swapped-out 1 MB page from PS3 HDD into freshly allocated buffer p */
static int restore_swap_into_inner(uint32_t idx, uint8_t *p);
static int restore_swap_into(uint32_t idx, uint8_t *p) { uint64_t t0 = mem_now_us(); int r = restore_swap_into_inner(idx, p); if (r) { g_mem_stall_us += (mem_now_us() - t0); g_mem_hdd_in_win++; } return r; }
static int restore_swap_into_inner(uint32_t idx, uint8_t *p) {
    int16_t slot = g_page_swap_slot[idx];
    if (slot < 0 || !g_swap_fp) return 0;

    long off = (long)slot * (long)GUEST_PAGE_SIZE;
    if (fseek(g_swap_fp, off, SEEK_SET) != 0) return 0;
    if (fread(p, 1u, GUEST_PAGE_SIZE, g_swap_fp) != GUEST_PAGE_SIZE) return 0;

    g_swap_slot_used[slot] = 0u;
    g_page_swap_slot[idx]  = -1;
    if (g_swapped_pages > 0u) g_swapped_pages--;
    g_swap_ins_total++;

    if (g_swap_ins_total <= 4u || (g_swap_ins_total & 15u) == 0u) {
        igi2_logf("MEM", "SWAP_IN  #%u: page=0x%03X slot=%d | live=%u MB swapped=%u MB",
                  (unsigned)g_swap_ins_total, (unsigned)idx, (int)slot,
                  (unsigned)g_committed_pages, (unsigned)g_swapped_pages);
    }
    return 1;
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
    discard_swap_page(idx); discard_zram_page(idx);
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
        if (g_page_pinned[idx] > 0u) continue;      /* active audio sample buffer */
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
            discard_sparse_page(idx);
            discard_vram_page(idx);
            discard_swap_page(idx);
            discard_zram_page(idx);
            free_1mb_page(idx);
            freed_zero++;
        } else if (nz <= max_qw) {
            if (compress_1mb_page(idx, nz, max_qw)) {
                if (is_bss) comp_bss++;
                else comp_heap++;
            } else {
                if (is_bss) live_bss++;
                else live_heap++;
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
                  "RECLAIM(%s): freed=%u MB (zero=%u comp_bss=%u comp_heap=%u) | live=%u MB | comp=%u pg (%u KB) | swap=%u MB | dense(bss=%u heap=%u)",
                  emergency ? "EMERG" : "PROACT",
                  (unsigned)freed_tot, (unsigned)freed_zero,
                  (unsigned)comp_bss, (unsigned)comp_heap,
                  (unsigned)g_committed_pages,
                  (unsigned)g_compressed_pages,
                  (unsigned)((g_compressed_bytes + 1023u) / 1024u),
                  (unsigned)g_swapped_pages,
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
        if (idx == 0u || is_stack_page(idx) || g_page_pinned[idx] > 0u) continue;
        discard_sparse_page(idx);
        discard_swap_page(idx); discard_zram_page(idx);
        if (g_guest_pages[idx]) {
            free_1mb_page(idx);
            released++;
            g_heap_released_total++;
        }
    }
    if (released >= 2u) {
        igi2_logf("MEM", "HEAP_UNMAP: freed=%u MB (0x%08X..0x%08X) live=%u MB swap=%u MB",
                  (unsigned)released, (unsigned)(p_first << GUEST_PAGE_SHIFT),
                  (unsigned)(p_end << GUEST_PAGE_SHIFT),
                  (unsigned)g_committed_pages, (unsigned)g_swapped_pages);
    }
}

uint8_t *guest_page_fault(uint32_t page_idx);

/* Pin guest pages in RAM (main thread only) so ps3_audio_thread never touches swapped/compressed pages */
void guest_mem_pin_range(uint32_t va, uint32_t len) {
    if (!va || !len) return;
    uint32_t p_first = (va >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
    uint32_t end_va  = va + len - 1u;
    if (end_va < va) end_va = 0x1FFFFFFFu;
    uint32_t p_last  = (end_va >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
    if (p_last < p_first) return;
    uint32_t failed = 0u;
    for (uint32_t idx = p_first; idx <= p_last && idx < IGI2_VM_PAGES; idx++) {
        uint8_t *pg = g_guest_pages[idx];
        if (!pg) {
            pg = guest_page_fault(idx);
        }
        if (pg) {
            if (g_page_pinned[idx] < 65535u) g_page_pinned[idx]++;
        } else {
            failed++;
        }
    }
    if (failed) {
        igi2_logf("MEM", "PIN_FAIL va=0x%08X len=%u failed_pages=%u",
                  (unsigned)va, (unsigned)len, (unsigned)failed);
    }
}

void guest_mem_unpin_range(uint32_t va, uint32_t len) {
    if (!va || !len) return;
    uint32_t p_first = (va >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
    uint32_t end_va  = va + len - 1u;
    if (end_va < va) end_va = 0x1FFFFFFFu;
    uint32_t p_last  = (end_va >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
    if (p_last < p_first) return;
    for (uint32_t idx = p_first; idx <= p_last && idx < IGI2_VM_PAGES; idx++) {
        if (g_page_pinned[idx] > 0u) g_page_pinned[idx]--;
    }
}

/* Lock-free, fault-free reads for ps3_audio_thread (reads pinned RAM pages directly) */
uint8_t guest_mem_audio_rd8(uint32_t addr) {
    uint32_t idx = (addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
    uint8_t *p = g_guest_pages[idx];
    return p ? p[addr & GUEST_PAGE_MASK] : 0u;
}

uint16_t guest_mem_audio_rd16(uint32_t addr) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    if (off <= GUEST_PAGE_SIZE - 2u) {
        uint32_t idx = (addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
        uint8_t *p = g_guest_pages[idx];
        if (!p) return 0u;
        return (uint16_t)p[off] | ((uint16_t)p[off + 1u] << 8);
    }
    return (uint16_t)guest_mem_audio_rd8(addr) | ((uint16_t)guest_mem_audio_rd8(addr + 1u) << 8);
}

/* Fast page-aware zero fill (skips unallocated zero pages in O(1), handles sparse & swapped pages) */
void guest_mem_zero(uint32_t va, uint32_t len) {
    while (len > 0u) {
        uint32_t idx = (va >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
        uint32_t off = va & GUEST_PAGE_MASK;
        uint32_t chunk = GUEST_PAGE_SIZE - off;
        if (chunk > len) chunk = len;

        uint8_t *p = g_guest_pages[idx];
        if (p) {
            memset(p + off, 0, chunk);
        } else if (g_sparse[idx].count > 0u || g_zram[idx].data != NULL || g_page_vram_slot[idx] >= 0 || g_page_swap_slot[idx] >= 0) {
            if (off == 0u && chunk == GUEST_PAGE_SIZE) {
                discard_sparse_page(idx);
                discard_swap_page(idx); discard_zram_page(idx);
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
    if (g_guest_pages[page_idx]) {
        g_fault_tick++;
        g_page_last_tick[page_idx] = g_fault_tick;
        g_page_ref[page_idx] = 1u;
        return g_guest_pages[page_idx];
    }

    g_fault_tick++;
    g_page_last_tick[page_idx] = g_fault_tick;
    g_page_ref[page_idx] = 1u;

    /* 1. Proactive zero + sparse-page reclaim before swap starts */
    static uint32_t s_last_proact_tick = 0u;
    if (g_committed_pages >= g_reclaim_next_mb && (s_last_proact_tick == 0u || (g_fault_tick - s_last_proact_tick) >= 128u)) {
        s_last_proact_tick = g_fault_tick;
        uint32_t freed = guest_mem_reclaim_pages(page_idx, 0);
        if (freed > 0u) {
            g_reclaim_next_mb = g_committed_pages + 32u;
            if (g_reclaim_next_mb < IGI2_RECLAIM_TRIG_MB) g_reclaim_next_mb = IGI2_RECLAIM_TRIG_MB;
            if (g_reclaim_next_mb > g_soft_cap_mb)        g_reclaim_next_mb = g_soft_cap_mb;
        } else {
            g_reclaim_next_mb = g_committed_pages + 24u;
            if (g_reclaim_next_mb > g_soft_cap_mb)        g_reclaim_next_mb = g_soft_cap_mb;
        }
    }

    /* 2. At dynamic soft ceiling (162 MB): compress only COLD sparse .bss (96-fault LRU protected, 256-fault cooldown),
     *    then batch-evict coldest heap pages to Tier-1 RSX VRAM swap (or Tier-2 HDD)! */
    if (g_committed_pages >= g_soft_cap_mb) {
        if (g_last_emerg_tick == 0u || (g_fault_tick - g_last_emerg_tick) >= 256u) {
            g_last_emerg_tick = g_fault_tick;
            guest_mem_reclaim_pages(page_idx, 0);
        }
        uint32_t target_mb = (g_soft_cap_mb > 1u) ? (g_soft_cap_mb - 1u) : g_soft_cap_mb;
        if (g_committed_pages >= g_soft_cap_mb) {
            while (g_committed_pages > target_mb) {
                if (!swap_out_lru_page(page_idx)) break;
            }
        }
    }

    if (g_committed_pages >= IGI2_PHYS_CAP_MB) {
        if (g_oom_logged < 8u) {
            g_oom_logged++;
            igi2_logf("MEM", "OOM: reached %u MB cap (page=0x%03X swap=%u MB heap=0x%08X..0x%08X)",
                      (unsigned)IGI2_PHYS_CAP_MB, (unsigned)page_idx,
                      (unsigned)g_swapped_pages, (unsigned)g_heap_cursor, (unsigned)g_heap_top);
        }
        return get_guard_page();
    }

    /* 3. Allocate 1 MB LV2 page (skip 1MB memset(0) when full ZRAM/VRAM/HDD restore will overwrite it) */
    int full_restore = (g_zram[page_idx].data != NULL) || (g_page_vram_slot[page_idx] >= 0) || (g_page_swap_slot[page_idx] >= 0);
    uint8_t is_lv2 = 0u;
    uint8_t *p = full_restore ? alloc_1mb_raw_page(&is_lv2) : alloc_1mb_zero_page(&is_lv2);
    if (!p) {
        if (g_soft_cap_mb > 140u && g_committed_pages > 140u) {
            g_soft_cap_mb = (g_committed_pages > 2u) ? (g_committed_pages - 2u) : 140u;
            igi2_logf("MEM", "AUTO_CAP: LV2 tight -> lowered soft cap to %u MB", (unsigned)g_soft_cap_mb);
        }
        guest_mem_reclaim_pages(page_idx, 1);
        p = full_restore ? alloc_1mb_raw_page(&is_lv2) : alloc_1mb_zero_page(&is_lv2);
    }
    for (int tries = 0; !p && tries < 4; tries++) {
        if (!swap_out_lru_page(page_idx)) break;
        p = full_restore ? alloc_1mb_raw_page(&is_lv2) : alloc_1mb_zero_page(&is_lv2);
    }
    if (!p) {
        if (g_oom_logged < 8u) {
            g_oom_logged++;
            igi2_logf("MEM", "alloc_1mb FAILED for page 0x%03X (committed=%u MB swap=%u MB)",
                      (unsigned)page_idx, (unsigned)g_committed_pages, (unsigned)g_swapped_pages);
        }
        return get_guard_page();
    }

    /* 4. Transparently restore ZRAM, VRAM-swapped, HDD-swapped, or sparse-compressed contents */
    int did_restore = 0;
    if (g_zram[page_idx].data) {
        did_restore = restore_zram_into(page_idx, p);
    } else if (g_page_vram_slot[page_idx] >= 0) {
        did_restore = restore_vram_into(page_idx, p);
    } else if (g_page_swap_slot[page_idx] >= 0) {
        did_restore = restore_swap_into(page_idx, p);
    } else if (g_sparse[page_idx].count > 0u) {
        restore_sparse_into(page_idx, p);
    }
    if (full_restore && !did_restore) {
        memset(p, 0, GUEST_PAGE_SIZE);
    }

    g_guest_pages[page_idx] = p;
    g_page_is_lv2[page_idx] = is_lv2;
    g_page_ref[page_idx]    = did_restore ? 3u : 1u;
    g_committed_pages++;
    if ((g_committed_pages & 15u) == 0u && g_vram_outs_total == 0u && g_swap_outs_total == 0u) {
        igi2_logf("MEM", "committed=%u MB / %u MB (last_page=0x%03X comp=%u heap=0x%08X..0x%08X)",
                  (unsigned)g_committed_pages, (unsigned)IGI2_PHYS_CAP_MB,
                  (unsigned)page_idx, (unsigned)g_compressed_pages,
                  (unsigned)g_heap_cursor, (unsigned)g_heap_top);
    }
    return p;
}

int guest_mem_init(void) {
    if (g_swap_fp) {
        fclose(g_swap_fp);
        g_swap_fp = NULL;
    }
    memset(g_guest_pages, 0, sizeof(g_guest_pages));
    memset(g_page_is_lv2, 0, sizeof(g_page_is_lv2));
    memset(g_sparse, 0, sizeof(g_sparse));
    memset(g_zram, 0, sizeof(g_zram));
    g_zram_pages = 0u;
    g_zram_bytes = 0u;
    memset(g_page_last_tick, 0, sizeof(g_page_last_tick));
    memset(g_page_ref, 0, sizeof(g_page_ref));
    g_clock_hand = 1u;
    memset(g_page_pinned, 0, sizeof(g_page_pinned));
    memset(g_vram_slots, 0, sizeof(g_vram_slots));
    memset(g_vram_slot_used, 0, sizeof(g_vram_slot_used));
    memset(g_swap_slot_used, 0, sizeof(g_swap_slot_used));
    for (uint32_t i = 0u; i < IGI2_VM_PAGES; i++) {
        g_page_vram_slot[i] = -1;
        g_page_swap_slot[i] = -1;
    }

    g_vram_swapped_pages = 0u;
    g_vram_outs_total = 0u;
    g_vram_ins_total = 0u;
    g_vram_alloc_failed = 0;
    g_swap_open_failed = 0;
    g_swapped_pages = 0u;
    g_swap_outs_total = 0u;
    g_swap_ins_total = 0u;
    g_soft_cap_mb = IGI2_SWAP_SOFT_MB;
    g_fault_tick = 0u;
    g_committed_pages = 0u;
    g_compressed_pages = 0u;
    g_compressed_bytes = 0u;
    g_low_cursor  = IGI2_LOW_HEAP_BASE;
    g_heap_cursor = IGI2_SAFE_HEAP;
    g_heap_top    = IGI2_HEAP_LIMIT;
    g_oom_logged = 0u;
    g_oom_virt_logged = 0u;
    g_reclaim_next_mb = IGI2_RECLAIM_TRIG_MB;
    g_last_emerg_tick = 0u;
    g_reclaim_log_ok = 0u;
    g_reclaim_log_zero = 0u;
    g_heap_released_total = 0u;
    /* Pre-allocate page 0 as safe zeroed guard page */
    guest_page_fault(0u);
    guest_mem_log_stats("init-LV2-1M-512M-VramSwap160M-ClockLRU-FastMem-Cap160M");
    return 0;
}

void guest_mem_shutdown(void) {
    if (g_swap_fp) {
        fclose(g_swap_fp);
        g_swap_fp = NULL;
    }
#ifdef __lv2ppu__
    /* LV2 kernel reclaims all process RAM & RSX VRAM instantly on sysProcessExit(0) */
    return;
#endif
    for (uint32_t s = 0u; s < IGI2_VRAM_SWAP_SLOTS; s++) {
        if (g_vram_slots[s]) {
#ifdef __lv2ppu__
            rsxFree(g_vram_slots[s]);
#else
            free(g_vram_slots[s]);
#endif
            g_vram_slots[s] = NULL;
        }
        g_vram_slot_used[s] = 0u;
    }
    for (uint32_t i = 0u; i < IGI2_VM_PAGES; i++) {
        discard_sparse_page(i);
        g_page_vram_slot[i] = -1;
        g_page_swap_slot[i] = -1;
        if (g_guest_pages[i]) {
            free_1mb_page(i);
        }
    }
}

void guest_mem_log_stats(const char *tag) {
    igi2_logf("MEM", "%s: committed=%u MB / %u MB soft (comp=%u pg %u KB, swap=%u MB, low=0x%08X heap=0x%08X..0x%08X)",
              tag ? tag : "?", (unsigned)g_committed_pages,
              (unsigned)IGI2_SWAP_SOFT_MB, (unsigned)g_compressed_pages,
              (unsigned)((g_compressed_bytes + 1023u) / 1024u),
              (unsigned)g_swapped_pages,
              (unsigned)g_low_cursor, (unsigned)g_heap_cursor, (unsigned)g_heap_top);
}

/* Fast endian-safe unaligned 16/32/64-bit little-endian loads & stores.
 * On Cell PPU (Big-Endian PowerPC), GCC -O2 lowers memcpy + __builtin_bswap32/16
 * directly into single hardware lwbrx/stwbrx/lhbrx/sthbrx instructions! */
static inline uint16_t gm_le16_rd(const uint8_t *p) {
#if defined(__PPU__) || defined(__powerpc__) || defined(__powerpc64__)
    uint16_t v;
    __asm__ ("lhbrx %0, 0, %1" : "=r"(v) : "r"(p), "m"(*(const uint16_t *)p));
    return v;
#else
    uint16_t v;
    memcpy(&v, p, 2u);
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    return __builtin_bswap16(v);
#else
    return v;
#endif
#endif
}

static inline uint32_t gm_le32_rd(const uint8_t *p) {
#if defined(__PPU__) || defined(__powerpc__) || defined(__powerpc64__)
    uint32_t v;
    __asm__ ("lwbrx %0, 0, %1" : "=r"(v) : "r"(p), "m"(*(const uint32_t *)p));
    return v;
#else
    uint32_t v;
    memcpy(&v, p, 4u);
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    return __builtin_bswap32(v);
#else
    return v;
#endif
#endif
}

static inline void gm_le16_wr(uint8_t *p, uint16_t v) {
#if defined(__PPU__) || defined(__powerpc__) || defined(__powerpc64__)
    __asm__ ("sthbrx %1, 0, %2" : "=m"(*(uint16_t *)p) : "r"(v), "r"(p));
#else
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    v = __builtin_bswap16(v);
#endif
    memcpy(p, &v, 2u);
#endif
}

static inline void gm_le32_wr(uint8_t *p, uint32_t v) {
#if defined(__PPU__) || defined(__powerpc__) || defined(__powerpc64__)
    __asm__ ("stwbrx %1, 0, %2" : "=m"(*(uint32_t *)p) : "r"(v), "r"(p));
#else
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    v = __builtin_bswap32(v);
#endif
    memcpy(p, &v, 4u);
#endif
}

/* Cold slow paths kept noinline so hot igi2_rd/wr compile as zero-stack-frame leaf functions! */
__attribute__((noinline, cold)) uint8_t igi2_rd8_slow(uint32_t addr) {
    uint32_t idx = (addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
    uint32_t off = addr & GUEST_PAGE_MASK;
    if (g_zram[idx].data != NULL || g_page_vram_slot[idx] >= 0 || g_page_swap_slot[idx] >= 0) {
        uint8_t *p = guest_page_fault(idx);
        return p ? p[off] : 0u;
    }
    if (g_sparse[idx].count > 0u) return sparse_read_byte(idx, off);
    return 0u;
}

__attribute__((noinline, cold)) uint16_t igi2_rd16_slow(uint32_t addr) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    if (off <= GUEST_PAGE_SIZE - 2u) {
        uint32_t idx = (addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
        if (g_zram[idx].data != NULL || g_page_vram_slot[idx] >= 0 || g_page_swap_slot[idx] >= 0) {
            uint8_t *p = guest_page_fault(idx);
            if (p) return gm_le16_rd(p + off);
        }
        if (g_sparse[idx].count == 0u) return 0u;
    }
    return (uint16_t)igi2_rd8(addr) | ((uint16_t)igi2_rd8(addr + 1u) << 8);
}

__attribute__((noinline, cold)) uint32_t igi2_rd32_slow(uint32_t addr) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    if (off <= GUEST_PAGE_SIZE - 4u) {
        uint32_t idx = (addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
        if (g_zram[idx].data != NULL || g_page_vram_slot[idx] >= 0 || g_page_swap_slot[idx] >= 0) {
            uint8_t *p = guest_page_fault(idx);
            if (p) return gm_le32_rd(p + off);
        }
        if (g_sparse[idx].count == 0u) return 0u;
    }
    return (uint32_t)igi2_rd8(addr) |
           ((uint32_t)igi2_rd8(addr + 1u) << 8) |
           ((uint32_t)igi2_rd8(addr + 2u) << 16) |
           ((uint32_t)igi2_rd8(addr + 3u) << 24);
}

__attribute__((noinline, cold)) uint64_t igi2_rd64_slow(uint32_t addr) {
    uint64_t lo = (uint64_t)igi2_rd32(addr);
    uint64_t hi = (uint64_t)igi2_rd32(addr + 4u);
    return lo | (hi << 32);
}

__attribute__((noinline, cold)) void igi2_wr8_slow(uint32_t addr, uint8_t val) {
    uint32_t idx = (addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
    if (val == 0u && g_sparse[idx].count == 0u && g_zram[idx].data == NULL &&
        g_page_vram_slot[idx] < 0 && g_page_swap_slot[idx] < 0) {
        return;
    }
    uint8_t *p = guest_page_fault(idx);
    if (p) p[addr & GUEST_PAGE_MASK] = val;
}

__attribute__((noinline, cold)) void igi2_wr16_slow(uint32_t addr, uint16_t val) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    if (off <= GUEST_PAGE_SIZE - 2u) {
        uint32_t idx = (addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
        if (val == 0u && g_sparse[idx].count == 0u && g_zram[idx].data == NULL &&
            g_page_vram_slot[idx] < 0 && g_page_swap_slot[idx] < 0) {
            return;
        }
        uint8_t *p = guest_page_fault(idx);
        if (p) gm_le16_wr(p + off, val);
        return;
    }
    igi2_wr8(addr,      (uint8_t)(val & 0xFFu));
    igi2_wr8(addr + 1u, (uint8_t)((val >> 8) & 0xFFu));
}

__attribute__((noinline, cold)) void igi2_wr32_slow(uint32_t addr, uint32_t val) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    if (off <= GUEST_PAGE_SIZE - 4u) {
        uint32_t idx = (addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
        if (val == 0u && g_sparse[idx].count == 0u && g_zram[idx].data == NULL &&
            g_page_vram_slot[idx] < 0 && g_page_swap_slot[idx] < 0) {
            return;
        }
        uint8_t *p = guest_page_fault(idx);
        if (p) gm_le32_wr(p + off, val);
        return;
    }
    igi2_wr8(addr,      (uint8_t)(val & 0xFFu));
    igi2_wr8(addr + 1u, (uint8_t)((val >> 8) & 0xFFu));
    igi2_wr8(addr + 2u, (uint8_t)((val >> 16) & 0xFFu));
    igi2_wr8(addr + 3u, (uint8_t)((val >> 24) & 0xFFu));
}

__attribute__((noinline, cold)) void igi2_wr64_slow(uint32_t addr, uint64_t val) {
    igi2_wr32(addr,      (uint32_t)(val & 0xFFFFFFFFULL));
    igi2_wr32(addr + 4u, (uint32_t)(val >> 32));
}

uint8_t igi2_rd8(uint32_t addr) {
    uint8_t *p = g_guest_pages[(addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK];
    if (__builtin_expect(p != NULL, 1)) return p[addr & GUEST_PAGE_MASK];
    return igi2_rd8_slow(addr);
}

uint16_t igi2_rd16(uint32_t addr) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    uint8_t *p = g_guest_pages[(addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK];
    if (__builtin_expect(p != NULL && off <= GUEST_PAGE_SIZE - 2u, 1)) {
        return gm_le16_rd(p + off);
    }
    return igi2_rd16_slow(addr);
}

uint32_t igi2_rd32(uint32_t addr) {
    uint32_t idx = (addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
    uint32_t off = addr & GUEST_PAGE_MASK;
    uint8_t *p = g_guest_pages[idx];
    if (__builtin_expect(p != NULL && off <= GUEST_PAGE_SIZE - 4u, 1)) {
        if (g_page_ref[idx] < 2u) g_page_ref[idx] = 2u;
        return gm_le32_rd(p + off);
    }
    return igi2_rd32_slow(addr);
}

uint64_t igi2_rd64(uint32_t addr) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    uint8_t *p = g_guest_pages[(addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK];
    if (__builtin_expect(p != NULL && off <= GUEST_PAGE_SIZE - 8u, 1)) {
        uint64_t lo = (uint64_t)gm_le32_rd(p + off);
        uint64_t hi = (uint64_t)gm_le32_rd(p + off + 4u);
        return lo | (hi << 32);
    }
    return igi2_rd64_slow(addr);
}

void igi2_wr8(uint32_t addr, uint8_t val) {
    uint8_t *p = g_guest_pages[(addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK];
    if (__builtin_expect(p != NULL, 1)) {
        p[addr & GUEST_PAGE_MASK] = val;
        return;
    }
    igi2_wr8_slow(addr, val);
}

void igi2_wr16(uint32_t addr, uint16_t val) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    uint8_t *p = g_guest_pages[(addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK];
    if (__builtin_expect(p != NULL && off <= GUEST_PAGE_SIZE - 2u, 1)) {
        gm_le16_wr(p + off, val);
        return;
    }
    igi2_wr16_slow(addr, val);
}

void igi2_wr32(uint32_t addr, uint32_t val) {
    uint32_t idx = (addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK;
    uint32_t off = addr & GUEST_PAGE_MASK;
    uint8_t *p = g_guest_pages[idx];
    if (__builtin_expect(p != NULL && off <= GUEST_PAGE_SIZE - 4u, 1)) {
        if (g_page_ref[idx] < 2u) g_page_ref[idx] = 2u;
        gm_le32_wr(p + off, val);
        return;
    }
    igi2_wr32_slow(addr, val);
}

void igi2_wr64(uint32_t addr, uint64_t val) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    uint8_t *p = g_guest_pages[(addr >> GUEST_PAGE_SHIFT) & IGI2_VM_PAGE_MASK];
    if (__builtin_expect(p != NULL && off <= GUEST_PAGE_SIZE - 8u, 1)) {
        gm_le32_wr(p + off,      (uint32_t)(val & 0xFFFFFFFFULL));
        gm_le32_wr(p + off + 4u, (uint32_t)(val >> 32));
        return;
    }
    igi2_wr64_slow(addr, val);
}

/* Allocate huge buffers (>= 4 MB, like 56 MB sounds.res) top-down from 0x20000000 */
uint32_t guest_virt_alloc_top(uint32_t size) {
    if (size == 0u) size = 16u;
    uint32_t aligned = (size + 15u) & ~15u;
    if (aligned < size || aligned > (g_heap_top - g_heap_cursor)) {
        if (g_oom_virt_logged < 8u) {
            g_oom_virt_logged++;
            igi2_logf("MEM", "OOM_VIRT_TOP: size=0x%08X (avail=0x%08X heap=0x%08X..0x%08X)",
                      (unsigned)size, (unsigned)(g_heap_top - g_heap_cursor),
                      (unsigned)g_heap_cursor, (unsigned)g_heap_top);
        }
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
        if (g_oom_virt_logged < 8u) {
            g_oom_virt_logged++;
            igi2_logf("MEM", "OOM_VIRT: size=0x%08X exceeds gap (avail=0x%08X heap=0x%08X..0x%08X)",
                      (unsigned)size, (unsigned)(g_heap_top - g_heap_cursor),
                      (unsigned)g_heap_cursor, (unsigned)g_heap_top);
        }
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
