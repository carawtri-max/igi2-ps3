/*
 * shim/src/win32_stubs.c - Win32 API Shim for I.G.I.-2: Covert Strike (PS3)
 *
 * Includes:
 *   - Day-1 PS3 Case-Insensitive File Resolver + FindFirstFileA wildcard matcher
 *   - Exact MSVC 6.0 CRT startup (GetStringTypeW 4-arg fix, LCMapStringW, GetLocaleInfoA,
 *     GetEnvironmentStringsW, HeapSize/HeapReAlloc tracking)
 *   - CreateMutexA / Event / CriticalSection / TLS / Registry / File I/O
 *   - MessageBoxA/W logging directly to igi2_boot.log
 *   - Exact PS3 wall-clock QPC/QPF/timeGetTime/GetTickCount
 *   - USER32, GDI32, ADVAPI32, WINMM, OLE32, VERSION, WSOCK32, WININET, D3D8, DINPUT8
 */

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <ctype.h>
#include <dirent.h>
#include <sys/stat.h>

extern uint8_t  igi2_rd8(uint32_t addr);
extern uint16_t igi2_rd16(uint32_t addr);
extern uint32_t igi2_rd32(uint32_t addr);
extern void     igi2_wr8(uint32_t addr, uint8_t val);
extern void     igi2_wr16(uint32_t addr, uint16_t val);
extern void     igi2_wr32(uint32_t addr, uint32_t val);
extern uint32_t guest_virt_alloc(uint32_t size);
extern void guest_mem_release_range(uint32_t start_va, uint32_t end_va);
extern int  guest_virt_try_rewind(uint32_t va, uint32_t cap);
extern void guest_mem_zero(uint32_t va, uint32_t len);
extern uint8_t *g_guest_pages[];
extern uint8_t *guest_page_fault(uint32_t page_idx);
#define W32_GUEST_PAGE_SHIFT 20u
#define W32_GUEST_PAGE_SIZE  (1u << W32_GUEST_PAGE_SHIFT)
#define W32_GUEST_PAGE_MASK  511u

static uint64_t g_load_start_qpc  = 0u;
static uint64_t g_load_open_qpc   = 0u;
static uint64_t g_load_read_qpc   = 0u;
static uint64_t g_load_read_bytes = 0u;
static uint32_t g_load_open_cnt   = 0u;
static uint32_t g_load_read_cnt   = 0u;
static uint32_t g_load_seek_cnt   = 0u;
static int      g_load_prof_done  = 0;

extern void     guest_virt_free(uint32_t addr);

extern uint32_t d3d8_Direct3DCreate8(uint32_t sdk_ver);
extern uint32_t dinput8_DirectInput8Create(uint32_t hinst, uint32_t ver, uint32_t riid, uint32_t ppv, uint32_t unk);
extern uint16_t dinput8_get_vk_state(uint32_t vk);
extern void     dinput8_get_cursor_pos(int32_t *out_x, int32_t *out_y);
extern void     dinput8_set_cursor_pos(int32_t x, int32_t y);
extern uint64_t ps3_get_qpf(void);
extern uint64_t ps3_get_qpc(void);

/* ---- Virtual Gameplay Clock Clamp (Breaks 7x Fixed-Timestep Spiral of Death) ----
 * In 3D gameplay (draws >= 40), caps virtual QPC/GetTickCount/timeGetTime advance to
 * at most 36 ms per rendered Present frame so IGI 2 runs 1 sim tick (~14ms) instead of
 * 7-9 catch-up ticks (~100-125ms). Menus/intros/loading (draws < 40) stay 100% real-time. */
static uint64_t g_vclk_real_last = 0u;
static uint64_t g_vclk_virt_ns   = 0u;
static uint64_t g_vclk_budget_ns = 90000000ULL; /* v85: 90ms cap = 1.0x real-time down to 11.1 FPS (eliminates slow-mo jump/walk at 11.5 FPS) */
static int      g_vclk_clamp_on  = 0;

void win32_on_present(uint32_t frame_draws) {
    if (frame_draws >= 40u && !g_load_prof_done) {
        g_load_prof_done = 1;
        uint64_t qpf = ps3_get_qpf();
        if (qpf == 0u) qpf = 1u;
        uint64_t now = ps3_get_qpc();
        uint64_t tot_ms  = g_load_start_qpc ? ((now - g_load_start_qpc) * 1000ULL / qpf) : 0ULL;
        uint64_t open_ms = g_load_open_qpc * 1000ULL / qpf;
        uint64_t read_ms = g_load_read_qpc * 1000ULL / qpf;
        extern void igi2_logf(const char *tag, const char *fmt, ...);
        igi2_logf("LOAD_PROF", "boot->3D=%llums | CreateFile=%u(%llums) ReadFile=%u(%.1fMB,%llums) Seek=%u (v29 zero-copy)",
                  (unsigned long long)tot_ms, (unsigned)g_load_open_cnt, (unsigned long long)open_ms,
                  (unsigned)g_load_read_cnt, (double)g_load_read_bytes / (1024.0 * 1024.0),
                  (unsigned long long)read_ms, (unsigned)g_load_seek_cnt);
    }
    if (frame_draws >= 40u) {
        g_vclk_clamp_on  = 1;
        g_vclk_budget_ns = 90000000ULL; /* v85: 90 ms max virtual advance per 3D frame (1.0x real-time at 11.1+ FPS, zero slow-mo) */
    } else {
        g_vclk_clamp_on  = 0;
        g_vclk_budget_ns = 90000000ULL;
    }
}

static uint64_t win32_vclk_ns(void) {
    uint64_t now = ps3_get_qpc();
    if (g_vclk_real_last == 0u) {
        g_vclk_real_last = now;
        g_vclk_virt_ns   = 1000000000ULL; /* v73: boot-relative 1s base */
        return g_vclk_virt_ns;
    }
    uint64_t dt = (now > g_vclk_real_last) ? (now - g_vclk_real_last) : 0u;
    g_vclk_real_last = now;
    if (!g_vclk_clamp_on) {
        g_vclk_virt_ns += dt;
    } else if (dt > 0u && g_vclk_budget_ns > 0u) {
        uint64_t step = (dt < g_vclk_budget_ns) ? dt : g_vclk_budget_ns;
        g_vclk_virt_ns   += step;
        g_vclk_budget_ns -= step;
    }
    return g_vclk_virt_ns;
}

static uint32_t win32_vclk_ms(void) {
    return (uint32_t)(win32_vclk_ns() / 1000000ULL);
}

/* v73: Non-mutating virtual clock peek for dinput8.c (does not drain frame budget) */
uint32_t win32_peek_vclk_ms(void) {
    if (g_vclk_real_last == 0u) return win32_vclk_ms();
    uint64_t now = ps3_get_qpc();
    uint64_t dt  = (now > g_vclk_real_last) ? (now - g_vclk_real_last) : 0u;
    uint64_t add = !g_vclk_clamp_on ? dt : ((dt < g_vclk_budget_ns) ? dt : g_vclk_budget_ns);
    return (uint32_t)((g_vclk_virt_ns + add) / 1000000ULL);
}

uint32_t win32_get_vclk_ms(void) {
    return win32_vclk_ms();
}

extern void ps3_clean_exit(int code);
static int g_d3d8_started = 0;
extern uint32_t ps3_get_ticks_ms(void);
extern void     ps3_poll_input(void);

#define RD8(a)    igi2_rd8((uint32_t)(a))
#define RD16(a)   igi2_rd16((uint32_t)(a))
#define RD32(a)   igi2_rd32((uint32_t)(a))
#define WR8(a,v)  igi2_wr8((uint32_t)(a), (uint8_t)(v))
#define WR16(a,v) igi2_wr16((uint32_t)(a), (uint16_t)(v))
#define WR32(a,v) igi2_wr32((uint32_t)(a), (uint32_t)(v))

#define USRDIR_BASE "/dev_hdd0/game/IGI200000/USRDIR"
#define USRDIR_PC   "/dev_hdd0/game/IGI200000/USRDIR/pc"
#define BOOT_LOG    "/dev_hdd0/game/IGI200000/USRDIR/igi2_boot.log"

static uint32_t g_last_err = 0;

/* ---- MSVC6 CRT, TLS, Env, Heap & Handle State ---- */
#define MAX_TLS_SLOTS 64
static uint32_t g_tls_vals[MAX_TLS_SLOTS];
static uint8_t  g_tls_used[MAX_TLS_SLOTS];
static uint32_t g_env_va = 0;
static uint32_t g_cmdline_va = 0;
static uint32_t g_std_handles[3] = { 0x100u, 0x101u, 0x102u };
static uint32_t g_next_sync_handle = 0x55550001u;
static uint32_t g_main_hwnd = 0x00010001u;
static uint32_t g_main_hdc  = 0x00020001u;
static uint32_t g_wndproc_va = 0;

/* Dynamic O(1) hash-tracked + sorted coalescing free-list allocator over guest_virt_alloc().
 * Handles unlimited concurrent live allocations (IGI 2 M1 exceeds 80,000 live Mem_Alloc blocks)
 * with zero untracked leaks, O(1) free/size lookup, and O(log F) coalescing + cursor rewind. */
typedef struct {
    uint32_t va;    /* 0 = empty, 1 = tombstone, >= 0x1000 = live guest VA */
    uint32_t cap;   /* 16-byte aligned capacity */
    uint32_t sz;    /* requested size (for HeapSize / HeapReAlloc) */
} LiveRec;

typedef struct {
    uint32_t va;
    uint32_t cap;
} FreeRec;

static LiveRec *g_live = NULL;
static uint32_t g_live_cap = 0u;   /* power of 2 */
static uint32_t g_live_cnt = 0u;   /* active live blocks */
static uint32_t g_live_tomb = 0u;  /* tombstones */
static uint64_t g_live_bytes = 0u;

static FreeRec *g_free = NULL;
static uint32_t g_free_n = 0u;
static uint32_t g_free_cap = 0u;
static uint32_t g_free_max_cap = 0u;
static uint64_t g_free_bytes = 0u;
static uint32_t g_heap_reuse_cnt = 0u;
static uint32_t g_heap_oom_diag = 0u;

extern void igi2_logf(const char *tag, const char *fmt, ...);

static inline uint32_t heap_hash_va(uint32_t va) {
    uint32_t x = va >> 4;
    x ^= x >> 16;
    x *= 0x7FEB352Du;
    x ^= x >> 15;
    x *= 0x846CA68Bu;
    x ^= x >> 16;
    return x;
}

static int live_rehash(uint32_t new_cap) {
    LiveRec *nt = (LiveRec *)calloc((size_t)new_cap, sizeof(LiveRec));
    if (!nt) return 0;
    uint32_t mask = new_cap - 1u;
    if (g_live) {
        for (uint32_t i = 0u; i < g_live_cap; i++) {
            uint32_t va = g_live[i].va;
            if (va > 1u) {
                uint32_t h = heap_hash_va(va) & mask;
                while (nt[h].va != 0u) h = (h + 1u) & mask;
                nt[h] = g_live[i];
            }
        }
        free(g_live);
    }
    g_live = nt;
    g_live_cap = new_cap;
    g_live_tomb = 0u;
    return 1;
}

static void live_insert(uint32_t va, uint32_t cap, uint32_t sz) {
    if (g_live_cap == 0u) {
        if (!live_rehash(16384u)) return;
    } else if ((g_live_cnt + g_live_tomb + 1u) * 10u >= g_live_cap * 7u) {
        uint32_t next_cap = (g_live_cnt * 10u >= g_live_cap * 5u) ? (g_live_cap << 1) : g_live_cap;
        live_rehash(next_cap);
    }
    if (!g_live) return;
    uint32_t mask = g_live_cap - 1u;
    uint32_t h = heap_hash_va(va) & mask;
    uint32_t first_tomb = 0xFFFFFFFFu;
    for (;;) {
        uint32_t k = g_live[h].va;
        if (k == 0u) {
            uint32_t dst = (first_tomb != 0xFFFFFFFFu) ? first_tomb : h;
            if (first_tomb != 0xFFFFFFFFu && g_live_tomb > 0u) g_live_tomb--;
            g_live[dst].va  = va;
            g_live[dst].cap = cap;
            g_live[dst].sz  = sz;
            g_live_cnt++;
            g_live_bytes += (uint64_t)cap;
            return;
        }
        if (k == 1u && first_tomb == 0xFFFFFFFFu) {
            first_tomb = h;
        } else if (k == va) {
            g_live_bytes -= (uint64_t)g_live[h].cap;
            g_live[h].cap = cap;
            g_live[h].sz  = sz;
            g_live_bytes += (uint64_t)cap;
            return;
        }
        h = (h + 1u) & mask;
    }
}

static int live_remove(uint32_t va, uint32_t *out_cap) {
    if (!g_live || g_live_cap == 0u || va <= 1u) return 0;
    uint32_t mask = g_live_cap - 1u;
    uint32_t h = heap_hash_va(va) & mask;
    for (;;) {
        uint32_t k = g_live[h].va;
        if (k == 0u) return 0;
        if (k == va) {
            uint32_t cap = g_live[h].cap;
            g_live[h].va  = 1u;
            g_live[h].cap = 0u;
            g_live[h].sz  = 0u;
            if (g_live_cnt > 0u) g_live_cnt--;
            g_live_tomb++;
            if (g_live_bytes >= (uint64_t)cap) g_live_bytes -= (uint64_t)cap;
            else g_live_bytes = 0u;
            if (out_cap) *out_cap = cap;
            return 1;
        }
        h = (h + 1u) & mask;
    }
}

static uint32_t heap_get_size(uint32_t va) {
    if (!g_live || g_live_cap == 0u || va <= 1u) return 0x1000u;
    uint32_t mask = g_live_cap - 1u;
    uint32_t h = heap_hash_va(va) & mask;
    for (;;) {
        uint32_t k = g_live[h].va;
        if (k == 0u) return 0x1000u;
        if (k == va) return g_live[h].sz;
        h = (h + 1u) & mask;
    }
}

static int free_ensure_cap(uint32_t need) {
    if (need <= g_free_cap) return 1;
    uint32_t nc = g_free_cap ? (g_free_cap << 1) : 1024u;
    while (nc < need) nc <<= 1;
    FreeRec *nf = (FreeRec *)realloc(g_free, (size_t)nc * sizeof(FreeRec));
    if (!nf) return 0;
    g_free = nf;
    g_free_cap = nc;
    return 1;
}

uint32_t igi2_heap_alloc(uint32_t sz) {
    uint32_t req  = sz ? sz : 16u;
    uint32_t need = (req + 15u) & ~15u;
    if (need < req) return 0u;

    /* 1. Best-fit search in coalesced free list (O(1) skip when need > g_free_max_cap) */
    if (g_free_n > 0u && need <= g_free_max_cap) {
        int32_t best = -1;
        uint32_t best_cap = 0xFFFFFFFFu;
        uint32_t max_seen = 0u;
        for (uint32_t i = 0u; i < g_free_n; i++) {
            uint32_t c = g_free[i].cap;
            if (c > max_seen) max_seen = c;
            if (c >= need && c < best_cap) {
                best = (int32_t)i;
                best_cap = c;
                if (best_cap == need) break;
            }
        }
        if (best < 0) {
            g_free_max_cap = max_seen;
        } else {
            uint32_t va  = g_free[best].va;
            uint32_t cap = g_free[best].cap;
            uint32_t rem = cap - need;
            uint32_t give_cap = need;
            if (rem >= 64u) {
                g_free[best].va  = va + need;
                g_free[best].cap = rem;
            } else {
                give_cap = cap;
                uint32_t tail_n = g_free_n - (uint32_t)best - 1u;
                if (tail_n > 0u) {
                    memmove(&g_free[best], &g_free[best + 1], (size_t)tail_n * sizeof(FreeRec));
                }
                g_free_n--;
            }
            if (g_free_bytes >= (uint64_t)give_cap) g_free_bytes -= (uint64_t)give_cap;
            else g_free_bytes = 0u;
            live_insert(va, give_cap, req);
            g_heap_reuse_cnt++;
            return va;
        }
    }

    /* 2. Bump from LV2 sparse guest RAM */
    uint32_t va = guest_virt_alloc(need);
    if (!va) {
        if (g_heap_oom_diag < 4u) {
            g_heap_oom_diag++;
            igi2_logf("HEAP", "OOM_DIAG req=0x%X live=%u (%u MB) free=%u (%u MB, max=0x%X) reuse=%u",
                      (unsigned)need, (unsigned)g_live_cnt,
                      (unsigned)(g_live_bytes / (1024u * 1024u)),
                      (unsigned)g_free_n, (unsigned)(g_free_bytes / (1024u * 1024u)),
                      (unsigned)g_free_max_cap, (unsigned)g_heap_reuse_cnt);
        }
        return 0u;
    }
    live_insert(va, need, req);
    return va;
}

void igi2_heap_free(uint32_t va) {
    if (!va) return;
    uint32_t cap = 0u;
    if (!live_remove(va, &cap)) {
        guest_virt_free(va);
        return;
    }

    /* Binary search sorted g_free for insertion point */
    uint32_t lo = 0u, hi = g_free_n;
    while (lo < hi) {
        uint32_t mid = lo + ((hi - lo) >> 1);
        if (g_free[mid].va < va) lo = mid + 1u;
        else hi = mid;
    }
    uint32_t pos = lo;

    int merge_left  = (pos > 0u && (g_free[pos - 1u].va + g_free[pos - 1u].cap == va));
    int merge_right = (pos < g_free_n && (va + cap == g_free[pos].va));

    uint32_t m_va  = merge_left  ? g_free[pos - 1u].va : va;
    uint32_t m_cap = cap
                   + (merge_left  ? g_free[pos - 1u].cap : 0u)
                   + (merge_right ? g_free[pos].cap      : 0u);

    /* If the coalesced block borders a virtual heap cursor, rewind it immediately */
    if (guest_virt_try_rewind(m_va, m_cap)) {
        uint32_t sub = (merge_left ? g_free[pos - 1u].cap : 0u)
                     + (merge_right ? g_free[pos].cap : 0u);
        if (g_free_bytes >= (uint64_t)sub) g_free_bytes -= (uint64_t)sub;
        else g_free_bytes = 0u;
        if (merge_left && merge_right) {
            uint32_t tail_n = g_free_n - (pos + 1u);
            if (tail_n > 0u) {
                memmove(&g_free[pos - 1u], &g_free[pos + 1u], (size_t)tail_n * sizeof(FreeRec));
            }
            g_free_n -= 2u;
        } else if (merge_left) {
            uint32_t tail_n = g_free_n - pos;
            if (tail_n > 0u) {
                memmove(&g_free[pos - 1u], &g_free[pos], (size_t)tail_n * sizeof(FreeRec));
            }
            g_free_n -= 1u;
        } else if (merge_right) {
            uint32_t tail_n = g_free_n - (pos + 1u);
            if (tail_n > 0u) {
                memmove(&g_free[pos], &g_free[pos + 1u], (size_t)tail_n * sizeof(FreeRec));
            }
            g_free_n -= 1u;
        }
        return;
    }

    if (merge_left && merge_right) {
        g_free[pos - 1u].cap = m_cap;
        uint32_t tail_n = g_free_n - (pos + 1u);
        if (tail_n > 0u) {
            memmove(&g_free[pos], &g_free[pos + 1u], (size_t)tail_n * sizeof(FreeRec));
        }
        g_free_n--;
    } else if (merge_left) {
        g_free[pos - 1u].cap = m_cap;
    } else if (merge_right) {
        g_free[pos].va  = m_va;
        g_free[pos].cap = m_cap;
    } else {
        if (!free_ensure_cap(g_free_n + 1u)) return;
        uint32_t tail_n = g_free_n - pos;
        if (tail_n > 0u) {
            memmove(&g_free[pos + 1u], &g_free[pos], (size_t)tail_n * sizeof(FreeRec));
        }
        g_free[pos].va  = m_va;
        g_free[pos].cap = m_cap;
        g_free_n++;
    }

    g_free_bytes += (uint64_t)cap;
    if (m_cap > g_free_max_cap) g_free_max_cap = m_cap;
    if (m_cap >= 0x100000u) {
        guest_mem_release_range(m_va, m_va + m_cap);
    }
}

static uint32_t heap_alloc_tracked(uint32_t flags, uint32_t sz) {
    uint32_t alloc_sz = sz ? sz : 16u;
    uint32_t va = igi2_heap_alloc(alloc_sz);
    if (!va) return 0u;
    if (flags & 0x00000008u) { /* HEAP_ZERO_MEMORY */
        guest_mem_zero(va, alloc_sz);
    }
    return va;
}

static uint32_t heap_realloc_tracked(uint32_t flags, uint32_t old_va, uint32_t new_sz) {
    uint32_t old_sz = old_va ? heap_get_size(old_va) : 0u;
    uint32_t new_va = heap_alloc_tracked(flags, new_sz);
    if (!new_va) return 0u;
    uint32_t cp = old_sz < new_sz ? old_sz : new_sz;
    for (uint32_t i = 0; i < cp; i++) WR8(new_va + i, RD8(old_va + i));
    if (old_va) igi2_heap_free(old_va);
    return new_va;
}

/* ---- Guest String Helpers ---- */
static void rd_cstr(uint32_t addr, char *out, size_t max_len) {
    if (!addr || max_len == 0) { if (max_len) out[0] = 0; return; }
    size_t i = 0;
    while (i + 1 < max_len) {
        uint8_t c = RD8(addr + (uint32_t)i);
        out[i] = (char)c;
        if (!c) return;
        i++;
    }
    out[max_len - 1] = 0;
}

static void wr_cstr(uint32_t addr, const char *s, size_t max_len) {
    if (!addr || max_len == 0) return;
    size_t i = 0;
    while (i + 1 < max_len && s[i]) {
        WR8(addr + (uint32_t)i, (uint8_t)s[i]);
        i++;
    }
    WR8(addr + (uint32_t)i, 0);
}

static void wr_u64(uint32_t addr, uint64_t v) {
    WR32(addr,      (uint32_t)(v & 0xFFFFFFFFu));
    WR32(addr + 4u, (uint32_t)(v >> 32));
}

static int ci_cmp(const char *a, const char *b) {
    while (*a && *b) {
        int ca = tolower((unsigned char)*a);
        int cb = tolower((unsigned char)*b);
        if (ca != cb) return ca - cb;
        a++; b++;
    }
    return tolower((unsigned char)*a) - tolower((unsigned char)*b);
}

static int ci_ncmp(const char *a, const char *b, size_t n) {
    for (size_t i = 0; i < n; i++) {
        int ca = tolower((unsigned char)a[i]);
        int cb = tolower((unsigned char)b[i]);
        if (ca != cb || !ca) return ca - cb;
    }
    return 0;
}

static int ci_wildmatch(const char *pat, const char *str) {
    if (strcmp(pat, "*.*") == 0 || strcmp(pat, "*") == 0) return 1;
    while (*pat) {
        if (*pat == '*') {
            while (*pat == '*') pat++;
            if (!*pat) return 1;
            while (*str) {
                if (ci_wildmatch(pat, str)) return 1;
                str++;
            }
            return 0;
        } else if (*pat == '?') {
            if (!*str) return 0;
            pat++; str++;
        } else {
            if (tolower((unsigned char)*pat) != tolower((unsigned char)*str)) return 0;
            pat++; str++;
        }
    }
    return *str == 0;
}

static uint32_t g_fs_log_count = 0;

extern void igi2_logf(const char *tag, const char *fmt, ...);

static void boot_log(const char *msg, const char *arg) {
    igi2_logf("IGI2", "%s %s", msg, arg ? arg : "");
}

static void fs_log(const char *op, const char *wname, const char *resolved, int ok) {
    g_fs_log_count++;
    /* v70: Cap FS log to first 15 calls to avoid hundreds of mid-load HDD flushes */
    if (g_fs_log_count <= 15u) {
        igi2_logf("FS", "#%u %s \"%s\" -> %s (%s)",
                  (unsigned)g_fs_log_count, op, wname ? wname : "",
                  resolved ? resolved : "-", ok ? "OK" : "MISS");
    }
}

/* ---- Case-Insensitive Path Resolver ---- */
static void normalize_win_rel(const char *win_path, char *out_rel, size_t max_len) {
    char tmp[512];
    size_t n = 0;
    for (size_t i = 0; win_path[i] && n + 1 < sizeof(tmp); i++) {
        tmp[n++] = (win_path[i] == '\\') ? '/' : win_path[i];
    }
    tmp[n] = 0;

    const char *p = tmp;
    if (ci_ncmp(p, "LOCAL:", 6) == 0)       p += 6;
    else if (ci_ncmp(p, "COMMON:", 7) == 0) p += 7;
    else if (p[0] && p[1] == ':')           p += 2;
    while (*p == '/' || (p[0] == '.' && p[1] == '/')) {
        if (*p == '/') p++;
        else p += 2;
    }
    if (ci_ncmp(p, "igi2/", 5) == 0) p += 5;
    if (ci_ncmp(p, "pc/", 3) == 0)   p += 3;

    snprintf(out_rel, max_len, "%.*s", (int)(max_len - 1), p);
}

#define PATH_CACHE_SIZE 512u
typedef struct {
    uint32_t hash;
    int      valid;
    int      found;
    char     key[256];
    char     val[384];
} PathCacheEntry;
static PathCacheEntry g_path_cache[PATH_CACHE_SIZE];

static uint32_t ci_path_hash(const char *s) {
    uint32_t h = 2166136261u;
    for (; *s; s++) {
        h ^= (uint32_t)(unsigned char)tolower((unsigned char)*s);
        h *= 16777619u;
    }
    return h ? h : 1u;
}

static int resolve_ci_under(const char *root, const char *rel, char *out_abs, size_t max_len, int for_write) {
    char cur[512];
    snprintf(cur, sizeof(cur), "%.*s", (int)(sizeof(cur) - 1), root);
    if (!rel[0]) {
        snprintf(out_abs, max_len, "%.*s", (int)(max_len - 1), cur);
        return 1;
    }

    char copy[512];
    snprintf(copy, sizeof(copy), "%.*s", (int)(sizeof(copy) - 1), rel);
    char *tok = copy;
    while (*tok) {
        while (*tok == '/') tok++;
        if (!*tok) break;
        char *slash = strchr(tok, '/');
        if (slash) *slash = 0;
        int is_last = (slash == NULL);

        char exact[1024];
        snprintf(exact, sizeof(exact), "%.480s/%.255s", cur, tok);
        struct stat st;
        if (stat(exact, &st) == 0) {
            snprintf(cur, sizeof(cur), "%.*s", (int)(sizeof(cur) - 1), exact);
        } else {
            DIR *d = opendir(cur);
            int found = 0;
            if (d) {
                struct dirent *de;
                while ((de = readdir(d)) != NULL) {
                    if (ci_cmp(de->d_name, tok) == 0) {
                        snprintf(exact, sizeof(exact), "%.480s/%.255s", cur, de->d_name);
                        snprintf(cur, sizeof(cur), "%.*s", (int)(sizeof(cur) - 1), exact);
                        found = 1;
                        break;
                    }
                }
                closedir(d);
            }
            if (!found) {
                if (for_write && is_last) {
                    snprintf(out_abs, max_len, "%.350s/%.150s", cur, tok);
                    return 1;
                }
                return 0;
            }
        }
        if (!slash) break;
        tok = slash + 1;
    }
    snprintf(out_abs, max_len, "%.*s", (int)(max_len - 1), cur);
    return 1;
}

static int resolve_ps3_path(const char *win_path, char *out_abs, size_t max_len, int for_write) {
    char rel[512];
    normalize_win_rel(win_path, rel, sizeof(rel));
    size_t rlen = strlen(rel);
    if (!for_write && rlen < sizeof(g_path_cache[0].key)) {
        uint32_t h = ci_path_hash(rel);
        uint32_t idx = h & (PATH_CACHE_SIZE - 1u);
        PathCacheEntry *e = &g_path_cache[idx];
        if (e->valid && e->hash == h && ci_cmp(e->key, rel) == 0) {
            snprintf(out_abs, max_len, "%.*s", (int)(max_len - 1), e->val);
            return e->found;
        }
        int ok = resolve_ci_under(USRDIR_PC, rel, out_abs, max_len, 0);
        if (!ok) ok = resolve_ci_under(USRDIR_BASE, rel, out_abs, max_len, 0);
        if (!ok) snprintf(out_abs, max_len, "%.120s/%.380s", USRDIR_PC, rel);
        /* v69: Only cache positive hits so newly created saves/dirs are never shadowed by stale misses */
        if (ok) {
            e->hash = h; e->valid = 1; e->found = 1;
            snprintf(e->key, sizeof(e->key), "%.*s", (int)(sizeof(e->key) - 1), rel);
            snprintf(e->val, sizeof(e->val), "%.*s", (int)(sizeof(e->val) - 1), out_abs);
        }
        return ok;
    }
    if (resolve_ci_under(USRDIR_PC, rel, out_abs, max_len, for_write)) return 1;
    if (resolve_ci_under(USRDIR_BASE, rel, out_abs, max_len, for_write)) return 1;
    snprintf(out_abs, max_len, "%.120s/%.380s", USRDIR_PC, rel);
    return 0;
}

static uint32_t g_pcache_gen = 1u;
static void path_cache_invalidate(void) {
    memset(g_path_cache, 0, sizeof(g_path_cache));
    g_pcache_gen++;
}

/* ---- File Handle Table ---- */
#define MAX_FILES 256
#define MAX_FINDS 64
#define FILE_HANDLE_BASE 0x1000u
#define FIND_HANDLE_BASE 0x2000u

static FILE *g_files[MAX_FILES];
static uint64_t g_file_ft[MAX_FILES];
#define MAP_HANDLE_BASE 0x22000000u
#define MAX_MAPS 64
static uint32_t g_map_hfile[MAX_MAPS];

typedef struct {
    int  used;
    DIR *dir;
    char dir_path[512];
    char pat[128];
} FindSlot;

static FindSlot g_finds[MAX_FINDS];

static uint32_t win32_create_file(uint32_t lpFileName, uint32_t dwAccess, uint32_t dwCreate) {
    char wname[512], ps3_path[512];
    rd_cstr(lpFileName, wname, sizeof(wname));
    int want_write = (dwAccess & 0x40000000u) != 0u || dwCreate == 2u || dwCreate == 4u || dwCreate == 5u;
    typedef struct { uint32_t hash; uint32_t gen; char win[160]; char ps3[224]; } PathCacheEntry;
    static PathCacheEntry s_pcache[256];
    int exists = 0;
    int cached_hit = 0;
    uint32_t h = 2166136261u;
    size_t wlen = strlen(wname);
    if (!want_write && wlen > 0u && wlen < sizeof(s_pcache[0].win)) {
        for (size_t k = 0; k < wlen; k++) {
            uint8_t ch = (uint8_t)wname[k];
            if (ch >= 'A' && ch <= 'Z') ch = (uint8_t)(ch + 32u);
            h = (h ^ ch) * 16777619u;
        }
        PathCacheEntry *ce = &s_pcache[h & 255u];
        if (ce->gen == g_pcache_gen && ce->hash == h && ce->win[0] && ci_cmp(ce->win, wname) == 0) {
            snprintf(ps3_path, sizeof(ps3_path), "%s", ce->ps3);
            exists = 1;
            cached_hit = 1;
        }
    }
    if (!cached_hit) {
        exists = resolve_ps3_path(wname, ps3_path, sizeof(ps3_path), want_write);
        if (exists && !want_write && wlen > 0u && wlen < sizeof(s_pcache[0].win) &&
            strlen(ps3_path) < sizeof(s_pcache[0].ps3)) {
            PathCacheEntry *ce = &s_pcache[h & 255u];
            ce->hash = h;
            ce->gen  = g_pcache_gen;
            snprintf(ce->win, sizeof(ce->win), "%s", wname);
            snprintf(ce->ps3, sizeof(ce->ps3), "%s", ps3_path);
        }
    }

    const char *mode = "rb";
    if (want_write) {
        mode = (dwCreate == 2u || dwCreate == 5u || !exists) ? "wb+" : "rb+";
        path_cache_invalidate();
    }
    FILE *fp = fopen(ps3_path, mode);
    if (fp && !want_write) {
        setvbuf(fp, NULL, _IOFBF, 32768u); /* v73: 32KB buffer (8MB vs 64MB worst-case RAM) */
    }
    fs_log("CreateFileA", wname, ps3_path, fp != NULL);
    if (!fp) {
        g_last_err = 2u; /* ERROR_FILE_NOT_FOUND */
        { static uint32_t s_miss_log = 0u; if (s_miss_log < 20u) { s_miss_log++; boot_log("MISS:", wname); } }
        return 0xFFFFFFFFu;
    }
    for (int i = 0; i < MAX_FILES; i++) {
        if (!g_files[i]) {
            struct stat st;
            uint64_t ft = 126890000000000000ULL; /* ~2003-01-01 fallback */
            if (stat(ps3_path, &st) == 0) {
#if defined(__PS3__) || defined(__lv2ppu__)
                ft = ((uint64_t)st.st_mtim.tv_sec * 10000000ULL) + 116444736000000000ULL;
#else
                ft = ((uint64_t)st.st_mtime * 10000000ULL) + 116444736000000000ULL;
#endif
            }
            g_files[i] = fp;
            g_file_ft[i] = ft;
            g_last_err = 0u;
            return FILE_HANDLE_BASE + (uint32_t)i;
        }
    }
    fclose(fp);
    return 0xFFFFFFFFu;
}

static void fill_find_data(uint32_t lpFindData, const char *name, const char *full_dir) {
    char full[768];
    snprintf(full, sizeof(full), "%.480s/%.255s", full_dir, name);
    struct stat st;
    uint32_t attrs = 0x80u;
    uint32_t sz = 0u;
    uint64_t ft = 126890000000000000ULL;
    if (stat(full, &st) == 0) {
        if (S_ISDIR(st.st_mode)) attrs = 0x10u;
        else sz = (uint32_t)st.st_size;
#if defined(__PS3__) || defined(__lv2ppu__)
        ft = ((uint64_t)st.st_mtim.tv_sec * 10000000ULL) + 116444736000000000ULL;
#else
        ft = ((uint64_t)st.st_mtime * 10000000ULL) + 116444736000000000ULL;
#endif
    }
    guest_mem_zero(lpFindData, 320u);
    WR32(lpFindData +  0u, attrs);
    WR32(lpFindData + 20u, (uint32_t)(ft & 0xFFFFFFFFu));
    WR32(lpFindData + 24u, (uint32_t)(ft >> 32));
    WR32(lpFindData + 32u, sz);
    wr_cstr(lpFindData + 44u, name, 260u);
}

static uint32_t win32_find_first(uint32_t lpPattern, uint32_t lpFindData) {
    char wpat[512], rel[512], dir_abs[512];
    rd_cstr(lpPattern, wpat, sizeof(wpat));
    normalize_win_rel(wpat, rel, sizeof(rel));

    char *slash = strrchr(rel, '/');
    const char *pat = slash ? (slash + 1) : rel;
    char rel_dir[512];
    if (slash) {
        size_t dl = (size_t)(slash - rel);
        if (dl >= sizeof(rel_dir)) dl = sizeof(rel_dir) - 1;
        memcpy(rel_dir, rel, dl);
        rel_dir[dl] = 0;
    } else {
        rel_dir[0] = 0;
    }

    if (!resolve_ps3_path(rel_dir, dir_abs, sizeof(dir_abs), 0)) {
        fs_log("FindFirstFileA", wpat, rel_dir, 0);
        g_last_err = 2u;
        return 0xFFFFFFFFu;
    }

    DIR *d = opendir(dir_abs);
    if (!d) { fs_log("FindFirstFileA", wpat, dir_abs, 0); g_last_err = 2u; return 0xFFFFFFFFu; }
    fs_log("FindFirstFileA", wpat, dir_abs, 1);

    struct dirent *de;
    while ((de = readdir(d)) != NULL) {
        if (strcmp(de->d_name, ".") == 0 || strcmp(de->d_name, "..") == 0) continue;
        if (ci_wildmatch(pat, de->d_name)) {
            for (int i = 0; i < MAX_FINDS; i++) {
                if (!g_finds[i].used) {
                    g_finds[i].used = 1;
                    g_finds[i].dir = d;
                    snprintf(g_finds[i].dir_path, sizeof(g_finds[i].dir_path), "%.*s", (int)(sizeof(g_finds[i].dir_path) - 1), dir_abs);
                    snprintf(g_finds[i].pat, sizeof(g_finds[i].pat), "%.*s", (int)(sizeof(g_finds[i].pat) - 1), pat);
                    fill_find_data(lpFindData, de->d_name, dir_abs);
                    return FIND_HANDLE_BASE + (uint32_t)i;
                }
            }
            break;
        }
    }
    closedir(d);
    g_last_err = 18u;
    return 0xFFFFFFFFu;
}

static uint32_t win32_find_next(uint32_t hFind, uint32_t lpFindData) {
    if (hFind < FIND_HANDLE_BASE) return 0u;
    uint32_t idx = hFind - FIND_HANDLE_BASE;
    if (idx >= MAX_FINDS || !g_finds[idx].used) return 0u;
    struct dirent *de;
    while ((de = readdir(g_finds[idx].dir)) != NULL) {
        if (strcmp(de->d_name, ".") == 0 || strcmp(de->d_name, "..") == 0) continue;
        if (ci_wildmatch(g_finds[idx].pat, de->d_name)) {
            fill_find_data(lpFindData, de->d_name, g_finds[idx].dir_path);
            return 1u;
        }
    }
    g_last_err = 18u;
    return 0u;
}

static uint16_t win32_ctype1(unsigned int ch) {
    uint16_t m = 0u;
    if (ch > 0xFFu) return 0u;
    if (ch >= 'A' && ch <= 'Z') m |= 0x0001u | 0x0100u; /* C1_UPPER | C1_ALPHA */
    if (ch >= 'a' && ch <= 'z') m |= 0x0002u | 0x0100u; /* C1_LOWER | C1_ALPHA */
    if (ch >= '0' && ch <= '9') m |= 0x0004u | 0x0080u; /* C1_DIGIT | C1_XDIGIT */
    if ((ch >= 'A' && ch <= 'F') || (ch >= 'a' && ch <= 'f')) m |= 0x0080u; /* C1_XDIGIT */
    if (ch == ' ' || ch == '\t') m |= 0x0040u;          /* C1_BLANK */
    if (ch == ' ' || (ch >= 0x09u && ch <= 0x0Du)) m |= 0x0008u; /* C1_SPACE */
    if (ch < 0x20u || ch == 0x7Fu) m |= 0x0020u;        /* C1_CNTRL */
    if (ch >= 0x21u && ch <= 0x7Eu && !(m & (0x0100u | 0x0004u))) m |= 0x0010u; /* C1_PUNCT */
    return m;
}

int win32_dispatch(const char *dll, const char *name, uint32_t *io_esp, uint32_t *out_eax) {
    uint32_t esp = *io_esp;
    /* v75: Fast-path hottest per-frame Win32 APIs before 6x stack reads and 249-strcmp chain */
    if (name && name[0] == 'P' && strcmp(name, "PeekMessageA") == 0) {
        static int s_pm_logged_fast = 0;
        if (!s_pm_logged_fast) { s_pm_logged_fast = 1; boot_log("LOOP:", "First PeekMessageA entered"); }
        ps3_poll_input();
        *out_eax = 0u; *io_esp += 24u; return 1;
    }
    if (name && name[0] == 'Q' && strcmp(name, "QueryPerformanceCounter") == 0) {
        uint32_t p = RD32(esp + 4u);
        if (p) wr_u64(p, win32_vclk_ns());
        *out_eax = 1u; *io_esp += 8u; return 1;
    }
    if (name && name[0] == 't' && strcmp(name, "timeGetTime") == 0) {
        *out_eax = win32_vclk_ms(); *io_esp += 4u; return 1;
    }
    if (name && name[0] == 'G' && strcmp(name, "GetTickCount") == 0) {
        *out_eax = win32_vclk_ms(); *io_esp += 4u; return 1;
    }
    if (name && (name[0] == 'E' || name[0] == 'L') &&
        (strcmp(name, "EnterCriticalSection") == 0 || strcmp(name, "LeaveCriticalSection") == 0)) {
        *io_esp += 8u; return 1;
    }
    uint32_t a1 = RD32(esp + 4u), a2 = RD32(esp + 8u), a3 = RD32(esp + 12u), a4 = RD32(esp + 16u);
    uint32_t a5 = RD32(esp + 20u), a6 = RD32(esp + 24u);

    if (ci_cmp(dll, "KERNEL32.dll") == 0) {
        /* ---- Version & Startup ---- */
        if (strcmp(name, "GetVersion") == 0)          { *out_eax = 0x0A280105u; *io_esp += 4u; return 1; }
        if (strcmp(name, "GetVersionExA") == 0) {
            if (a1) { WR32(a1+4u, 5u); WR32(a1+8u, 1u); WR32(a1+12u, 2600u); WR32(a1+16u, 2u); }
            *out_eax = 1u; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "GetStartupInfoA") == 0) {
            if (a1) { for (uint32_t i = 0; i < 68u; i += 4u) WR32(a1 + i, 0u); WR32(a1, 68u); }
            *io_esp += 8u; return 1;
        }
        if (strcmp(name, "GetCommandLineA") == 0) {
            if (!g_cmdline_va) {
                g_cmdline_va = guest_virt_alloc(64u);
                wr_cstr(g_cmdline_va, "igi2.exe", 64u);
            }
            *out_eax = g_cmdline_va; *io_esp += 4u; return 1;
        }
        if (strcmp(name, "GetEnvironmentStrings") == 0 || strcmp(name, "GetEnvironmentStringsA") == 0) {
            if (!g_env_va) {
                g_env_va = guest_virt_alloc(64u);
                wr_cstr(g_env_va, "PATH=C:\\IGI2\\pc", 32u);
                WR8(g_env_va + 18u, 0u);
            }
            *out_eax = g_env_va; *io_esp += 4u; return 1;
        }
        if (strcmp(name, "GetEnvironmentStringsW") == 0) {
            *out_eax = 0u; *io_esp += 4u; return 1;
        }
        if (strcmp(name, "FreeEnvironmentStringsA") == 0 || strcmp(name, "FreeEnvironmentStringsW") == 0) {
            *out_eax = 1u; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "GetEnvironmentVariableA") == 0) { *out_eax = 0u; *io_esp += 16u; return 1; }
        if (strcmp(name, "GetACP") == 0 || strcmp(name, "GetOEMCP") == 0) { *out_eax = 1252u; *io_esp += 4u; return 1; }
        if (strcmp(name, "GetCPInfo") == 0) {
            if (a2) { WR32(a2, 1u); WR8(a2+4u, '?'); WR8(a2+5u, 0u); }
            *out_eax = 1u; *io_esp += 12u; return 1;
        }
        if (strcmp(name, "GetStringTypeA") == 0) {
            int32_t cnt = (int32_t)a4;
            if (cnt < 0 && a3) {
                cnt = 0;
                while (cnt < 65535 && RD8(a3 + (uint32_t)cnt) != 0) cnt++;
                cnt++;
            }
            if (a3 && a5 && cnt > 0 && cnt < 65536) {
                for (int32_t i = 0; i < cnt; i++) {
                    uint8_t ch = RD8(a3 + (uint32_t)i);
                    uint16_t v = (a2 == 1u) ? win32_ctype1(ch) : 0u;
                    WR16(a5 + (uint32_t)i * 2u, v);
                }
            }
            *out_eax = 1u; *io_esp += 24u; return 1;
        }
        if (strcmp(name, "GetStringTypeW") == 0) {
            int32_t cnt = (int32_t)a3;
            if (cnt < 0 && a2) {
                cnt = 0;
                while (cnt < 65535 && RD16(a2 + (uint32_t)cnt * 2u) != 0) cnt++;
                cnt++;
            }
            if (a2 && a4 && cnt > 0 && cnt < 65536) {
                for (int32_t i = 0; i < cnt; i++) {
                    uint16_t ch = RD16(a2 + (uint32_t)i * 2u);
                    uint16_t v = (a1 == 1u) ? win32_ctype1(ch) : 0u;
                    WR16(a4 + (uint32_t)i * 2u, v);
                }
            }
            *out_eax = 1u; *io_esp += 20u; return 1;
        }
        if (strcmp(name, "LCMapStringA") == 0) {
            int32_t cnt = (int32_t)a4;
            if (cnt < 0 && a3) {
                cnt = 0;
                while (cnt < 65535 && RD8(a3 + (uint32_t)cnt) != 0) cnt++;
                cnt++;
            }
            if (!a3 || cnt <= 0 || cnt > 65536) {
                *out_eax = 0u;
            } else if (a6 == 0u) {
                *out_eax = (uint32_t)cnt;
            } else if (a5) {
                uint32_t n = ((uint32_t)cnt < a6) ? (uint32_t)cnt : a6;
                for (uint32_t i = 0; i < n; i++) {
                    uint8_t ch = RD8(a3 + i);
                    if (a2 & 0x0100u) ch = (uint8_t)tolower(ch);      /* LCMAP_LOWERCASE */
                    else if (a2 & 0x0200u) ch = (uint8_t)toupper(ch); /* LCMAP_UPPERCASE */
                    WR8(a5 + i, ch);
                }
                *out_eax = n;
            } else {
                *out_eax = 0u;
            }
            *io_esp += 28u; return 1;
        }
        if (strcmp(name, "LCMapStringW") == 0) {
            int32_t cnt = (int32_t)a4;
            if (cnt < 0 && a3) {
                cnt = 0;
                while (cnt < 65535 && RD16(a3 + (uint32_t)cnt * 2u) != 0) cnt++;
                cnt++;
            }
            if (!a3 || cnt <= 0 || cnt > 65536) {
                *out_eax = 0u;
            } else if (a6 == 0u) {
                *out_eax = (uint32_t)cnt;
            } else if (a5) {
                uint32_t n = ((uint32_t)cnt < a6) ? (uint32_t)cnt : a6;
                for (uint32_t i = 0; i < n; i++) {
                    uint16_t ch = RD16(a3 + i * 2u);
                    if (ch < 128u) {
                        if (a2 & 0x0100u) ch = (uint16_t)tolower((int)ch);
                        else if (a2 & 0x0200u) ch = (uint16_t)toupper((int)ch);
                    }
                    WR16(a5 + i * 2u, ch);
                }
                *out_eax = n;
            } else {
                *out_eax = 0u;
            }
            *io_esp += 28u; return 1;
        }
        if (strcmp(name, "GetLocaleInfoA") == 0) {
            const char *val = "1252";
            uint32_t need = 5u;
            if (a4 == 0u) {
                *out_eax = need;
            } else if (a3) {
                wr_cstr(a3, val, a4);
                *out_eax = (a4 < need) ? a4 : need;
            } else {
                *out_eax = 0u;
            }
            *io_esp += 20u; return 1;
        }
        if (strcmp(name, "GetLocaleInfoW") == 0) {
            const char *val = "1252";
            uint32_t need = 5u;
            if (a4 == 0u) {
                *out_eax = need;
            } else if (a3) {
                uint32_t n = (a4 < need) ? a4 : need;
                for (uint32_t i = 0; i < n; i++) WR16(a3 + i * 2u, (uint16_t)(uint8_t)val[i]);
                *out_eax = n;
            } else {
                *out_eax = 0u;
            }
            *io_esp += 20u; return 1;
        }
        if (strcmp(name, "MultiByteToWideChar") == 0) {
            int32_t cnt = (int32_t)a4;
            if (cnt < 0 && a3) {
                cnt = 0;
                while (cnt < 65535 && RD8(a3 + (uint32_t)cnt) != 0) cnt++;
                cnt++;
            }
            if (!a3 || cnt <= 0 || cnt > 65536) {
                *out_eax = 0u;
            } else if (a6 == 0u) {
                *out_eax = (uint32_t)cnt;
            } else if (a5) {
                uint32_t n = ((uint32_t)cnt < a6) ? (uint32_t)cnt : a6;
                for (uint32_t i = 0; i < n; i++) WR16(a5 + i * 2u, (uint16_t)RD8(a3 + i));
                *out_eax = n;
            } else {
                *out_eax = 0u;
            }
            *io_esp += 28u; return 1;
        }
        if (strcmp(name, "WideCharToMultiByte") == 0) {
            int32_t cnt = (int32_t)a4;
            if (cnt < 0 && a3) {
                cnt = 0;
                while (cnt < 65535 && RD16(a3 + (uint32_t)cnt * 2u) != 0) cnt++;
                cnt++;
            }
            if (!a3 || cnt <= 0 || cnt > 65536) {
                *out_eax = 0u;
            } else if (a6 == 0u) {
                *out_eax = (uint32_t)cnt;
            } else if (a5) {
                uint32_t n = ((uint32_t)cnt < a6) ? (uint32_t)cnt : a6;
                for (uint32_t i = 0; i < n; i++) {
                    uint16_t wc = RD16(a3 + i * 2u);
                    WR8(a5 + i, (wc < 256u) ? (uint8_t)wc : (uint8_t)'?');
                }
                *out_eax = n;
            } else {
                *out_eax = 0u;
            }
            *io_esp += 36u; return 1;
        }
        if (strcmp(name, "IsValidCodePage") == 0)     { *out_eax = 1u; *io_esp += 8u;  return 1; }
        if (strcmp(name, "IsValidLocale") == 0)       { *out_eax = 1u; *io_esp += 12u; return 1; }
        if (strcmp(name, "GetUserDefaultLCID") == 0 || strcmp(name, "GetSystemDefaultLCID") == 0) {
            *out_eax = 0x0409u; *io_esp += 4u; return 1;
        }

        /* ---- Std Handles & Errors ---- */
        if (strcmp(name, "GetStdHandle") == 0) {
            uint32_t idx = (a1 == 0xFFFFFFF6u) ? 0u : (a1 == 0xFFFFFFF5u ? 1u : 2u);
            *out_eax = g_std_handles[idx]; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "SetHandleCount") == 0)      { *out_eax = a1 ? a1 : 32u; *io_esp += 8u; return 1; }
        if (strcmp(name, "GetFileType") == 0)         { *out_eax = (a1 >= 0x100u && a1 <= 0x102u) ? 2u : 1u; *io_esp += 8u; return 1; }
        if (strcmp(name, "GetLastError") == 0)        { *out_eax = g_last_err; *io_esp += 4u; return 1; }
        if (strcmp(name, "SetLastError") == 0)        { g_last_err = a1; *io_esp += 8u; return 1; }
        if (strcmp(name, "SetUnhandledExceptionFilter") == 0) { *out_eax = 0u; *io_esp += 8u; return 1; }
        if (strcmp(name, "UnhandledExceptionFilter") == 0)    { *out_eax = 1u; *io_esp += 8u; return 1; }
        if (strcmp(name, "OutputDebugStringA") == 0) {
            char msg[256]; rd_cstr(a1, msg, sizeof(msg)); boot_log("DBG:", msg);
            *io_esp += 8u; return 1;
        }
        if (strcmp(name, "IsDebuggerPresent") == 0)   { *out_eax = 0u; *io_esp += 4u; return 1; }
        if (strcmp(name, "ExitProcess") == 0 || strcmp(name, "TerminateProcess") == 0) {
            boot_log("EXIT:", name);
            if (g_d3d8_started) {
                ps3_clean_exit((int)a1);
            }
            *out_eax = 0u;
            *io_esp += (strcmp(name, "ExitProcess") == 0) ? 8u : 12u;
            return 1;
        }

        /* ---- Heap & Virtual Memory ---- */
        if (strcmp(name, "GetProcessHeap") == 0)      { *out_eax = 0x11110000u; *io_esp += 4u;  return 1; }
        if (strcmp(name, "HeapCreate") == 0)          { *out_eax = 0x11110000u; *io_esp += 16u; return 1; }
        if (strcmp(name, "HeapDestroy") == 0)         { *out_eax = 1u; *io_esp += 8u; return 1; }
        if (strcmp(name, "HeapAlloc") == 0)           { *out_eax = heap_alloc_tracked(a2, a3); *io_esp += 16u; return 1; }
        if (strcmp(name, "HeapReAlloc") == 0)         { *out_eax = heap_realloc_tracked(a2, a3, a4); *io_esp += 20u; return 1; }
        if (strcmp(name, "HeapFree") == 0)            { if (a3) igi2_heap_free(a3); *out_eax = 1u; *io_esp += 16u; return 1; }
        if (strcmp(name, "HeapSize") == 0)            { *out_eax = heap_get_size(a3); *io_esp += 16u; return 1; }
        if (strcmp(name, "HeapValidate") == 0)        { *out_eax = 1u; *io_esp += 16u; return 1; }
        if (strcmp(name, "VirtualAlloc") == 0) {
            /* Commit inside an already-reserved region (a1 != 0, MEM_COMMIT=0x1000, !MEM_RESERVE=0x2000) */
            if (a1 != 0u && (a3 & 0x1000u) && !(a3 & 0x2000u)) {
                if (a2 > 0u) guest_mem_zero(a1, a2);
                *out_eax = a1;
            } else {
                *out_eax = heap_alloc_tracked(8u, a2);
            }
            *io_esp += 20u; return 1;
        }
        if (strcmp(name, "VirtualFree") == 0) {
            if (a1) {
                if (a3 & 0x8000u) { /* MEM_RELEASE */
                    igi2_heap_free(a1);
                } else if ((a3 & 0x4000u) && a2 >= 0x100000u) { /* MEM_DECOMMIT */
                    guest_mem_release_range(a1, a1 + a2);
                }
            }
            *out_eax = 1u; *io_esp += 16u; return 1;
        }
        if (strcmp(name, "VirtualProtect") == 0)      { if (a4) WR32(a4, 0x40u); *out_eax = 1u; *io_esp += 20u; return 1; }
        if (strcmp(name, "GlobalAlloc") == 0)         { *out_eax = heap_alloc_tracked(8u, a2); *io_esp += 12u; return 1; }
        if (strcmp(name, "GlobalFree") == 0)          { if (a1) igi2_heap_free(a1); *out_eax = 0u; *io_esp += 8u; return 1; }
        if (strcmp(name, "GlobalLock") == 0)          { *out_eax = a1; *io_esp += 8u; return 1; }
        if (strcmp(name, "GlobalUnlock") == 0)        { *out_eax = 1u; *io_esp += 8u; return 1; }
        if (strcmp(name, "GlobalMemoryStatus") == 0) {
            if (a1) {
                WR32(a1 +  0u, 32u);
                WR32(a1 +  4u, 25u);
                WR32(a1 +  8u, 128u * 1024u * 1024u);
                WR32(a1 + 12u, 96u * 1024u * 1024u);
                WR32(a1 + 16u, 512u * 1024u * 1024u);
                WR32(a1 + 20u, 384u * 1024u * 1024u);
                WR32(a1 + 24u, 0x7FFFFFFFu);
                WR32(a1 + 28u, 0x40000000u);
            }
            *io_esp += 8u; return 1;
        }
        if (strcmp(name, "LocalAlloc") == 0)          { *out_eax = heap_alloc_tracked(8u, a2); *io_esp += 12u; return 1; }
        if (strcmp(name, "LocalFree") == 0)           { if (a1) igi2_heap_free(a1); *out_eax = 0u; *io_esp += 8u; return 1; }
        if (strcmp(name, "IsBadReadPtr") == 0 || strcmp(name, "IsBadWritePtr") == 0) { *out_eax = 0u; *io_esp += 12u; return 1; }
        if (strcmp(name, "IsBadCodePtr") == 0)        { *out_eax = 0u; *io_esp += 8u; return 1; }

        /* ---- Modules & Dynamic DLLs ---- */
        if (strcmp(name, "GetModuleHandleA") == 0)    { *out_eax = 0x00400000u; *io_esp += 8u; return 1; }
        if (strcmp(name, "GetModuleFileNameA") == 0) {
            const char *exe = "C:\\IGI2\\pc\\igi2.exe";
            wr_cstr(a2, exe, a3);
            *out_eax = (uint32_t)strlen(exe);
            *io_esp += 16u; return 1;
        }
        if (strcmp(name, "LoadLibraryA") == 0) {
            static int s_d3d_ll_cnt = 0;
            char lib[128]; rd_cstr(a1, lib, sizeof(lib));
            if ((ci_cmp(lib, "d3d8.dll") != 0 && ci_cmp(lib, "d3d8d.dll") != 0) || ++s_d3d_ll_cnt <= 2)
                boot_log("LOADLIB:", lib);
            if (ci_cmp(lib, "d3d8.dll") == 0 || ci_cmp(lib, "d3d8") == 0)            *out_eax = 0x7E000001u;
            else if (ci_cmp(lib, "dinput8.dll") == 0 || ci_cmp(lib, "dinput8") == 0) *out_eax = 0x7E000002u;
            else if (ci_cmp(lib, "mss32.dll") == 0 || ci_cmp(lib, "mss32") == 0)     *out_eax = 0x7E000003u;
            else *out_eax = 0x7E000000u;
            *io_esp += 8u; return 1;
        }
        if (strcmp(name, "FreeLibrary") == 0)         { *out_eax = 1u; *io_esp += 8u; return 1; }
        if (strcmp(name, "GetProcAddress") == 0) {
            static int s_dsm_cnt = 0;
            char proc[128];
            if (a2 < 0x10000u) snprintf(proc, sizeof(proc), "#%u", a2);
            else rd_cstr(a2, proc, sizeof(proc));
            if (strcmp(proc, "DebugSetMute") != 0 || ++s_dsm_cnt <= 2)
                boot_log("GETPROC:", proc);
            if (strcmp(proc, "Direct3DCreate8") == 0)        { g_d3d8_started = 1; *out_eax = 0x7F0F0001u; }
            else if (strcmp(proc, "DirectInput8Create") == 0) *out_eax = 0x7F0F0002u;
            else *out_eax = 0u;
            *io_esp += 12u; return 1;
        }

        /* ---- Synchronization, Threads & TLS ---- */
        if (strcmp(name, "CreateMutexA") == 0 || strcmp(name, "CreateMutexW") == 0) {
            g_last_err = 0u;
            *out_eax = g_next_sync_handle++;
            *io_esp += 16u; return 1;
        }
        if (strcmp(name, "OpenMutexA") == 0)          { g_last_err = 2u; *out_eax = 0u; *io_esp += 16u; return 1; }
        if (strcmp(name, "ReleaseMutex") == 0)        { *out_eax = 1u; *io_esp += 8u; return 1; }
        if (strcmp(name, "CreateEventA") == 0)        { g_last_err = 0u; *out_eax = g_next_sync_handle++; *io_esp += 20u; return 1; }
        if (strcmp(name, "SetEvent") == 0 || strcmp(name, "ResetEvent") == 0) { *out_eax = 1u; *io_esp += 8u; return 1; }
        if (strcmp(name, "WaitForSingleObject") == 0) { *out_eax = 0u; *io_esp += 12u; return 1; }
        if (strcmp(name, "WaitForMultipleObjects") == 0) { *out_eax = 0u; *io_esp += 20u; return 1; }
        if (strcmp(name, "InitializeCriticalSection") == 0 ||
            strcmp(name, "EnterCriticalSection") == 0 ||
            strcmp(name, "LeaveCriticalSection") == 0 ||
            strcmp(name, "DeleteCriticalSection") == 0) { *io_esp += 8u; return 1; }
        if (strcmp(name, "InterlockedIncrement") == 0) {
            uint32_t v = RD32(a1) + 1u; WR32(a1, v); *out_eax = v; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "InterlockedDecrement") == 0) {
            uint32_t v = RD32(a1) - 1u; WR32(a1, v); *out_eax = v; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "InterlockedExchange") == 0) {
            uint32_t old = RD32(a1); WR32(a1, a2); *out_eax = old; *io_esp += 12u; return 1;
        }
        if (strcmp(name, "TlsAlloc") == 0) {
            for (uint32_t i = 0; i < MAX_TLS_SLOTS; i++) {
                if (!g_tls_used[i]) { g_tls_used[i] = 1; g_tls_vals[i] = 0; *out_eax = i; *io_esp += 4u; return 1; }
            }
            *out_eax = 0xFFFFFFFFu; *io_esp += 4u; return 1;
        }
        if (strcmp(name, "TlsFree") == 0) {
            if (a1 < MAX_TLS_SLOTS) g_tls_used[a1] = 0;
            *out_eax = 1u; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "TlsGetValue") == 0) {
            *out_eax = (a1 < MAX_TLS_SLOTS) ? g_tls_vals[a1] : 0u; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "TlsSetValue") == 0) {
            if (a1 < MAX_TLS_SLOTS) g_tls_vals[a1] = a2;
            *out_eax = 1u; *io_esp += 12u; return 1;
        }
        if (strcmp(name, "GetCurrentThreadId") == 0)  { *out_eax = 1u; *io_esp += 4u; return 1; }
        if (strcmp(name, "GetCurrentProcessId") == 0) { *out_eax = 1u; *io_esp += 4u; return 1; }
        if (strcmp(name, "GetCurrentProcess") == 0)   { *out_eax = 0xFFFFFFFFu; *io_esp += 4u; return 1; }
        if (strcmp(name, "GetCurrentThread") == 0)    { *out_eax = 0xFFFFFFFEu; *io_esp += 4u; return 1; }
        if (strcmp(name, "SetThreadPriority") == 0)   { *out_eax = 1u; *io_esp += 12u; return 1; }
        if (strcmp(name, "SetPriorityClass") == 0)    { *out_eax = 1u; *io_esp += 12u; return 1; }
        if (strcmp(name, "Sleep") == 0)               { *io_esp += 8u; return 1; }

        /* ---- Timing ---- */
        if (strcmp(name, "QueryPerformanceFrequency") == 0) {
            if (a1) wr_u64(a1, ps3_get_qpf());
            *out_eax = 1u; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "QueryPerformanceCounter") == 0) {
            if (a1) wr_u64(a1, win32_vclk_ns());
            *out_eax = 1u; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "GetTickCount") == 0)        { *out_eax = win32_vclk_ms(); *io_esp += 4u; return 1; }
        if (strcmp(name, "GetLocalTime") == 0 || strcmp(name, "GetSystemTime") == 0) {
            if (a1) {
                for (uint32_t i = 0; i < 16u; i += 2u) WR16(a1 + i, 0u);
                WR16(a1 + 0u, 2003u); WR16(a1 + 2u, 2u); WR16(a1 + 6u, 15u);
            }
            *io_esp += 8u; return 1;
        }
        if (strcmp(name, "GetSystemTimeAsFileTime") == 0) {
            if (a1) wr_u64(a1, 126890000000000000ULL);
            *io_esp += 8u; return 1;
        }
        if (strcmp(name, "GetTimeZoneInformation") == 0) {
            if (a1) { for (uint32_t i = 0; i < 172u; i += 4u) WR32(a1 + i, 0u); }
            *out_eax = 0u; *io_esp += 8u; return 1;
        }

        /* ---- File I/O ---- */
        if (strcmp(name, "CreateFileA") == 0) {
            uint64_t t0 = !g_load_prof_done ? ps3_get_qpc() : 0u;
            if (!g_load_start_qpc) g_load_start_qpc = t0;
            *out_eax = win32_create_file(a1, a2, a5);
            if (!g_load_prof_done) { g_load_open_qpc += (ps3_get_qpc() - t0); g_load_open_cnt++; }
            *io_esp += 32u; return 1;
        }
        if (strcmp(name, "ReadFile") == 0) {
            uint32_t got = 0u;
            if (a1 >= FILE_HANDLE_BASE && a1 < FILE_HANDLE_BASE + MAX_FILES && g_files[a1 - FILE_HANDLE_BASE]) {
                uint64_t t0 = !g_load_prof_done ? ps3_get_qpc() : 0u;
                FILE *fp = g_files[a1 - FILE_HANDLE_BASE];
                uint32_t rem = a3, dst = a2;
                while (rem > 0u) {
                    uint32_t page_idx = (dst >> W32_GUEST_PAGE_SHIFT) & W32_GUEST_PAGE_MASK;
                    uint32_t off = dst & (W32_GUEST_PAGE_SIZE - 1u);
                    uint32_t chunk = W32_GUEST_PAGE_SIZE - off;
                    if (chunk > rem) chunk = rem;
                    uint8_t *p = g_guest_pages[page_idx];
                    if (!p) p = guest_page_fault(page_idx);
                    if (!p) break;
                    size_t n = fread(p + off, 1, chunk, fp);
                    if (n == 0) break;
                    dst += (uint32_t)n; got += (uint32_t)n; rem -= (uint32_t)n;
                }
                if (!g_load_prof_done) {
                    g_load_read_qpc += (ps3_get_qpc() - t0);
                    g_load_read_bytes += got;
                    g_load_read_cnt++;
                }
                if (a4) WR32(a4, got);
                *out_eax = 1u;
            } else {
                if (a4) WR32(a4, 0u);
                *out_eax = 0u;
            }
            *io_esp += 24u; return 1;
        }
        if (strcmp(name, "WriteFile") == 0) {
            uint32_t put = 0u;
            if (a1 >= 0x100u && a1 <= 0x102u) {
                put = a3;
                if (a4) WR32(a4, put);
                *out_eax = 1u;
            } else if (a1 >= FILE_HANDLE_BASE && a1 < FILE_HANDLE_BASE + MAX_FILES && g_files[a1 - FILE_HANDLE_BASE]) {
                FILE *fp = g_files[a1 - FILE_HANDLE_BASE];
                uint32_t rem = a3, src = a2;
                while (rem > 0u) {
                    uint32_t page_idx = (src >> W32_GUEST_PAGE_SHIFT) & W32_GUEST_PAGE_MASK;
                    uint32_t off = src & (W32_GUEST_PAGE_SIZE - 1u);
                    uint32_t chunk = W32_GUEST_PAGE_SIZE - off;
                    if (chunk > rem) chunk = rem;
                    uint8_t *p = g_guest_pages[page_idx];
                    if (!p) p = guest_page_fault(page_idx);
                    if (!p) break;
                    size_t n = fwrite(p + off, 1, chunk, fp);
                    src += (uint32_t)n; put += (uint32_t)n; rem -= (uint32_t)n;
                    if (n < chunk) break;
                }
                if (a4) WR32(a4, put);
                *out_eax = 1u;
            } else {
                if (a4) WR32(a4, 0u);
                *out_eax = 0u;
            }
            *io_esp += 24u; return 1;
        }
        if (strcmp(name, "SetFilePointer") == 0) {
            if (!g_load_prof_done) g_load_seek_cnt++;
            if (a1 >= FILE_HANDLE_BASE && a1 < FILE_HANDLE_BASE + MAX_FILES && g_files[a1 - FILE_HANDLE_BASE]) {
                FILE *fp = g_files[a1 - FILE_HANDLE_BASE];
                int whence = (a4 == 1u) ? SEEK_CUR : (a4 == 2u ? SEEK_END : SEEK_SET);
                fseek(fp, (long)(int32_t)a2, whence);
                long pos = ftell(fp);
                if (a3) WR32(a3, 0u);
                *out_eax = (pos >= 0) ? (uint32_t)pos : 0xFFFFFFFFu;
            } else {
                *out_eax = 0xFFFFFFFFu;
            }
            *io_esp += 20u; return 1;
        }
        if (strcmp(name, "GetFileSize") == 0) {
            if (a1 >= FILE_HANDLE_BASE && a1 < FILE_HANDLE_BASE + MAX_FILES && g_files[a1 - FILE_HANDLE_BASE]) {
                FILE *fp = g_files[a1 - FILE_HANDLE_BASE];
                long cur = ftell(fp);
                fseek(fp, 0, SEEK_END);
                long sz = ftell(fp);
                fseek(fp, cur, SEEK_SET);
                if (a2) WR32(a2, 0u);
                *out_eax = (sz >= 0) ? (uint32_t)sz : 0xFFFFFFFFu;
            } else {
                *out_eax = 0xFFFFFFFFu;
            }
            *io_esp += 12u; return 1;
        }
        if (strcmp(name, "CloseHandle") == 0) {
            if (a1 >= MAP_HANDLE_BASE && a1 < MAP_HANDLE_BASE + MAX_MAPS) {
                g_map_hfile[a1 - MAP_HANDLE_BASE] = 0u;
                *out_eax = 1u; *io_esp += 8u; return 1;
            }
            if (a1 >= FILE_HANDLE_BASE && a1 < FILE_HANDLE_BASE + MAX_FILES && g_files[a1 - FILE_HANDLE_BASE]) {
                fclose(g_files[a1 - FILE_HANDLE_BASE]);
                g_files[a1 - FILE_HANDLE_BASE] = NULL;
            }
            *out_eax = 1u; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "FlushFileBuffers") == 0) {
            if (a1 >= FILE_HANDLE_BASE && a1 < FILE_HANDLE_BASE + MAX_FILES && g_files[a1 - FILE_HANDLE_BASE]) {
                fflush(g_files[a1 - FILE_HANDLE_BASE]);
            }
            *out_eax = 1u; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "SetEndOfFile") == 0)        { *out_eax = 1u; *io_esp += 8u; return 1; }
        if (strcmp(name, "FindFirstFileA") == 0)      { *out_eax = win32_find_first(a1, a2); *io_esp += 12u; return 1; }
        if (strcmp(name, "FindNextFileA") == 0)       { *out_eax = win32_find_next(a1, a2); *io_esp += 12u; return 1; }
        if (strcmp(name, "FindClose") == 0) {
            if (a1 >= FIND_HANDLE_BASE && a1 < FIND_HANDLE_BASE + MAX_FINDS && g_finds[a1 - FIND_HANDLE_BASE].used) {
                closedir(g_finds[a1 - FIND_HANDLE_BASE].dir);
                g_finds[a1 - FIND_HANDLE_BASE].used = 0;
            }
            *out_eax = 1u; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "GetFileAttributesA") == 0) {
            char wname[512], ps3_path[512];
            rd_cstr(a1, wname, sizeof(wname));
            struct stat st;
            int ok = (resolve_ps3_path(wname, ps3_path, sizeof(ps3_path), 0) && stat(ps3_path, &st) == 0);
            fs_log("GetFileAttributesA", wname, ps3_path, ok);
            if (ok) {
                *out_eax = S_ISDIR(st.st_mode) ? 0x10u : 0x80u;
            } else {
                g_last_err = 2u;
                *out_eax = 0xFFFFFFFFu;
            }
            *io_esp += 8u; return 1;
        }
        if (strcmp(name, "CreateDirectoryA") == 0) {
            char wname[512], ps3_path[512];
            rd_cstr(a1, wname, sizeof(wname));
            resolve_ps3_path(wname, ps3_path, sizeof(ps3_path), 1);
            for (char *p = ps3_path + 1; *p; p++) {
                if (*p == '/') { *p = 0; mkdir(ps3_path, 0777); *p = '/'; }
            }
            mkdir(ps3_path, 0777);
            path_cache_invalidate();
            *out_eax = 1u; *io_esp += 12u; return 1;
        }
        if (strcmp(name, "DeleteFileA") == 0) {
            char wname[512], ps3_path[512];
            rd_cstr(a1, wname, sizeof(wname));
            if (resolve_ps3_path(wname, ps3_path, sizeof(ps3_path), 0)) remove(ps3_path);
            path_cache_invalidate();
            *out_eax = 1u; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "GetCurrentDirectoryA") == 0) {
            const char *cwd = "C:\\IGI2\\pc";
            wr_cstr(a2, cwd, a1);
            *out_eax = (uint32_t)strlen(cwd);
            *io_esp += 12u; return 1;
        }
        if (strcmp(name, "SetCurrentDirectoryA") == 0) { *out_eax = 1u; *io_esp += 8u; return 1; }
        if (strcmp(name, "GetFullPathNameA") == 0) {
            char wname[512], full[512];
            rd_cstr(a1, wname, sizeof(wname));
            if (wname[0] == 0 || (wname[0] == '.' && wname[1] == 0)) {
                snprintf(full, sizeof(full), "C:\\IGI2\\pc");
            } else if ((wname[0] && wname[1] == ':') || wname[0] == '\\' || wname[0] == '/') {
                snprintf(full, sizeof(full), "%.*s", (int)(sizeof(full) - 1), wname);
            } else {
                const char *relp = wname;
                if (relp[0] == '.' && (relp[1] == '\\' || relp[1] == '/')) relp += 2;
                snprintf(full, sizeof(full), "C:\\IGI2\\pc\\%.480s", relp);
            }
            for (size_t i = 0; full[i]; i++) { if (full[i] == '/') full[i] = '\\'; }
            fs_log("GetFullPathNameA", wname, full, 1);
            wr_cstr(a3, full, a2);
            if (a4) {
                const char *ls = strrchr(full, '\\');
                uint32_t off = ls ? (uint32_t)((ls - full) + 1) : 0u;
                WR32(a4, full[off] ? (a3 + off) : 0u);
            }
            *out_eax = (uint32_t)strlen(full);
            *io_esp += 20u; return 1;
        }
        if (strcmp(name, "GetDriveTypeA") == 0)       { *out_eax = 3u; *io_esp += 8u; return 1; }
        if (strcmp(name, "GetDiskFreeSpaceExA") == 0) {
            if (a2) wr_u64(a2, 4ULL * 1024ULL * 1024ULL * 1024ULL);
            if (a3) wr_u64(a3, 16ULL * 1024ULL * 1024ULL * 1024ULL);
            if (a4) wr_u64(a4, 4ULL * 1024ULL * 1024ULL * 1024ULL);
            *out_eax = 1u; *io_esp += 20u; return 1;
        }
        if (strcmp(name, "GetSystemInfo") == 0) {
            if (a1) {
                for (uint32_t i = 0; i < 36u; i += 4u) WR32(a1 + i, 0u);
                WR32(a1 + 4u, 4096u);
                WR32(a1 + 20u, 1u);
            }
            *io_esp += 8u; return 1;
        }
        /* ---- FileTime / Mapping / Compare / Thread / Misc (Full IAT Coverage) ---- */
        if (strcmp(name, "GetFileTime") == 0) {
            if (a1 >= FILE_HANDLE_BASE && a1 < FILE_HANDLE_BASE + MAX_FILES && g_files[a1 - FILE_HANDLE_BASE]) {
                uint64_t ft = g_file_ft[a1 - FILE_HANDLE_BASE];
                if (a2) wr_u64(a2, ft);
                if (a3) wr_u64(a3, ft);
                if (a4) wr_u64(a4, ft);
                *out_eax = 1u;
            } else {
                *out_eax = 0u;
            }
            *io_esp += 20u; return 1;
        }
        if (strcmp(name, "CompareFileTime") == 0) {
            uint64_t t1 = a1 ? ((uint64_t)RD32(a1) | ((uint64_t)RD32(a1 + 4u) << 32)) : 0ULL;
            uint64_t t2 = a2 ? ((uint64_t)RD32(a2) | ((uint64_t)RD32(a2 + 4u) << 32)) : 0ULL;
            *out_eax = (t1 < t2) ? 0xFFFFFFFFu : ((t1 > t2) ? 1u : 0u);
            *io_esp += 12u; return 1;
        }
        if (strcmp(name, "FileTimeToLocalFileTime") == 0) {
            if (a1 && a2) { WR32(a2, RD32(a1)); WR32(a2 + 4u, RD32(a1 + 4u)); }
            *out_eax = 1u; *io_esp += 12u; return 1;
        }
        if (strcmp(name, "FileTimeToSystemTime") == 0) {
            if (a2) {
                WR16(a2 + 0u, 2003u); WR16(a2 + 2u, 2u); WR16(a2 + 4u, 5u); WR16(a2 + 6u, 21u);
                WR16(a2 + 8u, 12u);   WR16(a2 + 10u, 0u); WR16(a2 + 12u, 0u); WR16(a2 + 14u, 0u);
            }
            *out_eax = 1u; *io_esp += 12u; return 1;
        }
        if (strcmp(name, "SystemTimeToFileTime") == 0) {
            if (a2) wr_u64(a2, 126890000000000000ULL);
            *out_eax = 1u; *io_esp += 12u; return 1;
        }
        if (strcmp(name, "CreateFileW") == 0) {
            char wbuf[512];
            uint32_t wi = 0u;
            while (a1 && wi + 1u < sizeof(wbuf)) {
                uint16_t wc = RD16(a1 + wi * 2u);
                if (!wc) break;
                wbuf[wi++] = (wc < 128u) ? (char)wc : '_';
            }
            wbuf[wi] = '\0';
            uint32_t tmp = igi2_heap_alloc(512u);
            if (tmp) {
                wr_cstr(tmp, wbuf, 512u);
                *out_eax = win32_create_file(tmp, a2, a5);
                igi2_heap_free(tmp);
            } else {
                *out_eax = 0xFFFFFFFFu;
            }
            *io_esp += 32u; return 1;
        }
        if (strcmp(name, "CreateFileMappingA") == 0) {
            uint32_t mh = 0u;
            for (int i = 0; i < MAX_MAPS; i++) {
                if (!g_map_hfile[i]) { g_map_hfile[i] = a1; mh = MAP_HANDLE_BASE + (uint32_t)i; break; }
            }
            *out_eax = mh; *io_esp += 28u; return 1;
        }
        if (strcmp(name, "MapViewOfFile") == 0) {
            uint32_t base = 0u;
            if (a1 >= MAP_HANDLE_BASE && a1 < MAP_HANDLE_BASE + MAX_MAPS) {
                uint32_t fh = g_map_hfile[a1 - MAP_HANDLE_BASE];
                if (fh >= FILE_HANDLE_BASE && fh < FILE_HANDLE_BASE + MAX_FILES && g_files[fh - FILE_HANDLE_BASE]) {
                    FILE *fp = g_files[fh - FILE_HANDLE_BASE];
                    long cur = ftell(fp);
                    fseek(fp, 0, SEEK_END);
                    long fsz = ftell(fp);
                    uint32_t off = a4;
                    uint32_t want = a5 ? a5 : ((fsz > (long)off) ? (uint32_t)(fsz - (long)off) : 0u);
                    if (want > 0u) {
                        base = igi2_heap_alloc(want);
                        if (base) {
                            fseek(fp, (long)off, SEEK_SET);
                            uint8_t buf[4096];
                            uint32_t rem = want, dst = base;
                            while (rem > 0u) {
                                uint32_t chunk = rem > sizeof(buf) ? (uint32_t)sizeof(buf) : rem;
                                size_t n = fread(buf, 1, chunk, fp);
                                if (n == 0) break;
                                for (size_t i = 0; i < n; i++) WR8(dst + (uint32_t)i, buf[i]);
                                dst += (uint32_t)n; rem -= (uint32_t)n;
                            }
                        }
                    }
                    fseek(fp, cur, SEEK_SET);
                }
            }
            *out_eax = base; *io_esp += 24u; return 1;
        }
        if (strcmp(name, "UnmapViewOfFile") == 0)     { if (a1) igi2_heap_free(a1); *out_eax = 1u; *io_esp += 8u; return 1; }
        if (strcmp(name, "CompareStringA") == 0) {
            int n1 = (int32_t)a4, n2 = (int32_t)a6;
            int nocase = (a2 & 1u) != 0u;
            int i = 0, cmp = 0;
            for (;;) {
                int end1 = (n1 >= 0) ? (i >= n1) : (RD8(a3 + (uint32_t)i) == 0u);
                int end2 = (n2 >= 0) ? (i >= n2) : (RD8(a5 + (uint32_t)i) == 0u);
                if (end1 && end2) { cmp = 0; break; }
                if (end1) { cmp = -1; break; }
                if (end2) { cmp = 1; break; }
                int c1 = RD8(a3 + (uint32_t)i), c2 = RD8(a5 + (uint32_t)i);
                if (nocase) { c1 = tolower(c1); c2 = tolower(c2); }
                if (c1 != c2) { cmp = (c1 < c2) ? -1 : 1; break; }
                i++;
            }
            *out_eax = (cmp < 0) ? 1u : ((cmp > 0) ? 3u : 2u);
            *io_esp += 28u; return 1;
        }
        if (strcmp(name, "CompareStringW") == 0) {
            int n1 = (int32_t)a4, n2 = (int32_t)a6;
            int nocase = (a2 & 1u) != 0u;
            int i = 0, cmp = 0;
            for (;;) {
                int end1 = (n1 >= 0) ? (i >= n1) : (RD16(a3 + (uint32_t)i * 2u) == 0u);
                int end2 = (n2 >= 0) ? (i >= n2) : (RD16(a5 + (uint32_t)i * 2u) == 0u);
                if (end1 && end2) { cmp = 0; break; }
                if (end1) { cmp = -1; break; }
                if (end2) { cmp = 1; break; }
                int c1 = RD16(a3 + (uint32_t)i * 2u), c2 = RD16(a5 + (uint32_t)i * 2u);
                if (nocase && c1 < 128 && c2 < 128) { c1 = tolower(c1); c2 = tolower(c2); }
                if (c1 != c2) { cmp = (c1 < c2) ? -1 : 1; break; }
                i++;
            }
            *out_eax = (cmp < 0) ? 1u : ((cmp > 0) ? 3u : 2u);
            *io_esp += 28u; return 1;
        }
        if (strcmp(name, "CreateThread") == 0) {
            if (a6) WR32(a6, 2u);
            *out_eax = 0x66660001u; *io_esp += 28u; return 1;
        }
        if (strcmp(name, "GetExitCodeThread") == 0) {
            if (a2) WR32(a2, 0u);
            *out_eax = 1u; *io_esp += 12u; return 1;
        }
        if (strcmp(name, "EnumSystemLocalesA") == 0)  { *out_eax = 1u; *io_esp += 12u; return 1; }
        if (strcmp(name, "FindResourceA") == 0 || strcmp(name, "FindResourceW") == 0) { *out_eax = 0u; *io_esp += 16u; return 1; }
        if (strcmp(name, "LoadResource") == 0 || strcmp(name, "SizeofResource") == 0) { *out_eax = 0u; *io_esp += 12u; return 1; }
        if (strcmp(name, "LockResource") == 0)        { *out_eax = 0u; *io_esp += 8u; return 1; }
        if (strcmp(name, "FormatMessageA") == 0)      { *out_eax = 0u; *io_esp += 32u; return 1; }
        if (strcmp(name, "GetDateFormatA") == 0) {
            if (a5 && a6) wr_cstr(a5, "01/01/2003", a6);
            *out_eax = 11u; *io_esp += 28u; return 1;
        }
        if (strcmp(name, "GetTimeFormatA") == 0) {
            if (a5 && a6) wr_cstr(a5, "12:00:00", a6);
            *out_eax = 9u; *io_esp += 28u; return 1;
        }
        if (strcmp(name, "IsProcessorFeaturePresent") == 0) { *out_eax = 0u; *io_esp += 8u; return 1; }
        if (strcmp(name, "RaiseException") == 0 || strcmp(name, "RtlUnwind") == 0) { *out_eax = 0u; *io_esp += 20u; return 1; }
        if (strcmp(name, "SetConsoleCtrlHandler") == 0 || strcmp(name, "SetEnvironmentVariableA") == 0 || strcmp(name, "SetStdHandle") == 0) {
            *out_eax = 1u; *io_esp += 12u; return 1;
        }
        if (strcmp(name, "VirtualQuery") == 0) {
            if (a2 && a3 >= 28u) {
                for (uint32_t i = 0; i < 28u; i += 4u) WR32(a2 + i, 0u);
                WR32(a2 + 0u, a1 & ~0xFFFu);
                WR32(a2 + 4u, a1 & ~0xFFFu);
                WR32(a2 + 8u, 0x04u);
                WR32(a2 + 12u, 0x100000u);
                WR32(a2 + 16u, 0x1000u);
                WR32(a2 + 20u, 0x04u);
                WR32(a2 + 24u, 0x20000u);
                *out_eax = 28u;
            } else {
                *out_eax = 0u;
            }
            *io_esp += 16u; return 1;
        }
        if (strcmp(name, "SetErrorMode") == 0)        { *out_eax = 0u; *io_esp += 8u; return 1; }
    }

    /* ---- USER32.dll ---- */
    if (ci_cmp(dll, "USER32.dll") == 0) {
        if (strcmp(name, "MessageBoxA") == 0 || strcmp(name, "MessageBoxW") == 0) {
            static uint32_t mb_total = 0;
            static char mb_last[256];
            static uint32_t mb_repeat = 0;
            char text[256], title[128];
            rd_cstr(a2, text, sizeof(text));
            rd_cstr(a3, title, sizeof(title));
            if (strcmp(text, mb_last) == 0) mb_repeat++;
            else { snprintf(mb_last, sizeof(mb_last), "%s", text); mb_repeat = 1u; }
            if (mb_total < 40u && mb_repeat <= 3u) {
                mb_total++;
                FILE *f = fopen(BOOT_LOG, "a");
                if (f) { fprintf(f, "[MSGBOX] #%u title=\"%s\" text=\"%s\"\n", mb_total, title, text); fclose(f); }
            }
            *out_eax = 1u;
            *io_esp += 20u; return 1;
        }
        if (strcmp(name, "RegisterClassA") == 0 || strcmp(name, "RegisterClassExA") == 0) {
            if (a1) g_wndproc_va = RD32(a1 + (strcmp(name, "RegisterClassExA") == 0 ? 8u : 4u));
            *out_eax = 0xC001u; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "CreateWindowExA") == 0)     { *out_eax = g_main_hwnd; *io_esp += 52u; return 1; }
        if (strcmp(name, "DestroyWindow") == 0)       { *out_eax = 1u; *io_esp += 8u;  return 1; }
        if (strcmp(name, "ShowWindow") == 0)          { *out_eax = 1u; *io_esp += 12u; return 1; }
        if (strcmp(name, "UpdateWindow") == 0)        { *out_eax = 1u; *io_esp += 8u;  return 1; }
        if (strcmp(name, "SetFocus") == 0 || strcmp(name, "SetForegroundWindow") == 0 || strcmp(name, "BringWindowToTop") == 0) {
            *out_eax = g_main_hwnd; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "GetActiveWindow") == 0 || strcmp(name, "GetForegroundWindow") == 0 || strcmp(name, "GetDesktopWindow") == 0) {
            *out_eax = g_main_hwnd; *io_esp += 4u; return 1;
        }
        if (strcmp(name, "GetClientRect") == 0 || strcmp(name, "GetWindowRect") == 0) {
            if (a2) { WR32(a2+0u, 0u); WR32(a2+4u, 0u); WR32(a2+8u, 1280u); WR32(a2+12u, 720u); }
            *out_eax = 1u; *io_esp += 12u; return 1;
        }
        if (strcmp(name, "AdjustWindowRect") == 0)    { *out_eax = 1u; *io_esp += 16u; return 1; }
        if (strcmp(name, "AdjustWindowRectEx") == 0)  { *out_eax = 1u; *io_esp += 20u; return 1; }
        if (strcmp(name, "SetWindowPos") == 0)        { *out_eax = 1u; *io_esp += 32u; return 1; }
        if (strcmp(name, "MoveWindow") == 0)          { *out_eax = 1u; *io_esp += 28u; return 1; }
        if (strcmp(name, "SetWindowLongA") == 0)      { *out_eax = 0u; *io_esp += 16u; return 1; }
        if (strcmp(name, "GetWindowLongA") == 0)      { *out_eax = 0u; *io_esp += 12u; return 1; }
        if (strcmp(name, "GetSystemMetrics") == 0) {
            *out_eax = (a1 == 0u) ? 1280u : (a1 == 1u ? 720u : 0u);
            *io_esp += 8u; return 1;
        }
        if (strcmp(name, "PeekMessageA") == 0) {
            static int s_pm_logged = 0;
            if (!s_pm_logged) { s_pm_logged = 1; boot_log("LOOP:", "First PeekMessageA entered"); }
            ps3_poll_input();
            *out_eax = 0u; *io_esp += 24u; return 1;
        }
        if (strcmp(name, "GetMessageA") == 0)         { ps3_poll_input(); *out_eax = 0u; *io_esp += 20u; return 1; }
        if (strcmp(name, "TranslateMessage") == 0 || strcmp(name, "DispatchMessageA") == 0) { *out_eax = 0u; *io_esp += 8u; return 1; }
        if (strcmp(name, "DefWindowProcA") == 0)      { *out_eax = 0u; *io_esp += 20u; return 1; }
        if (strcmp(name, "PostQuitMessage") == 0)     { if (g_d3d8_started) ps3_clean_exit((int)a1); *io_esp += 8u; return 1; }
        if (strcmp(name, "ShowCursor") == 0)          { *out_eax = 0u; *io_esp += 8u; return 1; }
        if (strcmp(name, "SetCursor") == 0)           { *out_eax = 0u; *io_esp += 8u; return 1; }
        if (strcmp(name, "SetCursorPos") == 0)        { dinput8_set_cursor_pos((int32_t)a1, (int32_t)a2); *out_eax = 1u; *io_esp += 12u; return 1; }
        if (strcmp(name, "GetCursorPos") == 0)        { int32_t cx = 400, cy = 300; dinput8_get_cursor_pos(&cx, &cy); if (a1) { WR32(a1, (uint32_t)cx); WR32(a1+4u, (uint32_t)cy); } *out_eax = 1u; *io_esp += 8u; return 1; }
        if (strcmp(name, "ClipCursor") == 0)          { *out_eax = 1u; *io_esp += 8u; return 1; }
        if (strcmp(name, "LoadCursorA") == 0 || strcmp(name, "LoadIconA") == 0) { *out_eax = 0x1001u; *io_esp += 12u; return 1; }
        if (strcmp(name, "GetDC") == 0)               { *out_eax = g_main_hdc; *io_esp += 8u; return 1; }
        if (strcmp(name, "ReleaseDC") == 0)           { *out_eax = 1u; *io_esp += 12u; return 1; }
        if (strcmp(name, "GetAsyncKeyState") == 0 || strcmp(name, "GetKeyState") == 0) { *out_eax = (uint32_t)dinput8_get_vk_state(a1); *io_esp += 8u; return 1; }
        if (strcmp(name, "SystemParametersInfoA") == 0) { *out_eax = 1u; *io_esp += 20u; return 1; }
        if (strcmp(name, "ClientToScreen") == 0)      { *out_eax = 1u; *io_esp += 12u; return 1; }
        if (strcmp(name, "SetWindowTextA") == 0)      { *out_eax = 1u; *io_esp += 12u; return 1; }
        if (strcmp(name, "FindWindowA") == 0)         { *out_eax = 0u; *io_esp += 12u; return 1; }
        if (strcmp(name, "wsprintfA") == 0) {
            if (a1 && a2) {
                char fmt[256], out[512];
                rd_cstr(a2, fmt, sizeof(fmt));
                size_t oi = 0u;
                uint32_t arg_sp = *io_esp + 12u;
                for (size_t fi = 0u; fmt[fi] && oi + 1u < sizeof(out); fi++) {
                    if (fmt[fi] != '%') { out[oi++] = fmt[fi]; continue; }
                    fi++;
                    if (fmt[fi] == '%') { out[oi++] = '%'; continue; }
                    int zero_pad = 0, width = 0;
                    if (fmt[fi] == '0') { zero_pad = 1; fi++; }
                    while (fmt[fi] >= '0' && fmt[fi] <= '9') { width = width * 10 + (fmt[fi] - '0'); fi++; }
                    if (fmt[fi] == 'l' || fmt[fi] == 'h') fi++;
                    char spec = fmt[fi];
                    if (!spec) break;
                    uint32_t v = RD32(arg_sp); arg_sp += 4u;
                    char tmp[128]; tmp[0] = 0;
                    if (spec == 'd' || spec == 'i') snprintf(tmp, sizeof(tmp), zero_pad ? "%0*d" : "%*d", width, (int32_t)v);
                    else if (spec == 'u') snprintf(tmp, sizeof(tmp), zero_pad ? "%0*u" : "%*u", width, (unsigned)v);
                    else if (spec == 'x') snprintf(tmp, sizeof(tmp), zero_pad ? "%0*x" : "%*x", width, (unsigned)v);
                    else if (spec == 'X') snprintf(tmp, sizeof(tmp), zero_pad ? "%0*X" : "%*X", width, (unsigned)v);
                    else if (spec == 'c') { tmp[0] = (char)(v & 0xFFu); tmp[1] = 0; }
                    else if (spec == 's') { if (v) rd_cstr(v, tmp, sizeof(tmp)); }
                    for (size_t ti = 0u; tmp[ti] && oi + 1u < sizeof(out); ti++) out[oi++] = tmp[ti];
                }
                out[oi] = 0;
                wr_cstr(a1, out, sizeof(out));
                *out_eax = (uint32_t)oi;
            } else *out_eax = 0u;
            *io_esp += 4u; return 1;
        }
        if (strcmp(name, "DrawTextA") == 0 || strcmp(name, "DrawTextW") == 0) { *out_eax = 16u; *io_esp += 24u; return 1; }
        if (strcmp(name, "InvalidateRect") == 0)      { *out_eax = 1u; *io_esp += 16u; return 1; }
        if (strcmp(name, "PostMessageA") == 0)        { *out_eax = 1u; *io_esp += 20u; return 1; }
        if (strcmp(name, "UnregisterClassA") == 0)    { *out_eax = 1u; *io_esp += 12u; return 1; }
    }

    /* ---- GDI32.dll ---- */
    if (ci_cmp(dll, "GDI32.dll") == 0) {
        if (strcmp(name, "GetDeviceCaps") == 0)       { *out_eax = (a2 == 12u) ? 32u : 60u; *io_esp += 12u; return 1; }
        if (strcmp(name, "GetStockObject") == 0)      { *out_eax = 0x3001u; *io_esp += 8u; return 1; }
        if (strcmp(name, "DeleteObject") == 0)        { *out_eax = 1u; *io_esp += 8u; return 1; }
        if (strcmp(name, "SelectObject") == 0)        { *out_eax = 0x3001u; *io_esp += 12u; return 1; }
        if (strcmp(name, "CreateCompatibleDC") == 0)  { *out_eax = g_main_hdc; *io_esp += 8u; return 1; }
        if (strcmp(name, "DeleteDC") == 0)            { *out_eax = 1u; *io_esp += 8u; return 1; }
        if (strcmp(name, "SetDeviceGammaRamp") == 0 || strcmp(name, "GetDeviceGammaRamp") == 0) { *out_eax = 1u; *io_esp += 12u; return 1; }
        if (strcmp(name, "CreateDIBSection") == 0) {
            static uint32_t s_dib_bits = 0u;
            if (!s_dib_bits) s_dib_bits = igi2_heap_alloc(256u * 256u * 4u);
            if (a4) WR32(a4, s_dib_bits);
            *out_eax = 0x44440002u; *io_esp += 28u; return 1;
        }
        if (strcmp(name, "CreateFontIndirectA") == 0) { *out_eax = 0x44440003u; *io_esp += 8u; return 1; }
        if (strcmp(name, "GetObjectA") == 0) {
            if (a3 && a2) { for (uint32_t i = 0; i < a2; i++) WR8(a3 + i, 0u); }
            *out_eax = a2; *io_esp += 16u; return 1;
        }
        if (strcmp(name, "SetBkColor") == 0 || strcmp(name, "SetTextColor") == 0) { *out_eax = 0u; *io_esp += 12u; return 1; }
        if (strcmp(name, "SetBkMode") == 0)           { *out_eax = 1u; *io_esp += 12u; return 1; }
    }

    /* ---- ADVAPI32.dll ---- */
    if (ci_cmp(dll, "ADVAPI32.dll") == 0) {
        if (strcmp(name, "RegOpenKeyA") == 0)         { if (a3) WR32(a3, 0x4001u); *out_eax = 0u; *io_esp += 16u; return 1; }
        if (strcmp(name, "RegOpenKeyExA") == 0)       { if (a5) WR32(a5, 0x4001u); *out_eax = 0u; *io_esp += 24u; return 1; }
        if (strcmp(name, "RegCreateKeyExA") == 0)     { *out_eax = 0u; *io_esp += 40u; return 1; }
        if (strcmp(name, "RegQueryValueExA") == 0) {
            char vname[64];
            rd_cstr(a2, vname, sizeof(vname));
            if (ci_cmp(vname, "Version") == 0) {
                static const char dxv[] = "4.08.01.0881";
                uint32_t need = (uint32_t)sizeof(dxv);
                if (a4) WR32(a4, 1u); /* REG_SZ */
                if (a5 && a6) {
                    uint32_t cap = RD32(a6);
                    if (cap >= need) wr_cstr(a5, dxv, cap);
                }
                if (a6) WR32(a6, need);
                *out_eax = 0u;
                *io_esp += 28u;
                return 1;
            }
            if (ci_cmp(vname, "InstalledVersion") == 0) {
                static const uint8_t dxb[8] = {0, 0, 0, 4, 0, 8, 0, 1};
                if (a4) WR32(a4, 3u); /* REG_BINARY */
                if (a5 && a6 && RD32(a6) >= 8u) {
                    for (uint32_t i = 0; i < 8u; i++) WR8(a5 + i, dxb[i]);
                }
                if (a6) WR32(a6, 8u);
                *out_eax = 0u;
                *io_esp += 28u;
                return 1;
            }
            *out_eax = 2u;
            *io_esp += 28u;
            return 1;
        }
        if (strcmp(name, "RegSetValueExA") == 0)      { *out_eax = 0u; *io_esp += 28u; return 1; }
        if (strcmp(name, "RegCloseKey") == 0)         { *out_eax = 0u; *io_esp += 8u;  return 1; }
        if (strcmp(name, "GetUserNameA") == 0) {
            if (a1) wr_cstr(a1, "Jones", 16u);
            if (a2) WR32(a2, 6u);
            *out_eax = 1u; *io_esp += 12u; return 1;
        }
    }

    /* ---- WINMM.dll ---- */
    if (ci_cmp(dll, "WINMM.dll") == 0) {
        if (strcmp(name, "timeGetTime") == 0)         { *out_eax = win32_vclk_ms(); *io_esp += 4u; return 1; }
        if (strcmp(name, "timeBeginPeriod") == 0 || strcmp(name, "timeEndPeriod") == 0) { *out_eax = 0u; *io_esp += 8u; return 1; }
        if (strcmp(name, "mciSendCommandA") == 0)     { *out_eax = 0u; *io_esp += 20u; return 1; }
        if (strcmp(name, "mixerSetControlDetails") == 0) { *out_eax = 0u; *io_esp += 16u; return 1; }
    }

    /* ---- OLE32.dll ---- */
    if (ci_cmp(dll, "OLE32.dll") == 0) {
        if (strcmp(name, "CoInitialize") == 0)        { *out_eax = 0u; *io_esp += 8u;  return 1; }
        if (strcmp(name, "CoInitializeEx") == 0)      { *out_eax = 0u; *io_esp += 12u; return 1; }
        if (strcmp(name, "CoUninitialize") == 0)      { *io_esp += 4u; return 1; }
        if (strcmp(name, "CoCreateInstance") == 0)    { *out_eax = 0x80004005u; *io_esp += 24u; return 1; }
    }

    /* ---- VERSION.dll ---- */
    if (ci_cmp(dll, "VERSION.dll") == 0) {
        if (strcmp(name, "GetFileVersionInfoSizeA") == 0) {
            if (a2) WR32(a2, 0u);
            *out_eax = 52u;
            *io_esp += 12u;
            return 1;
        }
        if (strcmp(name, "GetFileVersionInfoA") == 0) {
            if (a4 && a3 >= 52u) {
                guest_mem_zero(a4, 52u);
                WR32(a4 + 0u,  0xFEEF04BDu); /* dwSignature */
                WR32(a4 + 4u,  0x00010000u); /* dwStrucVersion */
                WR32(a4 + 8u,  0x00050001u); /* dwFileVersionMS: 5.1 */
                WR32(a4 + 12u, 0x0A280371u); /* dwFileVersionLS: 2600.881 */
                WR32(a4 + 16u, 0x00050001u); /* dwProductVersionMS: 5.1 */
                WR32(a4 + 20u, 0x0A280371u); /* dwProductVersionLS: 2600.881 */
            }
            *out_eax = 1u;
            *io_esp += 20u;
            return 1;
        }
        if (strcmp(name, "VerQueryValueA") == 0) {
            if (a3) WR32(a3, a1);
            if (a4) WR32(a4, 52u);
            *out_eax = 1u;
            *io_esp += 20u;
            return 1;
        }
    }

    /* ---- WSOCK32.dll (supports both names and #ordinals) & WININET.dll ---- */
    if (ci_cmp(dll, "WSOCK32.dll") == 0) {
        if (strcmp(name, "WSAStartup") == 0 || strcmp(name, "#115") == 0) {
            if (a2) {
                WR16(a2 + 0u, (uint16_t)(a1 & 0xFFFFu));
                WR16(a2 + 2u, 0x0202u);
                wr_cstr(a2 + 4u, "PS3 WinSock", 64u);
            }
            *out_eax = 0u; *io_esp += 12u; return 1;
        }
        if (strcmp(name, "WSACleanup") == 0 || strcmp(name, "#116") == 0)      { *out_eax = 0u; *io_esp += 4u;  return 1; }
        if (strcmp(name, "WSAGetLastError") == 0 || strcmp(name, "#111") == 0) { *out_eax = 10050u; *io_esp += 4u; return 1; }
        if (strcmp(name, "WSASetLastError") == 0 || strcmp(name, "#112") == 0) { *out_eax = 0u; *io_esp += 8u; return 1; }
        if (strcmp(name, "closesocket") == 0 || strcmp(name, "#3") == 0)       { *out_eax = 0u; *io_esp += 8u;  return 1; }
        if (strcmp(name, "socket") == 0 || strcmp(name, "#23") == 0)           { *out_eax = 0xFFFFFFFFu; *io_esp += 16u; return 1; }
        if (strcmp(name, "bind") == 0 || strcmp(name, "#2") == 0 ||
            strcmp(name, "connect") == 0 || strcmp(name, "#4") == 0 ||
            strcmp(name, "accept") == 0 || strcmp(name, "#1") == 0 ||
            strcmp(name, "getpeername") == 0 || strcmp(name, "#5") == 0 ||
            strcmp(name, "getsockname") == 0 || strcmp(name, "#6") == 0 ||
            strcmp(name, "ioctlsocket") == 0 || strcmp(name, "#12") == 0) {
            *out_eax = 0xFFFFFFFFu; *io_esp += 16u; return 1;
        }
        if (strcmp(name, "listen") == 0 || strcmp(name, "#13") == 0 ||
            strcmp(name, "shutdown") == 0 || strcmp(name, "#22") == 0 ||
            strcmp(name, "__WSAFDIsSet") == 0 || strcmp(name, "#151") == 0) {
            *out_eax = 0u; *io_esp += 12u; return 1;
        }
        if (strcmp(name, "recv") == 0 || strcmp(name, "#16") == 0 ||
            strcmp(name, "send") == 0 || strcmp(name, "#19") == 0) {
            *out_eax = 0xFFFFFFFFu; *io_esp += 20u; return 1;
        }
        if (strcmp(name, "select") == 0 || strcmp(name, "#18") == 0 ||
            strcmp(name, "getsockopt") == 0 || strcmp(name, "#7") == 0 ||
            strcmp(name, "setsockopt") == 0 || strcmp(name, "#21") == 0) {
            *out_eax = 0u; *io_esp += 24u; return 1;
        }
        if (strcmp(name, "recvfrom") == 0 || strcmp(name, "#17") == 0 ||
            strcmp(name, "sendto") == 0 || strcmp(name, "#20") == 0) {
            *out_eax = 0xFFFFFFFFu; *io_esp += 28u; return 1;
        }
        if (strcmp(name, "htons") == 0 || strcmp(name, "#9") == 0 ||
            strcmp(name, "ntohs") == 0 || strcmp(name, "#15") == 0) {
            *out_eax = ((a1 & 0xFFu) << 8) | ((a1 >> 8) & 0xFFu);
            *io_esp += 8u; return 1;
        }
        if (strcmp(name, "htonl") == 0 || strcmp(name, "#8") == 0 ||
            strcmp(name, "ntohl") == 0 || strcmp(name, "#14") == 0) {
            *out_eax = ((a1 & 0xFFu) << 24) | ((a1 & 0xFF00u) << 8) | ((a1 >> 8) & 0xFF00u) | ((a1 >> 24) & 0xFFu);
            *io_esp += 8u; return 1;
        }
        if (strcmp(name, "gethostname") == 0 || strcmp(name, "#57") == 0) {
            if (a1 && a2) wr_cstr(a1, "PS3", a2);
            *out_eax = 0u; *io_esp += 12u; return 1;
        }
        if (strcmp(name, "gethostbyname") == 0 || strcmp(name, "#52") == 0 ||
            strcmp(name, "inet_addr") == 0 || strcmp(name, "#10") == 0 ||
            strcmp(name, "inet_ntoa") == 0 || strcmp(name, "#11") == 0 ||
            strcmp(name, "getprotobyname") == 0 || strcmp(name, "#53") == 0 ||
            strcmp(name, "getprotobynumber") == 0 || strcmp(name, "#54") == 0) {
            *out_eax = 0u; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "gethostbyaddr") == 0 || strcmp(name, "#51") == 0) {
            *out_eax = 0u; *io_esp += 16u; return 1;
        }
        if (strcmp(name, "getservbyname") == 0 || strcmp(name, "#55") == 0 ||
            strcmp(name, "getservbyport") == 0 || strcmp(name, "#56") == 0) {
            *out_eax = 0u; *io_esp += 12u; return 1;
        }
    }
    if (ci_cmp(dll, "WININET.dll") == 0) {
        if (strcmp(name, "InternetOpenA") == 0)       { *out_eax = 0u; *io_esp += 24u; return 1; }
        if (strcmp(name, "InternetCloseHandle") == 0) { *out_eax = 1u; *io_esp += 8u;  return 1; }
    }

    /* ---- D3D8 & DINPUT8 Direct Exports ---- */
    if (ci_cmp(dll, "d3d8.dll") == 0 && strcmp(name, "Direct3DCreate8") == 0) {
        boot_log("D3D8:", "Direct3DCreate8 called");
        g_d3d8_started = 1;
        *out_eax = d3d8_Direct3DCreate8(a1);
        *io_esp += 8u; return 1;
    }
    if (ci_cmp(dll, "dinput8.dll") == 0 && strcmp(name, "DirectInput8Create") == 0) {
        boot_log("DINPUT8:", "DirectInput8Create called");
        *out_eax = dinput8_DirectInput8Create(a1, a2, a3, a4, a5);
        *io_esp += 24u; return 1;
    }

    return 0;
}