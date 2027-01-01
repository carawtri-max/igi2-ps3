/*
 * runtime/src/recomp_rt.c - Static Recompilation Runtime Bridge for I.G.I.-2 (PS3)
 * Connects libigi2_recomp.a -> sparse guest RAM + IAT Win32/D3D8/DInput8/MSS32 shims
 */

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <math.h>
#include <setjmp.h>

#define IGI2_BOOT_LOG_PATH "/dev_hdd0/game/IGI200000/USRDIR/igi2_boot.log"
static FILE    *g_log_fp = NULL;
static char     g_log_buf[16384];
static uint32_t g_log_lines = 0;

static int log_tag_urgent(const char *tag) {
    if (!tag) return 0;
    return (tag[0] == 'I' && tag[1] == 'C') || /* ICALL_* */
           (tag[0] == 'E' && tag[1] == 'S') || /* ESP_* */
           (tag[0] == 'U' && tag[1] == 'N') || /* UNIMP_* */
           (tag[0] == 'M' && tag[1] == 'S' && tag[2] == 'G') || /* v83: MSGBOX only (MSS buffered) */
           (tag[0] == 'N' && tag[1] == 'O') || /* NORETURN */
           (tag[0] == 'B' && tag[1] == 'O') || /* BOOT */
           (tag[0] == 'H' && tag[1] == 'L') || /* v92: HLE one-time init flush */
           (tag[0] == 'P' && tag[1] == 'R'); /* PROF (v74: PERF buffered) */
}

volatile uint32_t g_last_hle_va   = 0u;
volatile uint32_t g_last_icall_va = 0u;

void igi2_logf(const char *tag, const char *fmt, ...) {
    if (!g_log_fp) {
        g_log_fp = fopen(IGI2_BOOT_LOG_PATH, "a");
        if (g_log_fp) setvbuf(g_log_fp, g_log_buf, _IOFBF, sizeof(g_log_buf));
    }
    va_list ap;
    if (g_log_fp) {
        fprintf(g_log_fp, "[%s] ", tag ? tag : "IGI2");
        va_start(ap, fmt);
        vfprintf(g_log_fp, fmt, ap);
        va_end(ap);
        fputc('\n', g_log_fp);
        g_log_lines++;
        if (log_tag_urgent(tag) || (g_log_lines & 255u) == 0u) {
            fflush(g_log_fp);
        }
    }
    if (log_tag_urgent(tag)) {
        printf("[%s] ", tag ? tag : "IGI2");
        va_start(ap, fmt);
        vprintf(fmt, ap);
        va_end(ap);
        putchar('\n');
    }
}

#define MAX_SEEN_MISS 128
static uint32_t g_seen_icall[MAX_SEEN_MISS];
static uint32_t g_seen_icall_n = 0;
static uint32_t g_seen_imp[MAX_SEEN_MISS];
static uint32_t g_seen_imp_n = 0;
static uint32_t g_api_trace_n = 0;
#define MAX_API_TRACE 350u
static uint32_t g_d3d_trace_n = 0;
static uint32_t g_di8_trace_n = 0;
static int      g_seen_begin_scene = 0;
static uint32_t g_post_bs_trace_n = 0;
static uint32_t g_esp_jump_n = 0;
static uint32_t g_esp_drop_n = 0;
static int g_in_44e310 = 0;
#define MAX_COM_TRACE 200u

static void log_x86_bytes(const char *tag, uint32_t base, uint32_t count);

static int seen_before(uint32_t *arr, uint32_t *cnt, uint32_t key) {
    for (uint32_t i = 0; i < *cnt; i++) {
        if (arr[i] == key) return 1;
    }
    if (*cnt < MAX_SEEN_MISS) arr[(*cnt)++] = key;
    return 0;
}

static uint32_t hash_str(const char *s) {
    uint32_t h = 2166136261u;
    if (!s) return h;
    while (*s) {
        h ^= (uint8_t)(*s++);
        h *= 16777619u;
    }
    return h;
}

/* Exact ABI from recomp_cache/include/recomp.h */
typedef struct Ctx {
    uint32_t r[8];
    uint32_t df;
    uint32_t eflags_extra;
    uint32_t fs_base;
    double st[8];
    uint32_t ftop;
    uint32_t fcw;
    uint32_t fsw;
} __attribute__((aligned(128))) Ctx;

static uint32_t g_present_frame_count = 0u;
void recomp_rt_on_present(void) { g_present_frame_count++; }

typedef void (*GuestFn)(Ctx *c);
typedef uint64_t (*GuestFastFn)(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax);

typedef struct GuestFunc {
    uint32_t addr;
    GuestFn fn;
    GuestFastFn fast;
} GuestFunc;

typedef struct GuestImport {
    uint32_t slot;
    const char *dll;
    const char *name;
    GuestFn fn;
} GuestImport;

typedef struct RtStr {
    uint32_t cx, si, di;
} RtStr;

typedef struct RtScas {
    uint32_t ok, cx, di, last;
} RtScas;

/* Strong extern references force ld to pull dispatch_table.o from libigi2_recomp.a */
extern const GuestFunc   g_guest_funcs[];
extern const uint32_t    g_guest_func_count;
extern const GuestFunc   g_guest_func_hash[];
extern const uint32_t    g_guest_func_hash_mask;
#define GUEST_FUNC_HASH(a) (((a) * 0x9E3779B1u) >> 16)
extern const GuestImport g_guest_imports[];
extern const uint32_t    g_guest_import_count;

/* ---- Sparse Guest RAM (runtime/src/guest_mem.c) ---- */
extern uint8_t  igi2_rd8(uint32_t addr);
extern uint16_t igi2_rd16(uint32_t addr);
extern uint32_t igi2_rd32(uint32_t addr);
extern void     igi2_wr8(uint32_t addr, uint8_t val);
extern void     igi2_wr16(uint32_t addr, uint16_t val);
extern void     igi2_wr32(uint32_t addr, uint32_t val);
extern uint32_t guest_virt_alloc(uint32_t size);

/* ---- Shim Dispatchers ---- */
extern int      win32_dispatch(const char *dll, const char *name, uint32_t *io_esp, uint32_t *out_eax);
extern int      d3d8_com_dispatch(uint32_t thunk_va, uint32_t *io_esp, uint32_t *out_eax);
extern int      dinput8_com_dispatch(uint32_t thunk_va, uint32_t *io_esp, uint32_t *out_eax);
extern int      mss32_dispatch(const char *name, uint32_t *io_esp, uint32_t *out_eax);
extern uint64_t ps3_get_qpc(void);

#define RT_PAGE_SHIFT 20u
#define RT_PAGE_SIZE  (1u << RT_PAGE_SHIFT)
#define RT_PAGE_MASK  (RT_PAGE_SIZE - 1u)
#define RT_NUM_PAGES  512u
extern uint8_t *g_guest_pages[RT_NUM_PAGES];
extern uint8_t *guest_page_fault(uint32_t page_idx);

/* ---- Zero-Overhead Single-Frame CPU Hotspot Profiler ([PROF]) ---- */
#define PROF_TAB_SIZE 1024u
#define PROF_TAB_MASK (PROF_TAB_SIZE - 1u)
#define PROF_STK_MAX  256

typedef struct ProfEntry {
    uint32_t    key;
    uint32_t    calls;
    uint64_t    self_tb;
    uint64_t    incl_tb;
    const char *label;
} ProfEntry;

typedef struct ProfFrame {
    int32_t  slot;
    uint64_t start_tb;
    uint64_t child_tb;
} ProfFrame;

/* v58: Disable runtime profiler in release builds for zero branch overhead on hot loops */
#ifndef IGI2_ENABLE_PROF
#define IGI2_ENABLE_PROF 0 /* v87: release build zero-branch hot path */
#endif

#if IGI2_ENABLE_PROF
int              igi2_prof_active = 0;
#define g_prof_active igi2_prof_active
static uint32_t  g_prof_reports = 0;
static uint32_t  g_present_count = 0;
static uint32_t  g_last_prof_present = 0;
static uint64_t  g_prev_present_ns = 0;
static uint64_t  g_prof_frame_start_ns = 0;
static uint64_t  g_prof_frame_start_tb = 0;
static ProfEntry g_prof_tab[PROF_TAB_SIZE];
static ProfFrame g_prof_stk[PROF_STK_MAX];
static int       g_prof_sp = 0;

static inline uint64_t prof_now_tb(void) {
#if defined(__lv2ppu__) || defined(__powerpc64__)
    uint64_t tb;
    __asm__ volatile("mftb %0" : "=r"(tb));
    return tb;
#else
    return ps3_get_qpc();
#endif
}

static int32_t prof_find_slot(uint32_t key, const char *label) {
    uint32_t h = ((key * 0x9E3779B1u) >> 22) & PROF_TAB_MASK;
    for (uint32_t step = 0; step < PROF_TAB_SIZE; step++) {
        uint32_t idx = (h + step) & PROF_TAB_MASK;
        if (g_prof_tab[idx].key == key) {
            if (!g_prof_tab[idx].label && label) g_prof_tab[idx].label = label;
            return (int32_t)idx;
        }
        if (g_prof_tab[idx].key == 0u) {
            g_prof_tab[idx].key = key;
            g_prof_tab[idx].calls = 0u;
            g_prof_tab[idx].self_tb = 0u;
            g_prof_tab[idx].incl_tb = 0u;
            g_prof_tab[idx].label = label;
            return (int32_t)idx;
        }
    }
    return -1;
}

static inline int prof_push(uint32_t key, const char *label) {
    if (g_prof_sp >= PROF_STK_MAX) return -1;
    int32_t sl = prof_find_slot(key ? key : 1u, label);
    int sp = g_prof_sp++;
    g_prof_stk[sp].slot = sl;
    g_prof_stk[sp].start_tb = prof_now_tb();
    g_prof_stk[sp].child_tb = 0u;
    return sp;
}

static inline void prof_pop(int sp) {
    if (sp < 0 || sp >= g_prof_sp) return;
    uint64_t dt = prof_now_tb() - g_prof_stk[sp].start_tb;
    uint64_t ch = g_prof_stk[sp].child_tb;
    uint64_t sf = (dt > ch) ? (dt - ch) : 0u;
    int32_t sl = g_prof_stk[sp].slot;
    if (sl >= 0) {
        g_prof_tab[sl].calls++;
        g_prof_tab[sl].incl_tb += dt;
        g_prof_tab[sl].self_tb += sf;
    }
    g_prof_sp = sp;
    if (sp > 0) {
        g_prof_stk[sp - 1].child_tb += dt;
    }
}

int igi2_prof_enter_fn(uint32_t va) {
    return prof_push(va, NULL);
}

void igi2_prof_exit_fn(int sp) {
    prof_pop(sp);
}

static void prof_on_present(void) {
    uint64_t now_ns = ps3_get_qpc();
    g_present_count++;
    uint64_t dt_ms = (g_prev_present_ns != 0u && now_ns > g_prev_present_ns)
                     ? ((now_ns - g_prev_present_ns) / 1000000ULL) : 0u;
    g_prev_present_ns = now_ns;

    if (g_prof_active) {
        uint64_t f_ns = (now_ns > g_prof_frame_start_ns) ? (now_ns - g_prof_frame_start_ns) : 1u;
        uint64_t f_tb = prof_now_tb() - g_prof_frame_start_tb;
        if (f_tb == 0u) f_tb = 1u;
        g_prof_active = 0;
        g_prof_sp = 0;
        g_prof_reports++;
        g_last_prof_present = g_present_count;

        uint64_t tb_d3d = 0u, tb_iat = 0u, tb_fn = 0u, tb_di8 = 0u;
        uint32_t c_d3d = 0u, c_iat = 0u, c_fn = 0u, c_di8 = 0u;
        for (uint32_t i = 0; i < PROF_TAB_SIZE; i++) {
            uint32_t k = g_prof_tab[i].key;
            if (k == 0u || g_prof_tab[i].calls == 0u) continue;
            if ((k & 0xFFF00000u) == 0x7F100000u) {
                tb_d3d += g_prof_tab[i].self_tb; c_d3d += g_prof_tab[i].calls;
            } else if ((k & 0xFFF00000u) == 0x7F200000u) {
                tb_di8 += g_prof_tab[i].self_tb; c_di8 += g_prof_tab[i].calls;
            } else if ((k & 0xFFF00000u) == 0x7F000000u || (k & 0xFFF00000u) == 0x7E000000u) {
                tb_iat += g_prof_tab[i].self_tb; c_iat += g_prof_tab[i].calls;
            } else {
                tb_fn  += g_prof_tab[i].self_tb; c_fn  += g_prof_tab[i].calls;
            }
        }
        uint64_t total_us = f_ns / 1000ULL;
        uint64_t d3d_us   = (tb_d3d * total_us) / f_tb;
        uint64_t di8_us   = (tb_di8 * total_us) / f_tb;
        uint64_t iat_us   = (tb_iat * total_us) / f_tb;
        uint64_t fn_us    = (tb_fn  * total_us) / f_tb;
        uint64_t acc_us   = d3d_us + di8_us + iat_us + fn_us;
        uint64_t dir_us   = (total_us > acc_us) ? (total_us - acc_us) : 0u;

        igi2_logf("PROF",
                  "#%u f=%u total=%u.%ums | d3d8=%u.%ums(%u) icall=%u.%ums(%u) iat=%u.%ums(%u) di8=%u.%ums(%u) direct=%u.%ums",
                  (unsigned)g_prof_reports, (unsigned)g_present_count,
                  (unsigned)(total_us / 1000u), (unsigned)((total_us % 1000u) / 100u),
                  (unsigned)(d3d_us / 1000u),   (unsigned)((d3d_us % 1000u) / 100u), (unsigned)c_d3d,
                  (unsigned)(fn_us / 1000u),    (unsigned)((fn_us % 1000u) / 100u),  (unsigned)c_fn,
                  (unsigned)(iat_us / 1000u),   (unsigned)((iat_us % 1000u) / 100u), (unsigned)c_iat,
                  (unsigned)(di8_us / 1000u),   (unsigned)((di8_us % 1000u) / 100u), (unsigned)c_di8,
                  (unsigned)(dir_us / 1000u),   (unsigned)((dir_us % 1000u) / 100u));

        /* Print top 12 hotspots by self time */
        int used[PROF_TAB_SIZE];
        memset(used, 0, sizeof(used));
        for (int rank = 0; rank < 20; rank++) {
            int best = -1;
            uint64_t best_tb = 0u;
            for (uint32_t i = 0; i < PROF_TAB_SIZE; i++) {
                if (used[i] || g_prof_tab[i].key == 0u || g_prof_tab[i].calls == 0u) continue;
                if (g_prof_tab[i].self_tb > best_tb) {
                    best_tb = g_prof_tab[i].self_tb;
                    best = (int)i;
                }
            }
            if (best < 0 || best_tb == 0u) break;
            used[best] = 1;
            uint32_t k = g_prof_tab[best].key;
            uint64_t s_us = (g_prof_tab[best].self_tb * total_us) / f_tb;
            uint64_t i_us = (g_prof_tab[best].incl_tb * total_us) / f_tb;
            if ((k & 0xFFF00000u) == 0x7F100000u) {
                igi2_logf("PROF", "  #%d D3D8 iface=%u slot=%u calls=%u self=%u.%ums incl=%u.%ums",
                          rank + 1, (unsigned)((k >> 12) & 0xFu), (unsigned)((k >> 2) & 0xFFu),
                          (unsigned)g_prof_tab[best].calls,
                          (unsigned)(s_us / 1000u), (unsigned)((s_us % 1000u) / 100u),
                          (unsigned)(i_us / 1000u), (unsigned)((i_us % 1000u) / 100u));
            } else if ((k & 0xFFF00000u) == 0x7F000000u) {
                uint32_t idx = (k - 0x7F000000u) >> 2;
                const char *nm = (idx < g_guest_import_count && g_guest_imports[idx].name)
                                 ? g_guest_imports[idx].name : "?";
                igi2_logf("PROF", "  #%d IAT %s calls=%u self=%u.%ums incl=%u.%ums",
                          rank + 1, nm, (unsigned)g_prof_tab[best].calls,
                          (unsigned)(s_us / 1000u), (unsigned)((s_us % 1000u) / 100u),
                          (unsigned)(i_us / 1000u), (unsigned)((i_us % 1000u) / 100u));
            } else if ((k & 0xFFF00000u) == 0x7E000000u) {
                const char *nm = g_prof_tab[best].label ? g_prof_tab[best].label : "?";
                igi2_logf("PROF", "  #%d API %s calls=%u self=%u.%ums incl=%u.%ums",
                          rank + 1, nm, (unsigned)g_prof_tab[best].calls,
                          (unsigned)(s_us / 1000u), (unsigned)((s_us % 1000u) / 100u),
                          (unsigned)(i_us / 1000u), (unsigned)((i_us % 1000u) / 100u));
            } else {
                igi2_logf("PROF", "  #%d FN 0x%08X calls=%u self=%u.%ums incl=%u.%ums",
                          rank + 1, (unsigned)k, (unsigned)g_prof_tab[best].calls,
                          (unsigned)(s_us / 1000u), (unsigned)((s_us % 1000u) / 100u),
                          (unsigned)(i_us / 1000u), (unsigned)((i_us % 1000u) / 100u));
            }
        }
        /* Also print top 6 hotspots by inclusive time (call tree roots) */
        memset(used, 0, sizeof(used));
        for (int rank = 0; rank < 10; rank++) {
            int best = -1;
            uint64_t best_tb = 0u;
            for (uint32_t i = 0; i < PROF_TAB_SIZE; i++) {
                if (used[i] || g_prof_tab[i].key == 0u || g_prof_tab[i].calls == 0u) continue;
                if (g_prof_tab[i].incl_tb > best_tb) {
                    best_tb = g_prof_tab[i].incl_tb;
                    best = (int)i;
                }
            }
            if (best < 0 || best_tb == 0u) break;
            used[best] = 1;
            uint32_t k = g_prof_tab[best].key;
            uint64_t s_us = (g_prof_tab[best].self_tb * total_us) / f_tb;
            uint64_t i_us = (g_prof_tab[best].incl_tb * total_us) / f_tb;
            if ((k & 0xFFF00000u) == 0x7F100000u) {
                igi2_logf("PROF_INCL", "  #%d D3D8 iface=%u slot=%u calls=%u incl=%u.%ums self=%u.%ums",
                          rank + 1, (unsigned)((k >> 12) & 0xFu), (unsigned)((k >> 2) & 0xFFu),
                          (unsigned)g_prof_tab[best].calls,
                          (unsigned)(i_us / 1000u), (unsigned)((i_us % 1000u) / 100u),
                          (unsigned)(s_us / 1000u), (unsigned)((s_us % 1000u) / 100u));
            } else if ((k & 0xFFF00000u) == 0x7F000000u || (k & 0xFFF00000u) == 0x7E000000u) {
                const char *nm = g_prof_tab[best].label ? g_prof_tab[best].label : "?";
                igi2_logf("PROF_INCL", "  #%d API %s calls=%u incl=%u.%ums self=%u.%ums",
                          rank + 1, nm, (unsigned)g_prof_tab[best].calls,
                          (unsigned)(i_us / 1000u), (unsigned)((i_us % 1000u) / 100u),
                          (unsigned)(s_us / 1000u), (unsigned)((s_us % 1000u) / 100u));
            } else {
                igi2_logf("PROF_INCL", "  #%d FN 0x%08X calls=%u incl=%u.%ums self=%u.%ums",
                          rank + 1, (unsigned)k, (unsigned)g_prof_tab[best].calls,
                          (unsigned)(i_us / 1000u), (unsigned)((i_us % 1000u) / 100u),
                          (unsigned)(s_us / 1000u), (unsigned)((s_us % 1000u) / 100u));
            }
        }
        return;
    }

    if (g_prof_reports < 5u && g_present_count > 300u &&
        dt_ms >= 45u && dt_ms < 2000u &&
        (g_present_count - g_last_prof_present) >= 40u) {
        memset(g_prof_tab, 0, sizeof(g_prof_tab));
        g_prof_sp = 0;
        g_prof_frame_start_ns = now_ns;
        g_prof_frame_start_tb = prof_now_tb();
        g_prof_active = 1;
    }
}
#else
int igi2_prof_active = 0;
#define g_prof_active 0
static inline int prof_push(uint32_t key, const char *label) {
    (void)key; (void)label;
    return -1;
}
static inline void prof_pop(int sp) {
    (void)sp;
}
int igi2_prof_enter_fn(uint32_t va) {
    (void)va;
    return -1;
}
void igi2_prof_exit_fn(int sp) {
    (void)sp;
}
static inline void prof_on_present(void) {}
#endif

/* Flat base pointer symbol expected by recomp.h (unused when sparse macros are active) */
uint8_t *g_mem = NULL;
uint32_t g_current_thunk = 0;

/* ---- Synthetic IAT Import Thunk Table (0x7F000000 .. 0x7F0FFFFF) ---- */
#define IAT_THUNK_BASE 0x7F000000u
#define IAT_THUNK_END  0x7F0FFFFFu

static int g_iat_bound = 0;

void igi2_init_iat_thunks(void) {
    if (g_iat_bound) return;
    g_iat_bound = 1;
    for (uint32_t i = 0; i < g_guest_import_count; i++) {
        uint32_t slot = g_guest_imports[i].slot;
        if (slot) {
            igi2_wr32(slot, IAT_THUNK_BASE + i * 4u);
        }
    }
    igi2_logf("BOOT", "Recomp table: %u funcs, %u imports (hash_mask=0x%X)",
              (unsigned)g_guest_func_count,
              (unsigned)g_guest_import_count,
              (unsigned)g_guest_func_hash_mask);
}

static int route_import_by_name(Ctx *c, const char *dll, const char *name, uint32_t tag_va) {
    uint32_t eax_out = c->r[0];
    uint32_t esp_in  = c->r[4];
    uint32_t esp_io  = esp_in;
    int handled = 0;
    int prof_sp = -1;
    if (__builtin_expect(g_prof_active && tag_va == 0u, 0)) {
        prof_sp = prof_push(0x7E000000u | (hash_str(name) & 0xFFFFFu), name);
    }

    if (g_api_trace_n >= 168u && g_api_trace_n < 215u) {
        igi2_logf("API_PRE", "#%u %s!%s esp=0x%08X a1=0x%08X a2=0x%08X a3=0x%08X",
                  (unsigned)(g_api_trace_n + 1u),
                  dll ? dll : "?", name ? name : "?",
                  (unsigned)esp_in,
                  (unsigned)igi2_rd32(esp_in + 4u),
                  (unsigned)igi2_rd32(esp_in + 8u),
                  (unsigned)igi2_rd32(esp_in + 12u));
    }

    if (dll && (strcmp(dll, "mss32.dll") == 0 || strcmp(dll, "MSS32.DLL") == 0)) {
        handled = mss32_dispatch(name, &esp_io, &eax_out);
    }
    if (!handled && dll && name) {
        handled = win32_dispatch(dll, name, &esp_io, &eax_out);
    }

    if (!handled) {
        uint32_t key = hash_str(dll) ^ (hash_str(name) * 31u);
        if (!seen_before(g_seen_imp, &g_seen_imp_n, key)) {
            igi2_logf("IMPORT_MISS", "%s!%s (va=0x%08X esp=0x%08X)",
                      dll ? dll : "?", name ? name : "?",
                      (unsigned)tag_va, (unsigned)esp_in);
        }
        eax_out = 0;
        esp_io += 4u; /* pop return address safely */
    } else if (g_api_trace_n < MAX_API_TRACE) {
        g_api_trace_n++;
        igi2_logf("API", "#%u %s!%s -> eax=0x%08X esp:0x%08X->0x%08X",
                  (unsigned)g_api_trace_n,
                  dll ? dll : "?", name ? name : "?",
                  (unsigned)eax_out, (unsigned)esp_in, (unsigned)esp_io);
    }
    c->r[0] = eax_out;
    c->r[4] = esp_io;
    if (__builtin_expect(prof_sp >= 0, 0)) prof_pop(prof_sp);
    return 1;
}

/* Called by weak stubs in import_stubs.c (e.g. "KERNEL32.dll!CreateFileA") */
void rt_missing_import(Ctx *c, const char *full_name) {
    char dll_buf[64];
    const char *bang = full_name ? strchr(full_name, '!') : NULL;
    if (bang) {
        size_t dlen = (size_t)(bang - full_name);
        if (dlen >= sizeof(dll_buf)) dlen = sizeof(dll_buf) - 1;
        memcpy(dll_buf, full_name, dlen);
        dll_buf[dlen] = '\0';
        route_import_by_name(c, dll_buf, bang + 1, 0u);
    } else {
        route_import_by_name(c, "?", full_name ? full_name : "?", 0u);
    }
}

static int dispatch_iat_thunk(Ctx *c, uint32_t va) {
    if (va < IAT_THUNK_BASE || va >= IAT_THUNK_END) return 0;
    uint32_t idx = (va - IAT_THUNK_BASE) >> 2;
    if (idx >= g_guest_import_count) return 0;

    const GuestImport *imp = &g_guest_imports[idx];
    g_current_thunk = va;
    if (imp->fn) {
        imp->fn(c);
        return 1;
    }
    return route_import_by_name(c, imp->dll, imp->name, va);
}

/* ---- Guest Function Hash Lookup ---- */
static const GuestFunc *lookup_guest_func(uint32_t addr) {
    if (g_guest_func_hash_mask != 0u) {
        uint32_t h = GUEST_FUNC_HASH(addr) & g_guest_func_hash_mask;
        for (uint32_t step = 0; step <= g_guest_func_hash_mask; step++) {
            const GuestFunc *gf = &g_guest_func_hash[(h + step) & g_guest_func_hash_mask];
            if (gf->addr == addr) return gf;
            if (gf->addr == 0u) break;
        }
    }
    for (uint32_t i = 0; i < g_guest_func_count; i++) {
        if (g_guest_funcs[i].addr == addr) return &g_guest_funcs[i];
    }
    return NULL;
}

/* ---- Native libjpeg 8x8 AAN Fast Integer IDCT (0x00659914 / 0x0065B44F) ----
 * Replaces x86 16-bit imul16 path in jpeg_idct_ifast (exact jidctfst.c CONST_BITS=8,
 * PASS1_BITS=2, final shift >>5 + RANGE_MASK 0x3FF). */
static void igi2_jpeg_idct_ifast_native(uint32_t coef_block,
                                        uint32_t quantptr,
                                        uint32_t output_buf,
                                        uint32_t output_col,
                                        uint32_t range_limit) {
    int16_t ws[64];
    for (uint32_t ctr = 0; ctr < 8u; ctr++) {
        int16_t in0 = (int16_t)igi2_rd16(coef_block + ( 0u + ctr) * 2u);
        int16_t in1 = (int16_t)igi2_rd16(coef_block + ( 8u + ctr) * 2u);
        int16_t in2 = (int16_t)igi2_rd16(coef_block + (16u + ctr) * 2u);
        int16_t in3 = (int16_t)igi2_rd16(coef_block + (24u + ctr) * 2u);
        int16_t in4 = (int16_t)igi2_rd16(coef_block + (32u + ctr) * 2u);
        int16_t in5 = (int16_t)igi2_rd16(coef_block + (40u + ctr) * 2u);
        int16_t in6 = (int16_t)igi2_rd16(coef_block + (48u + ctr) * 2u);
        int16_t in7 = (int16_t)igi2_rd16(coef_block + (56u + ctr) * 2u);
        int16_t q0  = (int16_t)igi2_rd16(quantptr   + ( 0u + ctr) * 2u);
        if ((in1 | in2 | in3 | in4 | in5 | in6 | in7) == 0) {
            int16_t dcval = (int16_t)((int32_t)in0 * (int32_t)q0);
            ws[ 0u + ctr] = dcval; ws[ 8u + ctr] = dcval;
            ws[16u + ctr] = dcval; ws[24u + ctr] = dcval;
            ws[32u + ctr] = dcval; ws[40u + ctr] = dcval;
            ws[48u + ctr] = dcval; ws[56u + ctr] = dcval;
            continue;
        }
        int16_t q1 = (int16_t)igi2_rd16(quantptr + ( 8u + ctr) * 2u);
        int16_t q2 = (int16_t)igi2_rd16(quantptr + (16u + ctr) * 2u);
        int16_t q3 = (int16_t)igi2_rd16(quantptr + (24u + ctr) * 2u);
        int16_t q4 = (int16_t)igi2_rd16(quantptr + (32u + ctr) * 2u);
        int16_t q5 = (int16_t)igi2_rd16(quantptr + (40u + ctr) * 2u);
        int16_t q6 = (int16_t)igi2_rd16(quantptr + (48u + ctr) * 2u);
        int16_t q7 = (int16_t)igi2_rd16(quantptr + (56u + ctr) * 2u);

        int32_t tmp0 = (int16_t)((int32_t)in0 * (int32_t)q0);
        int32_t tmp1 = (int16_t)((int32_t)in2 * (int32_t)q2);
        int32_t tmp2 = (int16_t)((int32_t)in4 * (int32_t)q4);
        int32_t tmp3 = (int16_t)((int32_t)in6 * (int32_t)q6);
        int32_t tmp10 = tmp0 + tmp2;
        int32_t tmp11 = tmp0 - tmp2;
        int32_t tmp13 = tmp1 + tmp3;
        int32_t tmp12 = (((tmp1 - tmp3) * 362) >> 8) - tmp13;
        tmp0 = tmp10 + tmp13;
        tmp3 = tmp10 - tmp13;
        tmp1 = tmp11 + tmp12;
        tmp2 = tmp11 - tmp12;

        int32_t tmp4 = (int16_t)((int32_t)in1 * (int32_t)q1);
        int32_t tmp5 = (int16_t)((int32_t)in3 * (int32_t)q3);
        int32_t tmp6 = (int16_t)((int32_t)in5 * (int32_t)q5);
        int32_t tmp7 = (int16_t)((int32_t)in7 * (int32_t)q7);
        int32_t z13 = tmp6 + tmp5;
        int32_t z10 = tmp6 - tmp5;
        int32_t z11 = tmp4 + tmp7;
        int32_t z12 = tmp4 - tmp7;
        tmp7  = z11 + z13;
        tmp11 = ((z11 - z13) * 362) >> 8;
        int32_t z5 = ((z10 + z12) * 473) >> 8;
        tmp10 = ((z12 * 277) >> 8) - z5;
        tmp12 = ((z10 * -669) >> 8) + z5;
        tmp6  = tmp12 - tmp7;
        tmp5  = tmp11 - tmp6;
        tmp4  = tmp10 + tmp5;

        ws[ 0u + ctr] = (int16_t)(tmp0 + tmp7);
        ws[56u + ctr] = (int16_t)(tmp0 - tmp7);
        ws[ 8u + ctr] = (int16_t)(tmp1 + tmp6);
        ws[48u + ctr] = (int16_t)(tmp1 - tmp6);
        ws[16u + ctr] = (int16_t)(tmp2 + tmp5);
        ws[40u + ctr] = (int16_t)(tmp2 - tmp5);
        ws[32u + ctr] = (int16_t)(tmp3 + tmp4);
        ws[24u + ctr] = (int16_t)(tmp3 - tmp4);
    }

    for (uint32_t ctr = 0; ctr < 8u; ctr++) {
        uint32_t outptr = igi2_rd32(output_buf + ctr * 4u) + output_col;
        const int16_t *row = &ws[ctr * 8u];
        int32_t tmp10 = (int32_t)row[0] + (int32_t)row[4];
        int32_t tmp11 = (int32_t)row[0] - (int32_t)row[4];
        int32_t tmp13 = (int32_t)row[2] + (int32_t)row[6];
        int32_t tmp12 = ((((int32_t)row[2] - (int32_t)row[6]) * 362) >> 8) - tmp13;
        int32_t tmp0 = tmp10 + tmp13;
        int32_t tmp3 = tmp10 - tmp13;
        int32_t tmp1 = tmp11 + tmp12;
        int32_t tmp2 = tmp11 - tmp12;

        int32_t z13 = (int32_t)row[5] + (int32_t)row[3];
        int32_t z10 = (int32_t)row[5] - (int32_t)row[3];
        int32_t z11 = (int32_t)row[1] + (int32_t)row[7];
        int32_t z12 = (int32_t)row[1] - (int32_t)row[7];
        int32_t tmp7  = z11 + z13;
        tmp11 = ((z11 - z13) * 362) >> 8;
        int32_t z5 = ((z10 + z12) * 473) >> 8;
        tmp10 = ((z12 * 277) >> 8) - z5;
        tmp12 = ((z10 * -669) >> 8) + z5;
        int32_t tmp6 = tmp12 - tmp7;
        int32_t tmp5 = tmp11 - tmp6;
        int32_t tmp4 = tmp10 + tmp5;

        igi2_wr8(outptr + 0u, igi2_rd8(range_limit + ((uint32_t)(((int16_t)(tmp0 + tmp7)) >> 5) & 0x3FFu)));
        igi2_wr8(outptr + 7u, igi2_rd8(range_limit + ((uint32_t)(((int16_t)(tmp0 - tmp7)) >> 5) & 0x3FFu)));
        igi2_wr8(outptr + 1u, igi2_rd8(range_limit + ((uint32_t)(((int16_t)(tmp1 + tmp6)) >> 5) & 0x3FFu)));
        igi2_wr8(outptr + 6u, igi2_rd8(range_limit + ((uint32_t)(((int16_t)(tmp1 - tmp6)) >> 5) & 0x3FFu)));
        igi2_wr8(outptr + 2u, igi2_rd8(range_limit + ((uint32_t)(((int16_t)(tmp2 + tmp5)) >> 5) & 0x3FFu)));
        igi2_wr8(outptr + 5u, igi2_rd8(range_limit + ((uint32_t)(((int16_t)(tmp2 - tmp5)) >> 5) & 0x3FFu)));
        igi2_wr8(outptr + 4u, igi2_rd8(range_limit + ((uint32_t)(((int16_t)(tmp3 + tmp4)) >> 5) & 0x3FFu)));
        igi2_wr8(outptr + 3u, igi2_rd8(range_limit + ((uint32_t)(((int16_t)(tmp3 - tmp4)) >> 5) & 0x3FFu)));
    }
}

/* ---- MSVC memcpy/memmove TrailUp/TrailDown jump-table handler ---- */
static int try_exec_msvc_memcpy_tail(Ctx *c, uint32_t target) {
    if (target < 0x00400000u || target >= 0x00800000u) return 0;
    /* Pass 1: verify instruction sequence ends cleanly with RET (0xC3) within 32 bytes */
    uint32_t pc = target;
    int saw_ret = 0;
    for (int step = 0; step < 24; step++) {
        uint8_t b0 = igi2_rd8(pc);
        if (b0 == 0x8Au) {
            uint8_t b1 = igi2_rd8(pc + 1u);
            if (b1 == 0x06u) { pc += 2u; continue; }            /* mov al, [esi] */
            if (b1 == 0x46u) { pc += 3u; continue; }            /* mov al, [esi+disp8] */
            return 0;
        } else if (b0 == 0x88u) {
            uint8_t b1 = igi2_rd8(pc + 1u);
            if (b1 == 0x07u) { pc += 2u; continue; }            /* mov [edi], al */
            if (b1 == 0x47u) { pc += 3u; continue; }            /* mov [edi+disp8], al */
            return 0;
        } else if (b0 == 0x8Bu) {
            uint8_t b1 = igi2_rd8(pc + 1u);
            if (b1 == 0x45u && igi2_rd8(pc + 2u) == 0x08u) { pc += 3u; continue; } /* mov eax, [ebp+8] */
            if (b1 == 0xE5u) { pc += 2u; continue; }            /* mov esp, ebp */
            return 0;
        } else if (b0 == 0xEB) {
            int8_t rel = (int8_t)igi2_rd8(pc + 1u);
            pc = (uint32_t)((int32_t)pc + 2 + (int32_t)rel);
            continue;
        } else if (b0 == 0x5Eu || b0 == 0x5Fu || b0 == 0x5Du || b0 == 0xC9u || b0 == 0xFCu || b0 == 0x90u) {
            pc += 1u; continue;                                 /* pop esi/edi/ebp / leave / cld / nop */
        } else if (b0 == 0xC3u) {
            saw_ret = 1;
            break;
        } else {
            return 0;
        }
    }
    if (!saw_ret) return 0;

    /* Pass 2: execute exact tail-copy + epilogue */
    static uint32_t s_tail_logged = 0u;
    if (s_tail_logged < 4u) {
        s_tail_logged++;
        igi2_logf("CRT", "memcpy_tail #%u target=0x%08X esi=0x%08X edi=0x%08X esp=0x%08X ebp=0x%08X",
                  (unsigned)s_tail_logged, (unsigned)target,
                  (unsigned)c->r[6], (unsigned)c->r[7], (unsigned)c->r[4], (unsigned)c->r[5]);
    }
    pc = target;
    for (int step = 0; step < 24; step++) {
        uint8_t b0 = igi2_rd8(pc);
        if (b0 == 0x8Au) {
            uint8_t b1 = igi2_rd8(pc + 1u);
            if (b1 == 0x06u) {
                uint8_t v = igi2_rd8(c->r[6]);
                c->r[0] = (c->r[0] & 0xFFFFFF00u) | (uint32_t)v;
                pc += 2u;
            } else {
                int8_t d = (int8_t)igi2_rd8(pc + 2u);
                uint8_t v = igi2_rd8((uint32_t)((int32_t)c->r[6] + (int32_t)d));
                c->r[0] = (c->r[0] & 0xFFFFFF00u) | (uint32_t)v;
                pc += 3u;
            }
        } else if (b0 == 0x88u) {
            uint8_t b1 = igi2_rd8(pc + 1u);
            if (b1 == 0x07u) {
                igi2_wr8(c->r[7], (uint8_t)(c->r[0] & 0xFFu));
                pc += 2u;
            } else {
                int8_t d = (int8_t)igi2_rd8(pc + 2u);
                igi2_wr8((uint32_t)((int32_t)c->r[7] + (int32_t)d), (uint8_t)(c->r[0] & 0xFFu));
                pc += 3u;
            }
        } else if (b0 == 0x8Bu) {
            uint8_t b1 = igi2_rd8(pc + 1u);
            if (b1 == 0x45u) {
                c->r[0] = igi2_rd32(c->r[5] + 8u);
                pc += 3u;
            } else {
                c->r[4] = c->r[5];
                pc += 2u;
            }
        } else if (b0 == 0xEB) {
            int8_t rel = (int8_t)igi2_rd8(pc + 1u);
            pc = (uint32_t)((int32_t)pc + 2 + (int32_t)rel);
        } else if (b0 == 0xFCu || b0 == 0x90u) {
            pc += 1u;
        } else if (b0 == 0x5Eu) {
            c->r[6] = igi2_rd32(c->r[4]); c->r[4] += 4u; pc += 1u;
        } else if (b0 == 0x5Fu) {
            c->r[7] = igi2_rd32(c->r[4]); c->r[4] += 4u; pc += 1u;
        } else if (b0 == 0x5Du) {
            c->r[5] = igi2_rd32(c->r[4]); c->r[4] += 4u; pc += 1u;
        } else if (b0 == 0xC9u) {
            c->r[4] = c->r[5];
            c->r[5] = igi2_rd32(c->r[4]);
            c->r[4] += 4u;
            pc += 1u;
        } else if (b0 == 0xC3u) {
            c->r[4] += 4u; /* pop return address */
            return 1;
        }
    }
    return 1;
}

/* ---- Indirect Call / Jump Dispatchers ---- */
static uint32_t g_icall_null_n = 0u;
static uint32_t g_seen_null_ret[16];
static uint32_t g_seen_null_ret_n = 0u;

void rt_dispatch(Ctx *c, uint32_t target) {
    if (target == 0u) {
        uint32_t esp_now = c->r[4];
        uint32_t ret_va  = igi2_rd32(esp_now);
        if (g_icall_null_n < 12u) {
            g_icall_null_n++;
            igi2_logf("ICALL_NULL",
                      "#%u ret=0x%08X esp=0x%08X ebp=0x%08X eax=0x%08X ecx=0x%08X edx=0x%08X ebx=0x%08X esi=0x%08X edi=0x%08X",
                      (unsigned)g_icall_null_n, (unsigned)ret_va, (unsigned)esp_now,
                      (unsigned)c->r[5], (unsigned)c->r[0], (unsigned)c->r[1],
                      (unsigned)c->r[2], (unsigned)c->r[3], (unsigned)c->r[6], (unsigned)c->r[7]);
            igi2_logf("ICALL_NULL_STK",
                      "stk[0..5]=%08X %08X %08X %08X %08X %08X",
                      (unsigned)igi2_rd32(esp_now + 0u),  (unsigned)igi2_rd32(esp_now + 4u),
                      (unsigned)igi2_rd32(esp_now + 8u),  (unsigned)igi2_rd32(esp_now + 12u),
                      (unsigned)igi2_rd32(esp_now + 16u), (unsigned)igi2_rd32(esp_now + 20u));
            if (ret_va >= 0x00400080u && ret_va < 0x00800000u &&
                !seen_before(g_seen_null_ret, &g_seen_null_ret_n, ret_va)) {
                log_x86_bytes("ICALL_NULL_RET", ret_va - 24u, 32u);
            }
        }
        /* Break out of 0x0056A3C0 dispatch loop cleanly if it hits a null handler */
        if (ret_va == 0x0056A3D9u) {
            igi2_wr32(c->r[6] + 0x2Cu, 1u);
        }
        c->r[4] += 4u; /* MUST pop return address so ESP never leaks */
        return;
    }

    /* 1. D3D8 COM methods (0x7F100000..0x7F1FFFFF) */
    if ((target & 0xFFF00000u) == 0x7F100000u) {
        uint32_t esp_in = c->r[4];
        if (__builtin_expect(!g_seen_begin_scene, 0)) {
            uint32_t iface = (target >> 12) & 0xFu;
            uint32_t slot  = (target >> 2) & 0xFFu;
            if (iface == 1u && slot == 15u) {
                igi2_logf("D3D8_PRE", "IDirect3D8::CreateDevice called (esp=0x%08X)", (unsigned)esp_in);
            }
            if (iface == 2u && slot == 34u) {
                g_seen_begin_scene = 1;
            }
        }
        if (d3d8_com_dispatch(target, &c->r[4], &c->r[0])) {
            if (__builtin_expect(g_d3d_trace_n < MAX_COM_TRACE, 0)) {
                g_d3d_trace_n++;
                igi2_logf("D3D8_COM", "#%u iface=%u slot=%u -> eax=0x%08X esp:0x%08X->0x%08X",
                          (unsigned)g_d3d_trace_n, (unsigned)((target >> 12) & 0xFu),
                          (unsigned)((target >> 2) & 0xFFu), (unsigned)c->r[0],
                          (unsigned)esp_in, (unsigned)c->r[4]);
            }
            if (__builtin_expect((target & 0xFFF0FFFCu) == 0x7F10203Cu, 0)) {
                prof_on_present();
            }
            return;
        }
    }

    /* 2. DirectInput8 COM methods (0x7F200000..0x7F2FFFFF) */
    if ((target & 0xFFF00000u) == 0x7F200000u) {
        uint32_t esp_in = c->r[4];
        if (dinput8_com_dispatch(target, &c->r[4], &c->r[0])) {
            if (__builtin_expect(g_di8_trace_n < MAX_COM_TRACE, 0)) {
                g_di8_trace_n++;
                igi2_logf("DI8_COM", "#%u iface=%u slot=%u -> eax=0x%08X esp:0x%08X->0x%08X",
                          (unsigned)g_di8_trace_n, (unsigned)((target >> 12) & 0xFu),
                          (unsigned)((target >> 2) & 0xFFu), (unsigned)c->r[0],
                          (unsigned)esp_in, (unsigned)c->r[4]);
            }
            return;
        }
    }

    /* 3. Dynamic GetProcAddress thunks (Direct3DCreate8 / DirectInput8Create) */
    if (target == 0x7F0F0001u) {
        route_import_by_name(c, "d3d8.dll", "Direct3DCreate8", target);
        return;
    }
    if (target == 0x7F0F0002u) {
        route_import_by_name(c, "dinput8.dll", "DirectInput8Create", target);
        return;
    }

    /* 4. IAT import thunks (0x7F000000..0x7F0FFFFF) */
    if (dispatch_iat_thunk(c, target)) return;

    /* 4b. Intercept MSVC CRT SSE2/CPUID check (0x006660E7):
     * Its pushf/popf + cpuid sequence shifts ESP in the static lift and
     * corrupts EDI (0x006AB028 -> 0x006AB01C) inside _cinit, causing _cinit
     * to skip __initstdio (0x006668E7) so _nstream stays 0 and every fopen()
     * fails without ever calling CreateFileA. */
    if (target == 0x006660E7u) {
        igi2_wr32(0x0834F2C8u, 0u);
        igi2_wr32(0x0834F2C4u, 0u);
        c->r[0] = 0u;
        c->r[4] += 4u;
        igi2_logf("CRT", "Intercepted 0x006660E7 (cpuid/SSE2 check) -> SSE2=0, EDI preserved");
        return;
    }

    /* 4c. Intercept libjpeg jpeg_idct_ifast (0x00659914) to run native C AAN IDCT
     * instead of x86 imul16 inner loop (0x0065B44F). */
    if (target == 0x00659914u) {
        uint32_t esp_in      = c->r[4];
        uint32_t cinfo       = igi2_rd32(esp_in +  4u);
        uint32_t compptr     = igi2_rd32(esp_in +  8u);
        uint32_t coef_block  = igi2_rd32(esp_in + 12u);
        uint32_t output_buf  = igi2_rd32(esp_in + 16u);
        uint32_t output_col  = igi2_rd32(esp_in + 20u);
        uint32_t range_limit = igi2_rd32(cinfo + 0x11Cu) + 0x80u;
        uint32_t quantptr    = igi2_rd32(compptr + 0x50u);
        igi2_jpeg_idct_ifast_native(coef_block, quantptr, output_buf, output_col, range_limit);
        c->r[4] = esp_in + 4u; /* cdecl: pop return address only */
        return;
    }

    /* 5. Recompiled guest function */
    const GuestFunc *gf = lookup_guest_func(target);
    if (gf && (gf->fn || gf->fast)) {
        if (__builtin_expect(g_seen_begin_scene, 1)) {
            if (gf->fn) {
                gf->fn(c);
            } else {
                uint64_t res = gf->fast(c, c->r[4], c->r[1], c->r[0]);
                c->r[0] = (uint32_t)(res & 0xFFFFFFFFu);
                c->r[4] = (uint32_t)(res >> 32);
            }
            return;
        }
        uint32_t esp_before = c->r[4];
        uint32_t ret_va     = igi2_rd32(esp_before);
        if (gf->fn) {
            gf->fn(c);
        } else {
            uint64_t res = gf->fast(c, c->r[4], c->r[1], c->r[0]);
            c->r[0] = (uint32_t)(res & 0xFFFFFFFFu);
            c->r[4] = (uint32_t)(res >> 32);
        }
        uint32_t esp_after = c->r[4];
        if (esp_before < 0x09200000u && esp_after >= 0x09200000u && g_esp_jump_n < 12u) {
            g_esp_jump_n++;
            igi2_logf("ESP_JUMP",
                      "#%u target=0x%08X ret=0x%08X esp:0x%08X->0x%08X ebp=0x%08X eax=0x%08X ebx=0x%08X edi=0x%08X",
                      (unsigned)g_esp_jump_n, (unsigned)target, (unsigned)ret_va,
                      (unsigned)esp_before, (unsigned)esp_after,
                      (unsigned)c->r[5], (unsigned)c->r[0], (unsigned)c->r[3], (unsigned)c->r[7]);
        }
        if (esp_before >= 0x09100000u && esp_after < 0x09100000u && g_esp_drop_n < 8u) {
            g_esp_drop_n++;
            igi2_logf("ESP_DROP",
                      "#%u target=0x%08X ret=0x%08X esp:0x%08X->0x%08X ebp=0x%08X eax=0x%08X ebx=0x%08X esi=0x%08X edi=0x%08X",
                      (unsigned)g_esp_drop_n, (unsigned)target, (unsigned)ret_va,
                      (unsigned)esp_before, (unsigned)esp_after,
                      (unsigned)c->r[5], (unsigned)c->r[0], (unsigned)c->r[3], (unsigned)c->r[6], (unsigned)c->r[7]);
            if (target >= 0x00400000u && target < 0x00800000u) {
                log_x86_bytes("ESP_DROP_FN", target, 64u);
            }
        }
        return;
    }

    if (try_exec_msvc_memcpy_tail(c, target)) {
        return;
    }

    if (!seen_before(g_seen_icall, &g_seen_icall_n, target)) {
        uint32_t esp_now = c->r[4];
        uint32_t ret_va  = igi2_rd32(esp_now);
        igi2_logf("ICALL_MISS",
                  "target=0x%08X ret=0x%08X esp=0x%08X ebp=0x%08X eax=0x%08X ecx=0x%08X edx=0x%08X ebx=0x%08X esi=0x%08X edi=0x%08X",
                  (unsigned)target, (unsigned)ret_va, (unsigned)esp_now,
                  (unsigned)c->r[5], (unsigned)c->r[0], (unsigned)c->r[1],
                  (unsigned)c->r[2], (unsigned)c->r[3], (unsigned)c->r[6], (unsigned)c->r[7]);
        igi2_logf("ICALL_STK",
                  "stk[0..5]=%08X %08X %08X %08X %08X %08X | tgt[0..3]=%08X %08X %08X %08X",
                  (unsigned)igi2_rd32(esp_now + 0u),  (unsigned)igi2_rd32(esp_now + 4u),
                  (unsigned)igi2_rd32(esp_now + 8u),  (unsigned)igi2_rd32(esp_now + 12u),
                  (unsigned)igi2_rd32(esp_now + 16u), (unsigned)igi2_rd32(esp_now + 20u),
                  (unsigned)igi2_rd32(target + 0u),   (unsigned)igi2_rd32(target + 4u),
                  (unsigned)igi2_rd32(target + 8u),   (unsigned)igi2_rd32(target + 12u));
        if (ret_va >= 0x00400080u && ret_va < 0x00800000u) {
            log_x86_bytes("ICALL_RET", ret_va - 24u, 32u);
            if (esp_now < 0x09100000u) {
                log_x86_bytes("ICALL_PRE", ret_va - 96u, 72u);
                igi2_logf("ICALL_DUMP", "m0=%08X %08X %08X %08X | tbl=%08X %08X %08X %08X",
                          (unsigned)igi2_rd32(0x00000000u), (unsigned)igi2_rd32(0x00000004u),
                          (unsigned)igi2_rd32(0x00000014u), (unsigned)igi2_rd32(0x0000002Cu),
                          (unsigned)igi2_rd32(0x084D5A68u), (unsigned)igi2_rd32(0x084D5A80u),
                          (unsigned)igi2_rd32(0x084D5A98u), (unsigned)igi2_rd32(0x084D5AB0u));
            }
        }
    }
    c->r[4] += 4u; /* pop return address */
}

static uint32_t g_esp_low_n = 0u;
static uint32_t g_seen_low_fn[16];
static uint32_t g_seen_low_fn_n = 0u;
static uint32_t g_seen_low_ret[16];
static uint32_t g_seen_low_ret_n = 0u;

static uint32_t log_esp_low(Ctx *c, uint32_t target, uint32_t esp, uint32_t ecx, uint32_t eax) {
    if (esp >= 0x09380000u || g_esp_low_n >= 10u) return 0u;
    uint32_t id = ++g_esp_low_n;
    uint32_t rv = igi2_rd32(esp);
    igi2_logf("ESP_LOW",
              "#%u target=0x%08X ret=0x%08X esp=0x%08X ebp=0x%08X eax=0x%08X ecx=0x%08X edx=0x%08X ebx=0x%08X esi=0x%08X edi=0x%08X",
              (unsigned)id, (unsigned)target, (unsigned)rv, (unsigned)esp,
              (unsigned)c->r[5], (unsigned)eax, (unsigned)ecx,
              (unsigned)c->r[2], (unsigned)c->r[3], (unsigned)c->r[6], (unsigned)c->r[7]);
    igi2_logf("ESP_LOW_STK",
              "#%u stk[0..7]=%08X %08X %08X %08X %08X %08X %08X %08X",
              (unsigned)id,
              (unsigned)igi2_rd32(esp + 0u),  (unsigned)igi2_rd32(esp + 4u),
              (unsigned)igi2_rd32(esp + 8u),  (unsigned)igi2_rd32(esp + 12u),
              (unsigned)igi2_rd32(esp + 16u), (unsigned)igi2_rd32(esp + 20u),
              (unsigned)igi2_rd32(esp + 24u), (unsigned)igi2_rd32(esp + 28u));
    if (g_seen_low_fn_n < 4u && target >= 0x00400000u && target < 0x00800000u &&
        !seen_before(g_seen_low_fn, &g_seen_low_fn_n, target)) {
        log_x86_bytes("ESP_LOW_FN", target, 64u);
    }
    if (g_seen_low_ret_n < 4u && rv >= 0x00400080u && rv < 0x00800000u &&
        !seen_before(g_seen_low_ret, &g_seen_low_ret_n, rv)) {
        log_x86_bytes("ESP_LOW_RET", rv - 24u, 48u);
    }
    return id;
}

/* v19 one-shot static x86 hex dump (called once from hle_00579490 on first gameplay hit) */
static void v21_dump_bytes(FILE *dfp, const char *tag, uint32_t va, uint32_t len) {
    igi2_logf(tag, "BYTES va=0x%08X len=%u", (unsigned)va, (unsigned)len);
    if (dfp) fprintf(dfp, "[%s] BYTES va=0x%08X len=%u\n", tag, (unsigned)va, (unsigned)len);
    static const char hx[] = "0123456789ABCDEF";
    char line[80];
    for (uint32_t off = 0u; off < len; off += 32u) {
        int p = 0;
        uint32_t chunk = (len - off < 32u) ? (len - off) : 32u;
        for (uint32_t j = 0u; j < chunk; j++) {
            uint8_t b = igi2_rd8(va + off + j);
            line[p++] = hx[(b >> 4) & 0xFu];
            line[p++] = hx[b & 0xFu];
        }
        line[p] = '\0';
        igi2_logf(tag, "+%03X: %s", (unsigned)off, line);
        if (dfp) fprintf(dfp, "[%s] +%03X: %s\n", tag, (unsigned)off, line);
    }
    if (dfp) fflush(dfp);
}

/* v69: Forward-declare fast inline page-table helpers so all 285 hle_rd/wr_f32 sites inline */
static inline uint32_t rt_fast_rd32(uint32_t addr);
static inline void     rt_fast_wr32(uint32_t addr, uint32_t val);

static inline float hle_rd_f32(uint32_t va) {
    uint32_t u = rt_fast_rd32(va);
    float f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

static inline void hle_wr_f32(uint32_t va, float f) {
    uint32_t u;
    memcpy(&u, &f, sizeof(u));
    rt_fast_wr32(va, u);
}

static inline double hle_rd_f64(uint32_t va) {
    uint64_t lo = (uint64_t)rt_fast_rd32(va);
    uint64_t hi = (uint64_t)rt_fast_rd32(va + 4u);
    uint64_t u = lo | (hi << 32);
    double d;
    memcpy(&d, &u, sizeof(d));
    return d;
}

static inline void hle_wr_f64(uint32_t va, double d) {
    uint64_t u;
    memcpy(&u, &d, sizeof(u));
    rt_fast_wr32(va,      (uint32_t)(u & 0xFFFFFFFFu));
    rt_fast_wr32(va + 4u, (uint32_t)(u >> 32));
}

static inline float hle_fast_exp_neg(float d) {
    if (d <= 0.0f) return 1.0f;
    if (d >= 12.0f) return 0.0f;
    float x = d * 1.44269504f;
    int n = (int)x;
    float f = x - (float)n;
    float p = 1.0f + f * (-0.69314718f + f * (0.24022650f - 0.05550411f * f));
    uint32_t bits = (uint32_t)(127 - n) << 23;
    float pow2;
    memcpy(&pow2, &bits, 4u);
    return p * pow2;
}

static void hle_00579490(Ctx *c);
static void hle_0057A660_inner(Ctx *c, uint32_t edi);
static void hle_005AB030(Ctx *c);
static void hle_005BAD60(Ctx *c);
static void hle_00588050(Ctx *c);
static void hle_005BC940(Ctx *c);
static void hle_005BB910(Ctx *c);
static void hle_005BAFC0(Ctx *c);
static void hle_005F9950(Ctx *c);
static void hle_005921F0(Ctx *c);
static void hle_005F9860(Ctx *c);
static void hle_005F95F0(Ctx *c);
static void hle_005F61D0(Ctx *c);
static void hle_005FC1A0(Ctx *c);
static void hle_005F71E0(Ctx *c);
static void hle_005F8790(Ctx *c);
static void hle_00591780(Ctx *c);
static void hle_005E6FE0(Ctx *c);
static void hle_005830D0(Ctx *c);
static void hle_00580AA0(Ctx *c);
static void hle_00509850(Ctx *c);
static void hle_0059E0B0(Ctx *c);
static void hle_00468D90(Ctx *c);
static void hle_004E0A60(Ctx *c);
static void hle_005351B0(Ctx *c);
static void hle_0058E380(Ctx *c);
static void hle_005FDF50(Ctx *c);
static void hle_005CD2D0(Ctx *c);
static void hle_004F6280(Ctx *c);
static void hle_0058E5B0(Ctx *c);
static void hle_004EEF00(Ctx *c);
static void hle_004C3EE0(Ctx *c);
static void hle_0055A790(Ctx *c);
static void hle_0055A810(Ctx *c);
static void hle_00564B30(Ctx *c);
static void hle_005A9520(Ctx *c);
static void hle_0055FB50(Ctx *c);
static void hle_0057D700(Ctx *c);
static void hle_005E3390(Ctx *c);
static void hle_005E31F0(Ctx *c);
static void hle_005BA0A0(Ctx *c);
static void hle_005BA5A0(Ctx *c);
static void hle_00581BA0(Ctx *c);
static void hle_00550610(Ctx *c);

/* v84: 1024 sets x 2 ways = 16KB exact (same L1D footprint, kills direct-mapped conflict misses!) */
#define ICALL_CACHE_SETS 1024u
#define ICALL_CACHE_HASH(a) (((uint32_t)(a) * 0x9E3779B1u) >> 22)
typedef struct IcallCacheSet {
    uint32_t         a0;
    uint32_t         a1;
    const GuestFunc *g0;
    const GuestFunc *g1;
} IcallCacheSet;
static IcallCacheSet g_icall_cache[ICALL_CACHE_SETS];

static inline const GuestFunc *icall_cache_get(uint32_t target) {
    IcallCacheSet *s = &g_icall_cache[ICALL_CACHE_HASH(target)];
    if (__builtin_expect(s->a0 == target, 1)) return s->g0;
    if (s->a1 == target) {
        const GuestFunc *g = s->g1;
        s->a1 = s->a0; s->g1 = s->g0;
        s->a0 = target; s->g0 = g;
        return g;
    }
    return NULL;
}
static inline void icall_cache_put(uint32_t target, const GuestFunc *gf) {
    IcallCacheSet *s = &g_icall_cache[ICALL_CACHE_HASH(target)];
    if (s->a0 != target) {
        s->a1 = s->a0; s->g1 = s->g0;
        s->a0 = target; s->g0 = gf;
    } else {
        s->g0 = gf;
    }
}

static inline int rt_try_hle_dispatch(Ctx *c, uint32_t target) {
    if (__builtin_expect(target < 0x00468D90u || target > 0x005FDF50u, 1)) return 0;
    int psp = g_prof_active ? prof_push(target, NULL) : -1;
    switch (target) {
        case 0x00579490u: hle_00579490(c); break;
        case 0x0057A660u: hle_0057A660_inner(c, c->r[7]); c->r[4] += 4u; break;
        case 0x005AB030u: hle_005AB030(c); break;
        case 0x005BAD60u: hle_005BAD60(c); break;
        case 0x00588050u: hle_00588050(c); break;
        case 0x005BC940u: hle_005BC940(c); break;
        case 0x005BB910u: hle_005BB910(c); break;
        case 0x005BAFC0u: hle_005BAFC0(c); break;
        case 0x005F9950u: hle_005F9950(c); break;
        case 0x005921F0u: hle_005921F0(c); break;
        case 0x005F9860u: hle_005F9860(c); break;
        case 0x005F95F0u: hle_005F95F0(c); break;
        case 0x005F61D0u: hle_005F61D0(c); break;
        case 0x005FC1A0u: hle_005FC1A0(c); break;
        case 0x005F71E0u: hle_005F71E0(c); break;
        case 0x005F8790u: hle_005F8790(c); break;
        case 0x00591780u: hle_00591780(c); break;
        case 0x005E6FE0u: hle_005E6FE0(c); break;
        case 0x005830D0u: hle_005830D0(c); break;
        case 0x00580AA0u: hle_00580AA0(c); break;
        case 0x00509850u: hle_00509850(c); break;
        case 0x0059E0B0u: hle_0059E0B0(c); break;
        case 0x00468D90u: hle_00468D90(c); break;
        case 0x004E0A60u: hle_004E0A60(c); break;
        case 0x005351B0u: hle_005351B0(c); break;
        case 0x0058E380u: hle_0058E380(c); break;
        case 0x005FDF50u: hle_005FDF50(c); break;
        case 0x005CD2D0u: hle_005CD2D0(c); break;
        case 0x004F6280u: hle_004F6280(c); break;
        case 0x0058E5B0u: hle_0058E5B0(c); break;
        case 0x004EEF00u: hle_004EEF00(c); break;
        case 0x004C3EE0u: hle_004C3EE0(c); break;
        case 0x0055A790u: hle_0055A790(c); break;
        case 0x0055A810u: hle_0055A810(c); break;
        case 0x00564B30u: hle_00564B30(c); break;
        case 0x005A9520u: hle_005A9520(c); break;
        case 0x0055FB50u: hle_0055FB50(c); break;
        case 0x0057D700u: hle_0057D700(c); break;
        case 0x005E3390u: hle_005E3390(c); break;
        case 0x005E31F0u: hle_005E31F0(c); break;
        case 0x005BA0A0u: g_last_hle_va = 0x005BA0A0u; hle_005BA0A0(c); break;
        case 0x005BA5A0u: g_last_hle_va = 0x005BA5A0u; hle_005BA5A0(c); break;
        case 0x00581BA0u: g_last_hle_va = 0x00581BA0u; hle_00581BA0(c); break;
        case 0x00550610u: g_last_hle_va = 0x00550610u; hle_00550610(c); break;
        default:
            if (psp >= 0) prof_pop(psp);
            return 0;
    }
    if (psp >= 0) prof_pop(psp);
    return 1;
}

uint64_t rt_call_indirect_ic(Ctx *c, uint32_t target, uint32_t esp, uint32_t ecx, uint32_t eax,
                             const GuestFunc **ic) {
    /* Ultra-fast gameplay hot path (post-BeginScene): zero boot-debug branches */
    if (__builtin_expect(g_seen_begin_scene, 1)) {
        /* v54: Check inline cache FIRST (HLE targets never populate *ic, skips branches on ~10k icalls/f) */
        if (__builtin_expect(!g_prof_active && ic && *ic && (*ic)->addr == target && (*ic)->fast, 1)) {
            return (*ic)->fast(c, esp, ecx, eax);
        }
        /* v58: Direct D3D8 COM fast-path BEFORE HLE switch (skips 37 compares on ~17,500 D3D8 calls/f!) */
        if (__builtin_expect(!g_prof_active && (target & 0xFFF00000u) == 0x7F100000u, 1)) {
            c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
            d3d8_com_dispatch(target, &c->r[4], &c->r[0]);
            if (__builtin_expect((target & 0xFFF0FFFCu) == 0x7F10203Cu, 0)) {
                prof_on_present();
            }
            return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
        }
        /* v84: 2-way set-associative g_icall_cache BEFORE HLE switch */
        if (__builtin_expect(!g_prof_active && target < IAT_THUNK_BASE && target != 0x00659914u, 1)) {
            const GuestFunc *cg = icall_cache_get(target);
            if (__builtin_expect(cg && cg->fast, 1)) {
                if (ic) *ic = cg;
                return cg->fast(c, esp, ecx, eax);
            }
        }
        /* Range-gated switch for active HLE targets (only on g_icall_cache miss) */
        if (__builtin_expect(target >= 0x00468D90u && target <= 0x005FDF50u, 0)) {
            uint32_t old_r4 = c->r[4], old_r1 = c->r[1], old_r0 = c->r[0];
            c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
            if (rt_try_hle_dispatch(c, target)) {
                return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
            }
            c->r[4] = old_r4; c->r[1] = old_r1; c->r[0] = old_r0;
        }
        if (__builtin_expect(!g_prof_active, 1)) {
            if (__builtin_expect(target < IAT_THUNK_BASE && target != 0x00659914u, 1)) {
                const GuestFunc *gf = lookup_guest_func(target);
                if (__builtin_expect(gf && gf->fast, 1)) {
                    icall_cache_put(target, gf);
                    if (ic) *ic = gf;
                    return gf->fast(c, esp, ecx, eax);
                }
            }
            c->r[4] = esp;
            c->r[1] = ecx;
            c->r[0] = eax;
            rt_dispatch(c, target);
            return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
        }
        if (ic && *ic && (*ic)->addr == target && (*ic)->fast) {
            int psp = prof_push(target, NULL);
            uint64_t r = (*ic)->fast(c, esp, ecx, eax);
            prof_pop(psp);
            return r;
        }
        if (target < IAT_THUNK_BASE && target != 0x00659914u) {
            const GuestFunc *gf = lookup_guest_func(target);
            if (gf && gf->fast) {
                if (ic) *ic = gf;
                int psp = prof_push(target, NULL);
                uint64_t r = gf->fast(c, esp, ecx, eax);
                prof_pop(psp);
                return r;
            }
        }
        c->r[4] = esp;
        c->r[1] = ecx;
        c->r[0] = eax;
        int psp = ((target & 0xFFF0FFFCu) == 0x7F10203Cu) ? -1 : prof_push(target, NULL);
        rt_dispatch(c, target);
        if (psp >= 0) prof_pop(psp);
        return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
    }
    if (target == 0x006660E7u) {
        igi2_wr32(0x0834F2C8u, 0u);
        igi2_wr32(0x0834F2C4u, 0u);
        igi2_logf("CRT", "Intercepted 0x006660E7 (cpuid/SSE2 check) -> SSE2=0, EDI preserved");
        return ((uint64_t)(esp + 4u) << 32) | 0u;
    }
    if (target == 0x006668E7u) {
        const GuestFunc *gf = lookup_guest_func(target);
        if (gf && gf->fast) {
            uint64_t res = gf->fast(c, esp, ecx, eax);
            igi2_logf("CRT", "__initstdio (0x006668E7) -> eax=0x%08X _nstream=%u __piob=0x%08X",
                      (unsigned)(res & 0xFFFFFFFFu),
                      (unsigned)igi2_rd32(0x0834F2C0u),
                      (unsigned)igi2_rd32(0x0834E2A8u));
            return res;
        }
    }
    if (target == 0x0044E310u) {
        const GuestFunc *gf = lookup_guest_func(target);
        if (gf && gf->fast) {
            uint32_t saved_ebx = c->r[3];
            uint32_t saved_ebp = c->r[5];
            uint32_t saved_esi = c->r[6];
            uint32_t saved_edi = c->r[7];
            uint32_t node = igi2_rd32(0x0834E080u);
            uint32_t nidx = 0u;
            while (node && nidx < 16u) {
                uint32_t fn_va = igi2_rd32(node + 4u);
                igi2_logf("44E310_LIST", "node#%u addr=0x%08X fn=0x%08X",
                          (unsigned)nidx, (unsigned)node, (unsigned)fn_va);
                node = igi2_rd32(node);
                nidx++;
            }
            int prev_in = g_in_44e310;
            g_in_44e310 = 1;
            uint64_t res = gf->fast(c, esp, ecx, eax);
            g_in_44e310 = prev_in;
            uint32_t esp_after = (uint32_t)(res >> 32);
            igi2_logf("44E310_EXIT", "esp:0x%08X->0x%08X eax=0x%08X ebp=0x%08X ebx=0x%08X",
                      (unsigned)esp, (unsigned)esp_after,
                      (unsigned)(res & 0xFFFFFFFFu), (unsigned)c->r[5], (unsigned)c->r[3]);
            if (esp_after == esp) {
                c->r[3] = saved_ebx;
                c->r[5] = saved_ebp;
                c->r[6] = saved_esi;
                c->r[7] = saved_edi;
                esp_after = esp + 4u;
                res = ((uint64_t)esp_after << 32) | (res & 0xFFFFFFFFu);
                igi2_logf("44E310_FIX", "Restored callee-saved regs + esp->0x%08X (ebp=0x%08X ebx=0x%08X)",
                          (unsigned)esp_after, (unsigned)c->r[5], (unsigned)c->r[3]);
            }
            return res;
        }
    }
    if (ic && *ic && (*ic)->addr == target && (*ic)->fast) {
        uint32_t low_id = (esp < 0x09380000u && g_esp_low_n < 10u) ? log_esp_low(c, target, esp, ecx, eax) : 0u;
        uint32_t ret_va = (g_seen_begin_scene && (g_post_bs_trace_n < 20u || esp < 0x09200000u)) ? igi2_rd32(esp) : 0u;
        uint64_t res = (*ic)->fast(c, esp, ecx, eax);
        uint32_t esp_after = (uint32_t)(res >> 32);
        if (low_id && low_id <= 6u) {
            igi2_logf("ESP_LOW_POST", "#%u target=0x%08X esp:0x%08X->0x%08X eax=0x%08X",
                      (unsigned)low_id, (unsigned)target, (unsigned)esp, (unsigned)esp_after,
                      (unsigned)(res & 0xFFFFFFFFu));
        }
        if (g_in_44e310 && target < IAT_THUNK_BASE) {
            igi2_logf("CB_44E310", "target=0x%08X esp:0x%08X->0x%08X eax=0x%08X",
                      (unsigned)target, (unsigned)esp, (unsigned)esp_after,
                      (unsigned)(res & 0xFFFFFFFFu));
            if (esp_after == esp) {
                esp_after = esp + 4u;
                res = ((uint64_t)esp_after << 32) | (res & 0xFFFFFFFFu);
                igi2_logf("ESP_FIX", "target=0x%08X fixed esp_after 0x%08X->0x%08X",
                          (unsigned)target, (unsigned)esp, (unsigned)esp_after);
            }
        }
        if (g_seen_begin_scene && g_post_bs_trace_n < 20u) {
            g_post_bs_trace_n++;
            igi2_logf("POST_BS", "#%u target=0x%08X ret=0x%08X esp:0x%08X->0x%08X eax=0x%08X",
                      (unsigned)g_post_bs_trace_n, (unsigned)target, (unsigned)ret_va,
                      (unsigned)esp, (unsigned)esp_after, (unsigned)(res & 0xFFFFFFFFu));
        }
        if (esp < 0x09200000u && esp_after >= 0x09200000u && g_esp_jump_n < 12u) {
            g_esp_jump_n++;
            igi2_logf("ESP_JUMP",
                      "#%u target=0x%08X ret=0x%08X esp:0x%08X->0x%08X ebp=0x%08X eax=0x%08X ebx=0x%08X edi=0x%08X",
                      (unsigned)g_esp_jump_n, (unsigned)target, (unsigned)ret_va,
                      (unsigned)esp, (unsigned)esp_after,
                      (unsigned)c->r[5], (unsigned)(res & 0xFFFFFFFFu), (unsigned)c->r[3], (unsigned)c->r[7]);
        }
        if (esp >= 0x09100000u && esp_after < 0x09100000u && g_esp_drop_n < 8u) {
            g_esp_drop_n++;
            igi2_logf("ESP_DROP",
                      "#%u target=0x%08X ret=0x%08X esp:0x%08X->0x%08X ebp=0x%08X eax=0x%08X ebx=0x%08X esi=0x%08X edi=0x%08X",
                      (unsigned)g_esp_drop_n, (unsigned)target, (unsigned)ret_va,
                      (unsigned)esp, (unsigned)esp_after,
                      (unsigned)c->r[5], (unsigned)(res & 0xFFFFFFFFu), (unsigned)c->r[3], (unsigned)c->r[6], (unsigned)c->r[7]);
            if (target >= 0x00400000u && target < 0x00800000u) {
                log_x86_bytes("ESP_DROP_FN", target, 64u);
            }
        }
        return res;
    }
    if (target < IAT_THUNK_BASE) {
        const GuestFunc *gf = lookup_guest_func(target);
        if (gf && gf->fast) {
            if (ic) *ic = gf;
            uint32_t low_id = (esp < 0x09380000u && g_esp_low_n < 10u) ? log_esp_low(c, target, esp, ecx, eax) : 0u;
            uint32_t ret_va = (g_seen_begin_scene && (g_post_bs_trace_n < 20u || esp < 0x09200000u)) ? igi2_rd32(esp) : 0u;
            uint64_t res = gf->fast(c, esp, ecx, eax);
            uint32_t esp_after = (uint32_t)(res >> 32);
            if (low_id && low_id <= 6u) {
                igi2_logf("ESP_LOW_POST", "#%u target=0x%08X esp:0x%08X->0x%08X eax=0x%08X",
                          (unsigned)low_id, (unsigned)target, (unsigned)esp, (unsigned)esp_after,
                          (unsigned)(res & 0xFFFFFFFFu));
            }
            if (g_in_44e310) {
                igi2_logf("CB_44E310", "target=0x%08X esp:0x%08X->0x%08X eax=0x%08X",
                          (unsigned)target, (unsigned)esp, (unsigned)esp_after,
                          (unsigned)(res & 0xFFFFFFFFu));
                if (esp_after == esp) {
                    esp_after = esp + 4u;
                    res = ((uint64_t)esp_after << 32) | (res & 0xFFFFFFFFu);
                    igi2_logf("ESP_FIX", "target=0x%08X fixed esp_after 0x%08X->0x%08X",
                              (unsigned)target, (unsigned)esp, (unsigned)esp_after);
                }
            }
            if (g_seen_begin_scene && g_post_bs_trace_n < 20u) {
                g_post_bs_trace_n++;
                igi2_logf("POST_BS", "#%u target=0x%08X ret=0x%08X esp:0x%08X->0x%08X eax=0x%08X",
                          (unsigned)g_post_bs_trace_n, (unsigned)target, (unsigned)ret_va,
                          (unsigned)esp, (unsigned)esp_after, (unsigned)(res & 0xFFFFFFFFu));
            }
            if (esp < 0x09200000u && esp_after >= 0x09200000u && g_esp_jump_n < 12u) {
                g_esp_jump_n++;
                igi2_logf("ESP_JUMP",
                          "#%u target=0x%08X ret=0x%08X esp:0x%08X->0x%08X ebp=0x%08X eax=0x%08X ebx=0x%08X edi=0x%08X",
                          (unsigned)g_esp_jump_n, (unsigned)target, (unsigned)ret_va,
                          (unsigned)esp, (unsigned)esp_after,
                          (unsigned)c->r[5], (unsigned)(res & 0xFFFFFFFFu), (unsigned)c->r[3], (unsigned)c->r[7]);
            }
            if (esp >= 0x09100000u && esp_after < 0x09100000u && g_esp_drop_n < 8u) {
                g_esp_drop_n++;
                igi2_logf("ESP_DROP",
                          "#%u target=0x%08X ret=0x%08X esp:0x%08X->0x%08X ebp=0x%08X eax=0x%08X ebx=0x%08X esi=0x%08X edi=0x%08X",
                          (unsigned)g_esp_drop_n, (unsigned)target, (unsigned)ret_va,
                          (unsigned)esp, (unsigned)esp_after,
                          (unsigned)c->r[5], (unsigned)(res & 0xFFFFFFFFu), (unsigned)c->r[3], (unsigned)c->r[6], (unsigned)c->r[7]);
                if (target >= 0x00400000u && target < 0x00800000u) {
                    log_x86_bytes("ESP_DROP_FN", target, 64u);
                }
            }
            return res;
        }
    }
    c->r[4] = esp;
    c->r[1] = ecx;
    c->r[0] = eax;
    rt_dispatch(c, target);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

uint64_t rt_call_indirect(Ctx *c, uint32_t target, uint32_t esp, uint32_t ecx, uint32_t eax) {
    return rt_call_indirect_ic(c, target, esp, ecx, eax, NULL);
}

void rt_icall(Ctx *c, uint32_t target);

/* ---- v16: Fast Direct-Page Inline Memory + Native C HLE for Top 3 Render Hotspots ---- */
static inline uint32_t rt_fast_rd32(uint32_t addr) {
    uint32_t pg  = addr >> RT_PAGE_SHIFT;
    uint32_t off = addr & RT_PAGE_MASK;
    if (__builtin_expect(pg < RT_NUM_PAGES && off <= (RT_PAGE_SIZE - 4u), 1)) {
        uint8_t *base = g_guest_pages[pg];
        if (__builtin_expect(base != NULL, 1)) {
#if defined(__lv2ppu__) || defined(__powerpc64__) || defined(__powerpc__)
            uint32_t v;
            __asm__ ("lwbrx %0, %1, %2" : "=r"(v) : "b"(off), "r"(base), "m"(*(const uint32_t *)(base + off)));
            return v;
#else
            uint32_t v;
            memcpy(&v, base + off, 4u);
            return v;
#endif
        }
    }
    return igi2_rd32(addr);
}

static inline uint16_t rt_fast_rd16(uint32_t addr) {
    uint32_t pg  = addr >> RT_PAGE_SHIFT;
    uint32_t off = addr & RT_PAGE_MASK;
    if (__builtin_expect(pg < RT_NUM_PAGES && off <= (RT_PAGE_SIZE - 2u), 1)) {
        uint8_t *base = g_guest_pages[pg];
        if (__builtin_expect(base != NULL, 1)) {
#if defined(__lv2ppu__) || defined(__powerpc64__) || defined(__powerpc__)
            uint16_t v;
            __asm__ ("lhbrx %0, %1, %2" : "=r"(v) : "b"(off), "r"(base), "m"(*(const uint16_t *)(base + off)));
            return v;
#else
            uint16_t v;
            memcpy(&v, base + off, 2u);
            return v;
#endif
        }
    }
    return igi2_rd16(addr);
}

static inline void rt_fast_wr32(uint32_t addr, uint32_t val) {
    uint32_t pg  = addr >> RT_PAGE_SHIFT;
    uint32_t off = addr & RT_PAGE_MASK;
    if (__builtin_expect(pg < RT_NUM_PAGES && off <= (RT_PAGE_SIZE - 4u), 1)) {
        uint8_t *base = g_guest_pages[pg];
        if (__builtin_expect(base != NULL, 1)) {
#if defined(__lv2ppu__) || defined(__powerpc64__) || defined(__powerpc__)
            __asm__ ("stwbrx %1, %2, %3" : "=m"(*(uint32_t *)(base + off)) : "r"(val), "b"(off), "r"(base));
            return;
#else
            memcpy(base + off, &val, 4u);
            return;
#endif
        }
    }
    igi2_wr32(addr, val);
}

static inline uint8_t rt_fast_rd8(uint32_t addr) {
    uint32_t pg  = addr >> RT_PAGE_SHIFT;
    uint32_t off = addr & RT_PAGE_MASK;
    if (__builtin_expect(pg < RT_NUM_PAGES, 1)) {
        uint8_t *base = g_guest_pages[pg];
        if (__builtin_expect(base != NULL, 1)) return base[off];
    }
    return igi2_rd8(addr);
}

static inline void rt_fast_wr8(uint32_t addr, uint8_t val) {
    uint32_t pg  = addr >> RT_PAGE_SHIFT;
    uint32_t off = addr & RT_PAGE_MASK;
    if (__builtin_expect(pg < RT_NUM_PAGES, 1)) {
        uint8_t *base = g_guest_pages[pg];
        if (__builtin_expect(base != NULL, 1)) { base[off] = val; return; }
    }
    igi2_wr8(addr, val);
}

static inline void rt_fast_wr16(uint32_t addr, uint16_t val) {
    uint32_t pg  = addr >> RT_PAGE_SHIFT;
    uint32_t off = addr & RT_PAGE_MASK;
    if (__builtin_expect(pg < RT_NUM_PAGES && off <= (RT_PAGE_SIZE - 2u), 1)) {
        uint8_t *base = g_guest_pages[pg];
        if (__builtin_expect(base != NULL, 1)) {
#if defined(__lv2ppu__) || defined(__powerpc64__) || defined(__powerpc__)
            __asm__ ("sthbrx %1, %2, %3" : "=m"(*(uint16_t *)(base + off)) : "r"(val), "b"(off), "r"(base));
            return;
#else
            memcpy(base + off, &val, 2u);
            return;
#endif
        }
    }
    igi2_wr16(addr, val);
}

static inline float rt_fast_rdf32(uint32_t addr) {
    uint32_t u = rt_fast_rd32(addr);
    float f;
    memcpy(&f, &u, 4u);
    return f;
}

static inline void rt_fast_wrf32(uint32_t addr, float f) {
    uint32_t u;
    memcpy(&u, &f, 4u);
    rt_fast_wr32(addr, u);
}

/* v53: Fast direct-page helpers (no page-table lookup inside tight vertex loops) */
static inline uint8_t *hle_try_page_ptr(uint32_t va, uint32_t bytes) {
    uint32_t pg  = va >> RT_PAGE_SHIFT;
    uint32_t off = va & RT_PAGE_MASK;
    if (__builtin_expect(pg < RT_NUM_PAGES && bytes <= RT_PAGE_SIZE && off <= (RT_PAGE_SIZE - bytes), 1)) {
        return g_guest_pages[pg] ? (g_guest_pages[pg] + off) : NULL;
    }
    return NULL;
}

static inline uint32_t hle_le_rd32(const uint8_t *p) {
#if defined(__lv2ppu__) || defined(__powerpc64__) || defined(__powerpc__)
    uint32_t v;
    __asm__ ("lwbrx %0, 0, %1" : "=r"(v) : "r"(p), "m"(*(const uint32_t *)p));
    return v;
#else
    uint32_t v;
    memcpy(&v, p, 4u);
    return v;
#endif
}

static inline float hle_le_rdf32(const uint8_t *p) {
    uint32_t u = hle_le_rd32(p);
    float f;
    memcpy(&f, &u, 4u);
    return f;
}

static inline void hle_le_wr32(uint8_t *p, uint32_t v) {
#if defined(__lv2ppu__) || defined(__powerpc64__) || defined(__powerpc__)
    __asm__ ("stwbrx %1, 0, %2" : "=m"(*(uint32_t *)p) : "r"(v), "r"(p));
#else
    memcpy(p, &v, 4u);
#endif
}

static inline void hle_le_wrf32(uint8_t *p, float f) {
    uint32_t u;
    memcpy(&u, &f, 4u);
    hle_le_wr32(p, u);
}

static inline double rt_fast_rdf64(uint32_t addr) {
    uint32_t pg  = addr >> RT_PAGE_SHIFT;
    uint32_t off = addr & RT_PAGE_MASK;
    uint32_t lo, hi;
    if (__builtin_expect(pg < RT_NUM_PAGES && off <= (RT_PAGE_SIZE - 8u), 1)) {
        uint8_t *base = g_guest_pages[pg];
        if (__builtin_expect(base != NULL, 1)) {
            lo = hle_le_rd32(base + off);
            hi = hle_le_rd32(base + off + 4u);
            uint64_t u = ((uint64_t)hi << 32) | (uint64_t)lo;
            double d;
            memcpy(&d, &u, 8u);
            return d;
        }
    }
    lo = rt_fast_rd32(addr);
    hi = rt_fast_rd32(addr + 4u);
    uint64_t u = ((uint64_t)hi << 32) | (uint64_t)lo;
    double d;
    memcpy(&d, &u, 8u);
    return d;
}

static inline void rt_fast_memcpy_guest(uint32_t dst_va, uint32_t src_va, uint32_t len) {
    if (len == 0u) return;
    uint32_t dpg = dst_va >> RT_PAGE_SHIFT, doff = dst_va & RT_PAGE_MASK;
    uint32_t spg = src_va >> RT_PAGE_SHIFT, soff = src_va & RT_PAGE_MASK;
    if (__builtin_expect(dpg < RT_NUM_PAGES && spg < RT_NUM_PAGES &&
                         len <= RT_PAGE_SIZE &&
                         doff <= (RT_PAGE_SIZE - len) && soff <= (RT_PAGE_SIZE - len), 1)) {
        uint8_t *db = g_guest_pages[dpg];
        uint8_t *sb = g_guest_pages[spg];
        if (__builtin_expect(db != NULL && sb != NULL, 1)) {
            memcpy(db + doff, sb + soff, len);
            return;
        }
    }
    uint32_t i = 0u;
    for (; i + 4u <= len; i += 4u) {
        rt_fast_wr32(dst_va + i, rt_fast_rd32(src_va + i));
    }
    for (; i < len; i++) {
        rt_fast_wr8(dst_va + i, rt_fast_rd8(src_va + i));
    }
}

static inline void hle_call_guest(Ctx *c, uint32_t target) {
    if (__builtin_expect(target < IAT_THUNK_BASE && target != 0x00659914u, 1)) {
        const GuestFunc *gf = icall_cache_get(target);
        if (__builtin_expect(!gf, 0)) {
            if (__builtin_expect(rt_try_hle_dispatch(c, target), 0)) return;
            gf = lookup_guest_func(target);
            if (gf && (gf->fn || gf->fast)) {
                icall_cache_put(target, gf);
            } else {
                rt_dispatch(c, target);
                return;
            }
        }
        int psp = g_prof_active ? prof_push(target, NULL) : -1;
        if (gf->fast) {
            uint64_t res = gf->fast(c, c->r[4], c->r[1], c->r[0]);
            c->r[0] = (uint32_t)(res & 0xFFFFFFFFu);
            c->r[4] = (uint32_t)(res >> 32);
        } else {
            gf->fn(c);
        }
        if (psp >= 0) prof_pop(psp);
        return;
    }
    rt_dispatch(c, target);
}

/* HLE #1: 0x005AB030 (Billboard/Foliage Emitter — replaces 11.8ms x87 loop with <0.3ms native float C) */
static uint32_t g_hle_5ab030_hits = 0u;
static void hle_005AB030(Ctx *c) {
    uint32_t orig_esp = c->r[4];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];
    uint32_t saved_ebx = c->r[3];
    uint32_t saved_ebp = c->r[5];

    uint32_t esi = rt_fast_rd32(orig_esp + 4u);
    uint32_t sp1 = orig_esp - 0x7Cu; /* after sub esp, 0x74; push esi; push edi */
    uint32_t sp0 = orig_esp - 0x78u; /* after sub esp, 0x74; push esi */

    float c6a = rt_fast_rdf32(0x006A6B38u);
    rt_fast_wr32(sp0 + 0x5Cu, rt_fast_rd32(esi + 0xD0u));
    rt_fast_wrf32(sp0 + 0x68u, rt_fast_rdf32(esi + 0xDCu) * c6a);
    rt_fast_wr32(sp0 + 0x58u, rt_fast_rd32(esi + 0xE4u));
    rt_fast_wr32(sp0 + 0x60u, rt_fast_rd32(esi + 0xD4u));
    rt_fast_wr32(sp0 + 0x4Cu, rt_fast_rd32(0x08624EE0u));
    rt_fast_wr32(sp0 + 0x44u, rt_fast_rd32(0x08624EC8u));
    rt_fast_wr32(sp0 + 0x64u, rt_fast_rd32(esi + 0xD8u));
    rt_fast_wr32(sp0 + 0x54u, rt_fast_rd32(esi + 0xC4u));
    rt_fast_wr32(sp0 + 0x48u, rt_fast_rd32(0x08624ED4u));

    rt_fast_wr32(sp1 + 0x2Cu, 0x005A9520u);
    rt_fast_wr32(sp1 + 0x38u, esi + 0xB4u);

    uint32_t idx_7cc = rt_fast_rd32(esi + 0x7CCu);
    uint32_t eax_off = (idx_7cc * 3u) << 5;
    uint32_t eax_ptr = esi + eax_off;
    if (rt_fast_rd32(eax_ptr + 0x8A4u) != 0u) {
        rt_fast_wr32(sp1 + 0x30u, eax_ptr + 0x848u);
    } else if (rt_fast_rd32(esi + 0x5ACu) != 0u) {
        rt_fast_wr32(sp1 + 0x30u, esi + 0x550u);
    } else {
        rt_fast_wr32(sp1 + 0x30u, esi + 0x848u);
    }

    rt_fast_wrf32(sp1 + 0x54u, rt_fast_rdf32(esi + 0xC0u) * c6a);

    double cam_x = rt_fast_rdf64(0x08624EE8u);
    double cam_y = rt_fast_rdf64(0x08624EF0u);
    double cam_z = rt_fast_rdf64(0x08624EF8u);
    double obj_x = rt_fast_rdf64(esi + 0x78u);
    double obj_y = rt_fast_rdf64(esi + 0x80u);
    double obj_z = rt_fast_rdf64(esi + 0x88u);

    rt_fast_wrf32(sp1 + 0x3Cu, (float)(obj_x - cam_x));
    rt_fast_wrf32(sp1 + 0x40u, (float)(obj_y - cam_y));
    rt_fast_wrf32(sp1 + 0x44u, (float)(obj_z - cam_z));

    for (uint32_t k = 0u; k < 2u; k++) {
        uint32_t edx = esi + 0x2F0u + k * 0x230u;
        uint32_t val = (rt_fast_rd32(edx - 4u) != 0u) ? edx : 0u;
        rt_fast_wr32(sp1 + 0x70u + k * 4u, val);
    }

    /* Call 0x005AAFC0(eax=esi) */
    c->r[0] = esi;
    c->r[6] = esi;
    c->r[4] = sp1 - 4u;
    rt_fast_wr32(sp1 - 4u, 0x005AB160u);
    hle_call_guest(c, 0x005AAFC0u);

    /* Call [ [0x07B0D290]*4 + 0x084B9C24 ](sp1 + 0x2C) */
    uint32_t edx_idx = rt_fast_rd32(0x07B0D290u);
    uint32_t cb_fn   = rt_fast_rd32(0x084B9C24u + edx_idx * 4u);
    rt_fast_wr32(0x07B7A584u, esi);
    if (cb_fn != 0u) {
        c->r[4] = sp1 - 8u;
        rt_fast_wr32(sp1 - 4u, sp1 + 0x2Cu);
        rt_fast_wr32(sp1 - 8u, 0x005AB178u);
        c->r[1] = sp1 + 0x2Cu;
        c->r[2] = edx_idx;
        hle_call_guest(c, cb_fn);
    }
    rt_fast_wr32(0x07B7A584u, 0u);

    /* Re-read camera & compute base_dot */
    cam_x = rt_fast_rdf64(0x08624EE8u);
    cam_y = rt_fast_rdf64(0x08624EF0u);
    cam_z = rt_fast_rdf64(0x08624EF8u);
    obj_x = rt_fast_rdf64(esi + 0x78u);
    obj_y = rt_fast_rdf64(esi + 0x80u);
    obj_z = rt_fast_rdf64(esi + 0x88u);

    float fx = rt_fast_rdf32(0x08624ED8u);
    float fy = rt_fast_rdf32(0x08624EDCu);
    float fz = rt_fast_rdf32(0x08624EE0u);
    float base_dot = (float)((obj_x - cam_x) * (double)fx +
                             (obj_y - cam_y) * (double)fy +
                             (obj_z - cam_z) * (double)fz);

    uint32_t arr_obj = rt_fast_rd32(esi + 0x5B4u);
    int32_t  count   = (int32_t)rt_fast_rd32(arr_obj + 0x24u);
    if (count > 0) {
        uint32_t ebx_list = rt_fast_rd32(0x0834DB18u);
        uint32_t ebp_off  = rt_fast_rd32(0x0834DB1Cu);
        uint32_t ptr_arr  = rt_fast_rd32(arr_obj + 0x30u);
        float    scale    = rt_fast_rdf32(0x084B8310u);
        uint32_t edx_cnt  = rt_fast_rd32(ebx_list);

        for (int32_t i = 0; i < count; i++) {
            uint32_t item = rt_fast_rd32(ptr_arr + (uint32_t)i * 4u);
            /* v83: Hoist 50% foliage/billboard thinning BEFORE guest reads & sort_z math */
            if (i & 1) continue;

            uint32_t sort_ent = ebx_list + 8u + edx_cnt * 12u;
            edx_cnt++;
            uint32_t out_ent = 0x07BDD3F8u + ebp_off;
            ebp_off += 0x2Cu;

            const uint8_t *ip = hle_try_page_ptr(item, 0x3Cu);
            uint8_t       *sp = hle_try_page_ptr(sort_ent, 12u);
            uint8_t       *op = hle_try_page_ptr(out_ent, 0x2Cu);
            if (__builtin_expect(ip && sp && op, 1)) {
                float rad = hle_le_rdf32(ip + 0x2Cu);
                float px  = hle_le_rdf32(ip + 0x00u) - fx * rad;
                float py  = hle_le_rdf32(ip + 0x04u) - fy * rad;
                float pz  = hle_le_rdf32(ip + 0x08u);
                float sort_z = (pz * fz + py * fy + px * fx) + base_dot;
                hle_le_wr32(sp + 0u, 0x005FE550u);
                hle_le_wr32(sp + 4u, out_ent);
                hle_le_wrf32(sp + 8u, sort_z);
                hle_le_wrf32(op + 0x00u, (float)((double)px - cam_x) * scale);
                hle_le_wrf32(op + 0x04u, (float)((double)py - cam_y) * scale);
                hle_le_wrf32(op + 0x08u, (float)((double)pz - cam_z) * scale);
                hle_le_wrf32(op + 0x0Cu, hle_le_rdf32(ip + 0x14u) * c6a);
                hle_le_wrf32(op + 0x10u, hle_le_rdf32(ip + 0x18u) * c6a);
                hle_le_wr32(op + 0x14u, hle_le_rd32(ip + 0x24u));
                hle_le_wr32(op + 0x18u, 0x3F800000u);
                hle_le_wr32(op + 0x1Cu, 0x3F800000u);
                hle_le_wr32(op + 0x20u, 0x3F800000u);
                float s30 = hle_le_rdf32(ip + 0x30u);
                hle_le_wrf32(op + 0x24u, hle_le_rdf32(ip + 0x34u) * s30);
                hle_le_wrf32(op + 0x28u, hle_le_rdf32(ip + 0x38u) * s30);
            } else {
                float rad = rt_fast_rdf32(item + 0x2Cu);
                float px  = rt_fast_rdf32(item + 0x00u) - fx * rad;
                float py  = rt_fast_rdf32(item + 0x04u) - fy * rad;
                float pz  = rt_fast_rdf32(item + 0x08u);
                float sort_z = (pz * fz + py * fy + px * fx) + base_dot;
                rt_fast_wr32(sort_ent + 0u, 0x005FE550u);
                rt_fast_wr32(sort_ent + 4u, out_ent);
                rt_fast_wrf32(sort_ent + 8u, sort_z);
                rt_fast_wrf32(out_ent + 0x00u, (float)((double)px - cam_x) * scale);
                rt_fast_wrf32(out_ent + 0x04u, (float)((double)py - cam_y) * scale);
                rt_fast_wrf32(out_ent + 0x08u, (float)((double)pz - cam_z) * scale);
                rt_fast_wrf32(out_ent + 0x0Cu, rt_fast_rdf32(item + 0x14u) * c6a);
                rt_fast_wrf32(out_ent + 0x10u, rt_fast_rdf32(item + 0x18u) * c6a);
                rt_fast_wr32(out_ent + 0x14u, rt_fast_rd32(item + 0x24u));
                rt_fast_wr32(out_ent + 0x18u, 0x3F800000u);
                rt_fast_wr32(out_ent + 0x1Cu, 0x3F800000u);
                rt_fast_wr32(out_ent + 0x20u, 0x3F800000u);
                float s30 = rt_fast_rdf32(item + 0x30u);
                rt_fast_wrf32(out_ent + 0x24u, rt_fast_rdf32(item + 0x34u) * s30);
                rt_fast_wrf32(out_ent + 0x28u, rt_fast_rdf32(item + 0x38u) * s30);
            }
        }
        rt_fast_wr32(ebx_list, edx_cnt);
        rt_fast_wr32(0x0834DB1Cu, ebp_off);
    }

    if (g_hle_5ab030_hits == 0u) {
        igi2_logf("HLE", "0x005AB030 native C active (count=%d)", (int)count);
    }
    g_hle_5ab030_hits++;

    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u; /* cdecl ret */
}

/* HLE #2: 0x0057A660 (Render-Queue Linked-List Flush — pure native C walk + cached dispatch) */
static uint32_t g_hle_57a660_hits = 0u;
static void hle_0057A660_inner(Ctx *c, uint32_t edi) {
    uint32_t esi = rt_fast_rd32(edi);
    while (esi != 0u) {
        uint32_t flag = rt_fast_rd32(esi + 0x0Cu);
        uint32_t obj  = rt_fast_rd32(esi + 0x04u);
        uint32_t fn   = 0u;
        if (flag != 0u) {
            uint32_t key = rt_fast_rd32(esi + 0x08u);
            uint32_t typ = (uint32_t)rt_fast_rd16(obj + 0x24u);
            uint32_t idx = key * 0x1FFu + typ;
            fn = rt_fast_rd32(0x08396DC0u + idx * 4u);
            if (fn != 0u) {
                uint32_t esp = c->r[4];
                c->r[4] = esp - 8u;
                rt_fast_wr32(esp - 4u, obj);
                rt_fast_wr32(esp - 8u, 0x0057A68Eu);
                c->r[0] = obj;
                c->r[1] = fn;
                c->r[2] = key * 0x1FFu;
                if (fn == 0x005AB030u) {
                    hle_005AB030(c);
                } else {
                    hle_call_guest(c, fn);
                }
                c->r[4] = esp;
            }
        } else {
            int32_t  key = (int32_t)(int16_t)rt_fast_rd16(esi + 0x08u);
            uint32_t typ = (uint32_t)rt_fast_rd16(obj + 0x24u);
            uint32_t idx = (uint32_t)(key * 0x1FF) + typ;
            fn = rt_fast_rd32(0x08396DC0u + idx * 4u);
            if (fn != 0u) {
                uint32_t arg2 = rt_fast_rd32(esi + 0x10u);
                uint32_t esp  = c->r[4];
                c->r[4] = esp - 12u;
                rt_fast_wr32(esp - 4u, arg2);
                rt_fast_wr32(esp - 8u, obj);
                rt_fast_wr32(esp - 12u, 0x0057A6B5u);
                c->r[0] = obj;
                c->r[1] = fn;
                c->r[2] = arg2;
                if (fn == 0x005AB030u) {
                    hle_005AB030(c);
                } else {
                    hle_call_guest(c, fn);
                }
                c->r[4] = esp;
            }
        }
        uint32_t next = rt_fast_rd32(esi);
        uint32_t fl   = rt_fast_rd32(0x07AC0FCCu);
        rt_fast_wr32(esi, fl);
        rt_fast_wr32(0x07AC0FCCu, esi);
        esi = next;
    }
    rt_fast_wr32(edi + 4u, edi);
    rt_fast_wr32(edi, 0u);
    if (g_hle_57a660_hits == 0u) {
        igi2_logf("HLE", "0x0057A660 native C active");
    }
    g_hle_57a660_hits++;
}

/* HLE #3: 0x00579490 (Scene Render-Pass Loop — calls hle_0057A660 directly in native C!) */
static uint32_t g_hle_579490_hits = 0u;
static void hle_00579490(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t ebx       = c->r[3];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    /* Call 0x00415740(eax=ebx, 0x11, 0, 0x08624EE8, 0x20000000, 0) */
    {
        uint32_t sp = orig_esp - 24u;
        rt_fast_wr32(sp + 20u, 0u);
        rt_fast_wr32(sp + 16u, 0x20000000u);
        rt_fast_wr32(sp + 12u, 0x08624EE8u);
        rt_fast_wr32(sp +  8u, 0u);
        rt_fast_wr32(sp +  4u, 0x11u);
        rt_fast_wr32(sp +  0u, 0x005794AAu);
        c->r[0] = ebx;
        c->r[4] = sp;
        hle_call_guest(c, 0x00415740u);
        c->r[4] = orig_esp;
    }

    for (uint32_t pass = 0u; pass < 16u; pass++) {
        /* Call 0x00424FE0 */
        c->r[6] = pass;
        c->r[4] = orig_esp - 4u;
        rt_fast_wr32(orig_esp - 4u, 0x005794B8u);
        hle_call_guest(c, 0x00424FE0u);
        c->r[4] = orig_esp;

        if (pass == 2u) {
            uint32_t arr = rt_fast_rd32(ebx + 0x298u);
            if (arr != 0u) {
                int32_t cnt = (int32_t)rt_fast_rd32(arr);
                for (int32_t i = 0; i < cnt; i++) {
                    uint32_t obj = rt_fast_rd32(arr + 8u + (uint32_t)i * 4u);
                    uint32_t typ = (uint32_t)rt_fast_rd16(obj + 0x24u);
                    uint32_t fn  = rt_fast_rd32(0x083995ACu + typ * 4u);
                    if (fn != 0u) {
                        uint32_t sp = orig_esp - 12u;
                        rt_fast_wr32(sp + 8u, 0u);
                        rt_fast_wr32(sp + 4u, obj);
                        rt_fast_wr32(sp + 0u, 0x005794E5u);
                        c->r[0] = obj;
                        c->r[1] = typ;
                        c->r[4] = sp;
                        hle_call_guest(c, fn);
                        c->r[4] = orig_esp;
                    }
                    arr = rt_fast_rd32(ebx + 0x298u);
                    if (!arr) break;
                    cnt = (int32_t)rt_fast_rd32(arr);
                }
            }
        }

        /* Flush render queue for this pass in native C */
        hle_0057A660_inner(c, 0x07AC06C0u + pass * 8u);

        if (pass == 5u && rt_fast_rd32(0x0834DCD4u) != 0u) {
            hle_0057A660_inner(c, 0x07AC0720u);
            uint32_t node = rt_fast_rd32(0x07AC0728u);
            if (node != 0u) {
                uint32_t fl = rt_fast_rd32(0x07AC0FCCu);
                while (node != 0u) {
                    uint32_t nxt = rt_fast_rd32(node);
                    rt_fast_wr32(node, fl);
                    fl = node;
                    node = nxt;
                }
                rt_fast_wr32(0x07AC0FCCu, fl);
            }
            rt_fast_wr32(0x07AC072Cu, 0x07AC0728u);
            rt_fast_wr32(0x07AC0728u, 0u);
        }

        /* Call 0x005C3D30 */
        c->r[6] = pass;
        c->r[4] = orig_esp - 4u;
        rt_fast_wr32(orig_esp - 4u, 0x0057955Bu);
        hle_call_guest(c, 0x005C3D30u);
        c->r[4] = orig_esp;
    }

    /* Call 0x00415740(eax=ebx, 0x12, 0, 0x08624EE8, 0x20000000, 0) */
    {
        uint32_t sp = orig_esp - 24u;
        rt_fast_wr32(sp + 20u, 0u);
        rt_fast_wr32(sp + 16u, 0x20000000u);
        rt_fast_wr32(sp + 12u, 0x08624EE8u);
        rt_fast_wr32(sp +  8u, 0u);
        rt_fast_wr32(sp +  4u, 0x12u);
        rt_fast_wr32(sp +  0u, 0x00579580u);
        c->r[0] = ebx;
        c->r[4] = sp;
        hle_call_guest(c, 0x00415740u);
        c->r[4] = orig_esp;
    }

    if (g_hle_579490_hits == 0u) {
        igi2_logf("HLE", "0x00579490 native C scene pass loop active! (v21)");
        FILE *dfp = fopen("/dev_hdd0/game/IGI200000/USRDIR/igi2_dumps.txt", "w");
        v21_dump_bytes(dfp, "DUMP_4AC350", 0x004AC350u, 2048u);
        v21_dump_bytes(dfp, "DUMP_5A5690", 0x005A5690u, 2048u);
        v21_dump_bytes(dfp, "DUMP_5E3390", 0x005E3390u, 2048u);
        v21_dump_bytes(dfp, "DUMP_57D700", 0x0057D700u, 2048u);
        v21_dump_bytes(dfp, "DUMP_602000", 0x00602000u, 4096u);
        if (dfp) fclose(dfp);
    }
    g_hle_579490_hits++;

    c->r[3] = ebx;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u; /* ret */
}

/* v17: Exported HLE trampolines for link-time ELF64 direct-call patching (GuestFn & GuestFastFn ABIs) */
__attribute__((used, noinline))
void igi2_hle_fn_00579490(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x00579490u, NULL) : -1;
    hle_00579490(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_00579490(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x00579490u, NULL) : -1;
    hle_00579490(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

__attribute__((used, noinline))
void igi2_hle_fn_0057A660(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x0057A660u, NULL) : -1;
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];
    hle_0057A660_inner(c, saved_edi);
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] += 4u;
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_0057A660(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x0057A660u, NULL) : -1;
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];
    hle_0057A660_inner(c, saved_edi);
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] += 4u;
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

__attribute__((used, noinline))
void igi2_hle_fn_005AB030(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005AB030u, NULL) : -1;
    hle_005AB030(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_005AB030(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005AB030u, NULL) : -1;
    hle_005AB030(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

/* v19: Native C HLE for 0x005BAD60 (bounding-box gather + 0x005BA0A0 quadtree traversal dispatch) */
static uint32_t g_hle_5BAD60_hits = 0u;

static void hle_005BAD60(Ctx *c) {
    uint32_t orig_esp = c->r[4];
    uint32_t obj = rt_fast_rd32(orig_esp + 4u);
    int32_t count_flag = (int32_t)rt_fast_rd32(obj + 0x5F8u);
    if (count_flag <= 0) {
        c->r[0] = (uint32_t)count_flag;
        c->r[4] = orig_esp + 4u;
        return;
    }

    uint32_t saved_ebx = c->r[3];
    uint32_t saved_ebp = c->r[5];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    uint32_t arr = rt_fast_rd32(orig_esp + 8u);
    double base_x = hle_rd_f64(obj + 0x290u);
    double base_y = hle_rd_f64(obj + 0x298u);

    uint32_t p0 = rt_fast_rd32(arr);
    float min_x = (float)(hle_rd_f64(p0) - base_x);
    float max_x = min_x;
    float min_y = (float)(hle_rd_f64(p0 + 8u) - base_y);
    float max_y = min_y;

    uint16_t frame_tag = rt_fast_rd16(0x006B0A30u);
    rt_fast_wr16(obj + 0x164u, frame_tag);

    int32_t n = (int32_t)rt_fast_rd32(arr + 8u);
    if (n > 0) {
        uint32_t p1 = rt_fast_rd32(arr + 4u);
        for (int32_t i = 0; i < n; i++) {
            float x0 = (float)(hle_rd_f64(p0) - base_x);
            float y0 = (float)(hle_rd_f64(p0 + 8u) - base_y);
            float x1 = (float)(hle_rd_f64(p1) - base_x);
            float y1 = (float)(hle_rd_f64(p1 + 8u) - base_y);
            if (x0 > max_x) max_x = x0;
            if (x0 < min_x) min_x = x0;
            if (y0 > max_y) max_y = y0;
            if (y0 < min_y) min_y = y0;
            if (x1 > max_x) max_x = x1;
            if (x1 < min_x) min_x = x1;
            if (y1 > max_y) max_y = y1;
            if (y1 < min_y) min_y = y1;
            p0 += 0x18u;
            p1 += 0x18u;
        }
    }

    float scale = hle_rd_f32(obj + 0x5C0u);
    float f_hi = scale * hle_rd_f32(0x006A6C68u);
    float f_lo = scale * hle_rd_f32(0x006A7204u);

    uint32_t box_va = (orig_esp - 32u) & ~7u;
    rt_fast_wr32(box_va + 0u, arr);
    hle_wr_f32(box_va + 4u, min_x);
    hle_wr_f32(box_va + 8u, min_y);
    hle_wr_f32(box_va + 12u, max_x);
    hle_wr_f32(box_va + 16u, max_y);

    uint32_t sp = box_va - 32u;
    rt_fast_wr32(sp + 0u, 0x005BAEFBu);
    rt_fast_wr32(sp + 4u, obj);
    rt_fast_wr32(sp + 8u, 0u);
    hle_wr_f32(sp + 12u, f_lo);
    hle_wr_f32(sp + 16u, f_lo);
    hle_wr_f32(sp + 20u, f_hi);
    hle_wr_f32(sp + 24u, f_hi);
    rt_fast_wr32(sp + 28u, box_va);

    c->r[1] = rt_fast_rd32(obj + 0x280u); /* ecx */
    c->r[4] = sp;
    hle_call_guest(c, 0x005BA0A0u);

    if (g_hle_5BAD60_hits == 0u) {
        igi2_logf("HLE", "0x005BAD60 native C bbox+dispatch active! (v19, n=%d)", (int)n);
    }
    g_hle_5BAD60_hits++;

    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

__attribute__((used, noinline))
void igi2_hle_fn_005BAD60(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005BAD60u, NULL) : -1;
    hle_005BAD60(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_005BAD60(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005BAD60u, NULL) : -1;
    hle_005BAD60(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

/* v20: Native C HLE for 0x00588050 (terrain/lightmap gather + scene-graph dispatch walk) */
static uint32_t g_hle_588050_hits = 0u;

static inline void hle_copy_dwords(uint32_t dst_va, uint32_t src_va, uint32_t count) {
    rt_fast_memcpy_guest(dst_va, src_va, count * 4u);
}

static void hle_00588050(Ctx *c) {
    uint32_t orig_esp = c->r[4];
    int32_t active_cnt = (int32_t)rt_fast_rd32(0x07AE9D48u);
    if (active_cnt <= 0) {
        c->r[0] = (uint32_t)active_cnt;
        c->r[4] = orig_esp + 4u;
        return;
    }

    uint32_t saved_ebx = c->r[3];
    uint32_t saved_ebp = c->r[5];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    uint32_t sp = orig_esp - 0x6FCu;
    uint32_t ebp = rt_fast_rd32(orig_esp + 4u);
    uint32_t ebx = rt_fast_rd32(0x0853EE14u);

    if (ebx != 0u) {
        hle_copy_dwords(sp + 0x40u, ebx + 0x30u, 10u);
        hle_copy_dwords(sp + 0x18u, ebx + 0x18u, 6u);
        rt_fast_wr32(sp + 0x10u, rt_fast_rd32(ebx + 0x5Cu));
    } else {
        uint32_t flag = rt_fast_rd32(ebp + 0x8F88u);
        hle_copy_dwords(sp + 0x40u, 0x08624EC0u, 10u);
        hle_copy_dwords(sp + 0x18u, 0x08624EE8u, 6u);
        rt_fast_wr32(sp + 0x10u, rt_fast_rd32(0x08624F00u));
        if (flag != 0u) {
            uint32_t csp = sp - 20u;
            rt_fast_wr32(csp + 0u, 0x005880EBu);
            rt_fast_wr32(csp + 4u, 0x07AE9CB0u);
            rt_fast_wr32(csp + 8u, 0x07AE9FB8u);
            rt_fast_wr32(csp + 12u, 0x3F800000u);
            rt_fast_wr32(csp + 16u, 0x3F800000u);
            c->r[2] = 0x07AE9E58u; /* edx */
            c->r[3] = 0x07AE9FB8u; /* ebx */
            c->r[4] = csp;
            hle_call_guest(c, 0x005C1340u);
            ebx = rt_fast_rd32(0x0853EE14u);
        }
    }

    float c_6a6b38 = hle_rd_f32(0x006A6B38u);
    float c_6a6c68 = hle_rd_f32(0x006A6C68u);
    float c_6a6aa8 = hle_rd_f32(0x006A6AA8u);

    rt_fast_wr32(sp + 0x16Cu, (uint32_t)(int32_t)(int8_t)rt_fast_rd8(ebp + 0xC8u));
    rt_fast_wr32(sp + 0x9Cu, rt_fast_rd32(sp + 0x54u));
    hle_wr_f32(sp + 0xB0u, hle_rd_f32(ebp + 0xC0u) * c_6a6b38);
    rt_fast_wr32(sp + 0x170u, ebp + 0x118u);
    rt_fast_wr32(sp + 0xA4u, rt_fast_rd32(ebp + 0xACu));
    hle_wr_f32(sp + 0xB4u, hle_rd_f32(ebp + 0xC4u) * c_6a6b38);
    rt_fast_wr32(sp + 0x88u, 0x00585D10u);
    rt_fast_wr32(sp + 0xA8u, 0x37088889u);
    hle_wr_f32(sp + 0x8Cu, (float)(hle_rd_f64(ebp + 0x78u) - hle_rd_f64(sp + 0x18u)));
    rt_fast_wr32(sp + 0x98u, rt_fast_rd32(sp + 0x48u));
    rt_fast_wr32(sp + 0xA0u, rt_fast_rd32(sp + 0x60u));
    hle_wr_f32(sp + 0x90u, (float)(hle_rd_f64(ebp + 0x80u) - hle_rd_f64(sp + 0x20u)));
    hle_wr_f32(sp + 0x94u, (float)(hle_rd_f64(ebp + 0x88u) - hle_rd_f64(sp + 0x28u)));

    float t_bc = hle_rd_f32(ebp + 0xBCu) * hle_rd_f32(0x006A6AE8u);
    float c_6b0960 = hle_rd_f32(0x006B0960u);
    float val_ac = ((hle_rd_f32(0x006A7870u) - t_bc) * c_6b0960 +
                    (t_bc - hle_rd_f32(0x006A70B0u) - hle_rd_f32(0x006A6CB0u))) * c_6b0960 +
                   hle_rd_f32(0x006A6AB8u);
    float fov_s = hle_rd_f32(sp + 0x10u);
    if (fov_s != c_6a6aa8) {
        val_ac = (float)(pow((double)fov_s, hle_rd_f64(0x006A7508u)) * (double)val_ac);
    }
    hle_wr_f32(sp + 0xACu, val_ac);

    /* Loop 1: gather up to 10 active terrain/heightmap objects */
    c->r[0] = ebp;
    c->r[2] = rt_fast_rd32(0x07AE9FB0u);
    c->r[4] = sp - 4u;
    rt_fast_wr32(sp - 4u, 0x00588221u);
    hle_call_guest(c, 0x0040B2D0u);
    uint32_t cur = c->r[0];

    if (cur == 0u || rt_fast_rd32(cur + 0x118u) == 0u) {
        c->r[3] = saved_ebx;
        c->r[5] = saved_ebp;
        c->r[6] = saved_esi;
        c->r[7] = saved_edi;
        c->r[4] = orig_esp + 4u;
        return;
    }

    double cam_x = hle_rd_f64(ebp + 0x78u);
    double cam_y = hle_rd_f64(ebp + 0x80u);
    double cam_z = hle_rd_f64(ebp + 0x88u);
    uint32_t esi = 0u;
    while (cur != 0u && esi < 10u) {
        rt_fast_wr32(sp + 0x6F0u, (ebx != 0u) ? 1u : 0u);
        rt_fast_wr32(sp + 0x11Cu + esi * 4u, (rt_fast_rd32(cur + 0x17Cu) != 0u) ? (cur + 0x180u) : 0u);

        float ac = hle_rd_f32(cur + 0xACu);
        float b0 = hle_rd_f32(cur + 0xB0u);
        double ox = hle_rd_f64(cur + 0x88u);
        double oy = hle_rd_f64(cur + 0x90u);
        double oz = hle_rd_f64(cur + 0x98u);

        hle_wr_f32(sp + 0x12Cu + esi * 8u, (float)((ox - (double)(ac * c_6a6c68)) - cam_x));
        hle_wr_f32(sp + 0x130u + esi * 8u, (float)((oy - (double)(b0 * c_6a6c68)) - cam_y));
        hle_wr_f32(sp + 0x14Cu + esi * 8u, c_6a6aa8 / (ac * c_6a6b38));
        hle_wr_f32(sp + 0x150u + esi * 8u, c_6a6aa8 / (b0 * c_6a6b38));

        rt_fast_wr32(sp + 0x1C4u + esi * 4u, rt_fast_rd32(cur + 0x118u));
        rt_fast_wr32(sp + 0x214u + esi * 4u, cur + 0x124u);
        rt_fast_wr32(sp + 0x1ECu + esi * 4u, cur + 0x11Cu);
        rt_fast_wr32(sp + 0x5FCu + esi * 4u, rt_fast_rd32(cur + 0x174u));
        hle_wr_f32(sp + 0x174u + esi * 4u, ac * c_6a6b38);
        hle_wr_f32(sp + 0x19Cu + esi * 4u, b0 * c_6a6b38);
        rt_fast_wr32(sp + 0x624u + esi * 8u, rt_fast_rd32(cur + 0x60u));
        rt_fast_wr32(sp + 0x628u + esi * 8u, rt_fast_rd32(cur + 0x68u));

        int32_t lcnt = (int32_t)rt_fast_rd32(cur + 0x114u);
        rt_fast_wr32(sp + 0x5D4u + esi * 4u, (uint32_t)lcnt);
        for (int32_t k = 0; k < lcnt; k++) {
            rt_fast_wr32(sp + 0x23Cu + esi * 0x50u + (uint32_t)k * 4u,
                      rt_fast_rd32(cur + 0xB8u + (uint32_t)k * 4u));
        }

        rt_fast_wr32(sp + 0x55Cu + esi * 8u, rt_fast_rd32(cur + 0x108u));
        rt_fast_wr32(sp + 0x560u + esi * 8u, rt_fast_rd32(cur + 0x10Cu));
        rt_fast_wr32(sp + 0x5ACu + esi * 4u, rt_fast_rd32(cur + 0x110u));

        hle_wr_f32(sp + 0x674u + esi * 12u, (float)(ox - cam_x));
        hle_wr_f32(sp + 0x678u + esi * 12u, (float)(oy - cam_y));
        hle_wr_f32(sp + 0x67Cu + esi * 12u, (float)(oz - cam_z));

        rt_fast_wr32(cur + 0x178u, 0xFFFFFFFFu);
        rt_fast_wr32(0x07AE9D20u + esi * 4u, cur);

        c->r[1] = rt_fast_rd32(0x07AE9FB0u);
        c->r[4] = sp - 4u;
        rt_fast_wr32(sp - 4u, 0x0058840Du);
        hle_call_guest(c, 0x0040B330u);
        cur = c->r[0];
        esi++;
    }

    rt_fast_wr32(sp + 0x6ECu, esi);
    for (uint32_t i = 0u; i < 16u; i++) rt_fast_wr32(sp + 0xB8u + i * 4u, 0u);
    for (uint32_t off = 0xFCu; off <= 0x118u; off += 4u) rt_fast_wr32(sp + off, 0u);
    rt_fast_wr32(0x07AE9D48u, esi);

    /* Loop 2: gather secondary list from 0x07AE9FB4 */
    uint32_t list2 = rt_fast_rd32(0x07AE9FB4u);
    c->r[0] = ebp;
    c->r[2] = list2;
    c->r[4] = sp - 4u;
    rt_fast_wr32(sp - 4u, 0x0058848Au);
    hle_call_guest(c, 0x0040B2D0u);
    cur = c->r[0];

    uint8_t dl = 0u;
    while (cur != 0u) {
        uint32_t idx = rt_fast_rd32(cur + 0x2Cu);
        rt_fast_wr32(sp + 0xB8u + idx * 4u, cur);
        rt_fast_wr8(sp + 0xFCu + (uint32_t)dl, (uint8_t)idx);
        rt_fast_wr8(sp + 0x10Cu + idx, dl);
        c->r[1] = list2;
        c->r[4] = sp - 4u;
        rt_fast_wr32(sp - 4u, 0x005884BCu);
        hle_call_guest(c, 0x0040B330u);
        cur = c->r[0];
        dl++;
    }

    rt_fast_wr32(sp + 0xF8u, (uint32_t)dl);

    if (esi != 0u) {
        rt_fast_wr32(0x07AE9D14u, ebp);
        if (rt_fast_rd32(0x07AE9E50u) == 0u) {
            c->r[0] = ebp;
            c->r[4] = sp - 4u;
            rt_fast_wr32(sp - 4u, 0x005884F1u);
            hle_call_guest(c, 0x00583DE0u);
        }
        uint32_t r_idx = rt_fast_rd32(0x083403E0u);
        uint32_t r_fn = rt_fast_rd32(0x084B9C24u + r_idx * 4u);
        if (r_fn != 0u) {
            uint32_t csp = sp - 8u;
            rt_fast_wr32(csp + 0u, 0x00588506u);
            rt_fast_wr32(csp + 4u, sp + 0x88u);
            c->r[4] = csp;
            hle_call_guest(c, r_fn);
        }
        ebx = rt_fast_rd32(0x0853EE14u);
    }

    if (ebx == 0u) {
        hle_copy_dwords(sp + 0x40u, ebp + 0x28u, 6u);
        uint32_t root = rt_fast_rd32(ebp + 0x08u);
        static const uint32_t id10[10] = {
            0x3F800000u, 0u, 0u, 0u,
            0x3F800000u, 0u, 0u, 0u,
            0x3F800000u, 0u
        };
        for (uint32_t i = 0u; i < 10u; i++) {
            rt_fast_wr32(sp + 0x18u + i * 4u, id10[i]);
            rt_fast_wr32(sp + 0x58u + i * 4u, id10[i]);
        }
        if (root != 0u && rt_fast_rd32(root) != 0u) {
            uint32_t node = root;
            uint32_t stk_top = rt_fast_rd32(0x0849C7C0u);
            while (node != 0u) {
                uint32_t next_p = rt_fast_rd32(node);
                uint32_t push_val = (next_p != 0u && rt_fast_rd32(next_p) != 0u) ? next_p : 0u;
                rt_fast_wr32(0x0849C7E0u + stk_top * 4u, push_val);
                int32_t pass_base = (int32_t)(int16_t)rt_fast_rd16(0x006B0914u) * 0x1FF;
                uint32_t type_id = (uint32_t)rt_fast_rd16(node + 0x24u);
                uint32_t fn = rt_fast_rd32(0x08396DC0u + (uint32_t)(pass_base + (int32_t)type_id) * 4u);
                stk_top++;
                rt_fast_wr32(0x0849C7C0u, stk_top);
                if (fn != 0u) {
                    uint32_t csp = sp - 12u;
                    rt_fast_wr32(csp + 0u, 0x005885C6u);
                    rt_fast_wr32(csp + 4u, node);
                    rt_fast_wr32(csp + 8u, sp + 0x40u);
                    c->r[4] = csp;
                    hle_call_guest(c, fn);
                    stk_top = rt_fast_rd32(0x0849C7C0u);
                }
                node = rt_fast_rd32(0x0849C7DCu + stk_top * 4u);
                stk_top--;
                rt_fast_wr32(0x0849C7C0u, stk_top);
            }
        }
    }

    if (g_hle_588050_hits == 0u) {
        igi2_logf("HLE", "0x00588050 native C terrain+scene walk active! (v20, esi=%u dl=%u)", (unsigned)esi, (unsigned)dl);
    }
    g_hle_588050_hits++;

    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

/* v20: Native C HLE for 0x005BC940 (inlines 0x005BC690 frustum check + 0x005BB910 dispatch) */
static uint32_t g_hle_5BC940_hits = 0u;

static void hle_005BC940(Ctx *c) {
    uint32_t orig_esp = c->r[4];
    if (rt_fast_rd32(0x006B0A14u) == 0u) {
        c->r[0] = 0u;
        c->r[4] = orig_esp + 4u;
        return;
    }

    uint32_t obj = rt_fast_rd32(orig_esp + 4u);
    int32_t cnt = (int32_t)rt_fast_rd32(obj + 0x5F8u);
    rt_fast_wr32(0x07BCD120u, 0x08624EC0u);
    if (cnt <= 0) {
        c->r[0] = (uint32_t)cnt;
        c->r[4] = orig_esp + 4u;
        return;
    }

    uint32_t saved_ebx = c->r[3];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    float cam_x = (float)hle_rd_f64(0x08624EE8u);
    float cam_y = (float)hle_rd_f64(0x08624EF0u);
    float dir_x = hle_rd_f32(0x08624ED8u);
    float dir_y = hle_rd_f32(0x08624EDCu);

    uint32_t sp = orig_esp - 0x60u;

    /* Call 0x005BBD00(obj, 0) */
    {
        uint32_t csp = sp - 12u;
        rt_fast_wr32(csp + 0u, 0x005BC6D1u);
        rt_fast_wr32(csp + 4u, obj);
        rt_fast_wr32(csp + 8u, 0u);
        c->r[4] = csp;
        hle_call_guest(c, 0x005BBD00u);
    }

    double fov = (double)hle_rd_f32(0x08624F00u);
    double sin_half = fov / sqrt(fov * fov + (double)hle_rd_f32(0x006A6AA8u));
    double radius = (double)hle_rd_f32(obj + 0x5C0u) * (double)hle_rd_f32(0x006A6B38u) * hle_rd_f64(0x006A6AF0u);
    double base_x = hle_rd_f64(obj + 0x290u);
    double base_y = hle_rd_f64(obj + 0x298u);

    int vis = 1;
    if ((base_x + radius) < (double)cam_x && (double)dir_x > sin_half) vis = 0;
    if ((base_x - radius) > (double)cam_x && (double)(-dir_x) > sin_half) vis = 0;
    if ((base_y + radius) < (double)cam_y && (double)dir_y > sin_half) vis = 0;
    if ((base_y - radius) > (double)cam_y && (double)(-dir_y) > sin_half) vis = 0;

    if (vis) {
        uint32_t cmd_va = sp + 0x10u;
        uint32_t r_idx = rt_fast_rd32(0x08624EA0u);
        uint32_t r_fn = rt_fast_rd32(0x084B9C24u + r_idx * 4u);

        rt_fast_wr32(cmd_va + 0x00u, obj + 0x140u);
        rt_fast_wr32(cmd_va + 0x04u, 0x08624EC0u);
        rt_fast_wr32(cmd_va + 0x08u, rt_fast_rd32(obj + 0x5F8u));
        rt_fast_wr32(cmd_va + 0x0Cu, rt_fast_rd32(obj + 0x5F0u));
        rt_fast_wr32(cmd_va + 0x10u, rt_fast_rd32(obj + 0x604u));
        rt_fast_wr32(cmd_va + 0x14u, 0u);
        rt_fast_wr32(cmd_va + 0x18u, 0u);
        if (r_fn != 0u) {
            uint32_t csp = sp - 8u;
            rt_fast_wr32(csp + 0u, 0x005BC7EEu);
            rt_fast_wr32(csp + 4u, cmd_va);
            c->r[4] = csp;
            hle_call_guest(c, r_fn);
        }

        float scale = hle_rd_f32(obj + 0x5C0u);
        float f_hi = scale * hle_rd_f32(0x006A6C68u);
        float f_lo = scale * hle_rd_f32(0x006A7204u);
        {
            uint32_t csp = sp - 32u;
            rt_fast_wr32(csp + 0u, 0x005BC829u);
            rt_fast_wr32(csp + 4u, obj);
            rt_fast_wr32(csp + 8u, 0u);
            rt_fast_wr32(csp + 12u, 0u);
            hle_wr_f32(csp + 16u, f_lo);
            hle_wr_f32(csp + 20u, f_lo);
            hle_wr_f32(csp + 24u, f_hi);
            hle_wr_f32(csp + 28u, f_hi);
            c->r[0] = rt_fast_rd32(obj + 0x280u); /* eax */
            c->r[4] = csp;
            hle_005BB910(c);
        }

        r_idx = rt_fast_rd32(0x08624EA0u);
        r_fn = rt_fast_rd32(0x084B9C24u + r_idx * 4u);
        rt_fast_wr32(cmd_va + 0x00u, obj + 0x140u);
        rt_fast_wr32(cmd_va + 0x04u, 0x08624EC0u);
        rt_fast_wr32(cmd_va + 0x08u, rt_fast_rd32(obj + 0x5F8u));
        rt_fast_wr32(cmd_va + 0x0Cu, rt_fast_rd32(obj + 0x5F0u));
        rt_fast_wr32(cmd_va + 0x14u, 2u);
        rt_fast_wr32(cmd_va + 0x18u, 0u);
        if (r_fn != 0u) {
            uint32_t csp = sp - 8u;
            rt_fast_wr32(csp + 0u, 0x005BC867u);
            rt_fast_wr32(csp + 4u, cmd_va);
            c->r[4] = csp;
            hle_call_guest(c, r_fn);
        }
    }

    if (g_hle_5BC940_hits == 0u) {
        igi2_logf("HLE", "0x005BC940+0x005BC690 native C frustum+dispatch active! (v20, vis=%d)", vis);
    }
    g_hle_5BC940_hits++;

    c->r[3] = saved_ebx;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

__attribute__((used, noinline))
void igi2_hle_fn_00588050(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x00588050u, NULL) : -1;
    hle_00588050(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_00588050(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x00588050u, NULL) : -1;
    hle_00588050(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

__attribute__((used, noinline))
void igi2_hle_fn_005BC940(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005BC940u, NULL) : -1;
    hle_005BC940(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_005BC940(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005BC940u, NULL) : -1;
    hle_005BC940(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}


/* v21: Native C HLE for 0x005BB910 (iterative 2D KD-tree frustum traversal + object render dispatch) */
static uint32_t g_hle_5BB910_hits = 0u;

static inline uint32_t hle_f32_to_u32(float f) {
    uint32_t u;
    memcpy(&u, &f, sizeof(u));
    return u;
}

/* v26: Native C HLE for 0x005BAFC0 (leaf AABB-vs-frustum plane test, 0 sub-calls) */
static uint32_t g_hle_5BAFC0_hits = 0u;

static inline uint32_t hle_5bafc0_test_plane(uint32_t planes_base, int p,
                                             float fx0, float fx1,
                                             float fy0, float fy1,
                                             float z0,  float z1,
                                             uint32_t *out_mask) {
    uint32_t pva = planes_base + (uint32_t)p * 24u;
    float px = hle_rd_f32(pva + 0x00u);
    float py = hle_rd_f32(pva + 0x04u);
    float pz = hle_rd_f32(pva + 0x08u);
    float nx = hle_rd_f32(pva + 0x0Cu);
    float ny = hle_rd_f32(pva + 0x10u);
    float nz = hle_rd_f32(pva + 0x14u);

    float ax0 = (fx0 - px) * nx;
    float ax1 = (fx1 - px) * nx;
    float ay0 = (fy0 - py) * ny;
    float ay1 = (fy1 - py) * ny;
    float az0 = (z0  - pz) * nz;
    float az1 = (z1  - pz) * nz;

    float min_d = (ax0 < ax1 ? ax0 : ax1) + (ay0 < ay1 ? ay0 : ay1) + (az0 < az1 ? az0 : az1);
    if (min_d > 0.0f) {
        return 1u; /* all 8 corners outside this plane -> culled */
    }
    float max_d = (ax0 > ax1 ? ax0 : ax1) + (ay0 > ay1 ? ay0 : ay1) + (az0 > az1 ? az0 : az1);
    if (max_d > 0.0f) {
        *out_mask ^= (1u << (uint32_t)p); /* straddling plane */
    }
    return 0u;
}

static inline uint32_t hle_5bafc0_core(uint32_t obj, uint32_t box_va,
                                       uint32_t node_va, uint32_t zbounds_va,
                                       uint32_t pad_bits, uint32_t update_children) {
    uint32_t flags = rt_fast_rd32(node_va + 0x0Cu);
    uint32_t out_mask = 0x7Fu;

    if ((flags & 0xFFFFFF00u) != 0x7F00u) {
        float pad;
        memcpy(&pad, &pad_bits, sizeof(pad));

        float b0 = hle_rd_f32(box_va + 0x00u);
        float b1 = hle_rd_f32(box_va + 0x04u);
        float b2 = hle_rd_f32(box_va + 0x08u);
        float b3 = hle_rd_f32(box_va + 0x0Cu);

        float x_lo = b1 - pad;
        float y_lo = b3 - pad;
        float dx   = (pad + b0) - x_lo;
        float dy   = (pad + b2) - y_lo;

        float fx0    = (float)((double)x_lo + hle_rd_f64(obj + 0x290u));
        float fy0    = (float)((double)y_lo + hle_rd_f64(obj + 0x298u));
        float fz_off = (float)hle_rd_f64(obj + 0x2A0u);
        float fx1    = fx0 + dx;
        float fy1    = fy0 + dy;
        float z0     = fz_off + hle_rd_f32(zbounds_va + 0x00u);
        float z1     = fz_off + hle_rd_f32(zbounds_va + 0x04u);

        uint32_t planes_base = rt_fast_rd32(0x07BCD1E8u);
        int num_planes       = (int)rt_fast_rd32(0x07BCD1ECu);
        int cached_p         = (int)(flags & 0xFFu);

        if (planes_base != 0u && num_planes > 0) {
            if (cached_p < num_planes && (flags & (1u << (uint32_t)(cached_p + 8))) == 0u) {
                if (hle_5bafc0_test_plane(planes_base, cached_p, fx0, fx1, fy0, fy1, z0, z1, &out_mask)) {
                    if (update_children != 0u) {
                        rt_fast_wr32(node_va + 0x0Cu, (flags & 0x7F00u) | (uint32_t)cached_p);
                    }
                    return 1u;
                }
            }
            int lim = (cached_p < num_planes) ? cached_p : num_planes;
            for (int p = 0; p < lim; p++) {
                if ((flags & (1u << (uint32_t)(p + 8))) != 0u) continue;
                if (hle_5bafc0_test_plane(planes_base, p, fx0, fx1, fy0, fy1, z0, z1, &out_mask)) {
                    if (update_children != 0u) {
                        rt_fast_wr32(node_va + 0x0Cu, (flags & 0x7F00u) | (uint32_t)p);
                    }
                    return 1u;
                }
            }
            for (int p = cached_p + 1; p < num_planes; p++) {
                if ((flags & (1u << (uint32_t)(p + 8))) != 0u) continue;
                if (hle_5bafc0_test_plane(planes_base, p, fx0, fx1, fy0, fy1, z0, z1, &out_mask)) {
                    if (update_children != 0u) {
                        rt_fast_wr32(node_va + 0x0Cu, (flags & 0x7F00u) | (uint32_t)p);
                    }
                    return 1u;
                }
            }
        }
    }

    if (update_children != 0u) {
        uint32_t c0 = rt_fast_rd32(node_va + 0x10u);
        if (c0 != 0u) {
            rt_fast_wr32(c0 + 0x0Cu, (rt_fast_rd32(c0 + 0x0Cu) & 0xFFu) | (out_mask << 8));
        }
        uint32_t c1 = rt_fast_rd32(node_va + 0x14u);
        if (c1 != 0u) {
            rt_fast_wr32(c1 + 0x0Cu, (rt_fast_rd32(c1 + 0x0Cu) & 0xFFu) | (out_mask << 8));
        }
    }
    return 0u;
}

static void hle_005BAFC0(Ctx *c) {
    uint32_t orig_esp        = c->r[4];
    uint32_t box_va          = c->r[0]; /* eax */
    uint32_t obj             = c->r[1]; /* ecx */
    uint32_t node_va         = rt_fast_rd32(orig_esp +  4u);
    uint32_t zbounds_va      = rt_fast_rd32(orig_esp +  8u);
    uint32_t pad_bits        = rt_fast_rd32(orig_esp + 12u);
    uint32_t update_children = rt_fast_rd32(orig_esp + 16u);

    uint32_t res = hle_5bafc0_core(obj, box_va, node_va, zbounds_va, pad_bits, update_children);
    if (g_hle_5BAFC0_hits == 0u) {
        igi2_logf("HLE", "0x005BAFC0 native C AABB frustum cull active! (v26)");
    }
    g_hle_5BAFC0_hits++;

    c->r[0] = res;
    c->r[4] = orig_esp + 4u; /* cdecl ret */
}

static inline uint32_t hle_call_5BAFC0(Ctx *c, uint32_t scratch_sp, uint32_t obj,
                                       uint32_t box_va, uint32_t a0, uint32_t a1,
                                       uint32_t a2, uint32_t a3) {
    (void)c;
    (void)scratch_sp;
    if (g_hle_5BAFC0_hits == 0u) {
        igi2_logf("HLE", "0x005BAFC0 native C AABB frustum cull active! (v26, direct)");
    }
    g_hle_5BAFC0_hits++;
    return hle_5bafc0_core(obj, box_va, a0, a1, a2, a3);
}

static void hle_005BB910(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_ebx = c->r[3];
    uint32_t saved_ebp = c->r[5];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    uint32_t node    = c->r[0]; /* eax = root node */
    uint32_t obj     = rt_fast_rd32(orig_esp +  4u);
    uint32_t param_c = rt_fast_rd32(orig_esp +  8u);
    uint32_t depth   = rt_fast_rd32(orig_esp + 12u);

    uint32_t box[4];
    box[0] = rt_fast_rd32(orig_esp + 24u); /* [ebp+0x1C] max_x */
    box[1] = rt_fast_rd32(orig_esp + 16u); /* [ebp+0x14] min_x */
    box[2] = rt_fast_rd32(orig_esp + 28u); /* [ebp+0x20] max_y */
    box[3] = rt_fast_rd32(orig_esp + 20u); /* [ebp+0x18] min_y */

    if (node == 0u) {
        c->r[3] = saved_ebx; c->r[5] = saved_ebp;
        c->r[6] = saved_esi; c->r[7] = saved_edi;
        c->r[4] = orig_esp + 4u;
        return;
    }

    float f0 = hle_rd_f32(obj + 0x5DCu);
    float f1 = hle_rd_f32(obj + 0x5E0u);
    float fmax = (f0 > f1) ? f0 : f1;
    float s5e8 = hle_rd_f32(obj + 0x5E8u);
    float s5ec = hle_rd_f32(obj + 0x5ECu);
    float thresh = (fmax * hle_rd_f32(0x006A6AB8u) + hle_rd_f32(0x006A6AA8u)) * s5e8;
    uint32_t thresh_bits = hle_f32_to_u32(thresh);

    double orig_x = hle_rd_f64(obj + 0x290u);
    double orig_y = hle_rd_f64(obj + 0x298u);
    double orig_z = hle_rd_f64(obj + 0x2A0u);
    float cam_rel_x = (float)(hle_rd_f64(0x08624EE8u) - orig_x);
    float cam_rel_y = (float)(hle_rd_f64(0x08624EF0u) - orig_y);

    /* Root node mask: and dword ptr [ebx+0xC], 0xFF */
    rt_fast_wr32(node + 0x0Cu, rt_fast_rd32(node + 0x0Cu) & 0xFFu);

    uint32_t scratch   = (orig_esp - 0x80u) & ~7u;
    uint32_t box_va    = scratch + 0x00u;
    uint32_t nodexy_va = scratch + 0x10u;
    uint32_t zrng_va   = scratch + 0x20u;
    uint32_t cmd_va    = scratch + 0x30u;

    typedef struct {
        uint32_t node;
        uint32_t box[4];
        uint32_t depth;
    } KdFrame5BB910;
    KdFrame5BB910 stk[512];
    int sp_depth = 0;

    uint32_t visited = 0u;
    float dx = 0.0f, dy = 0.0f;

    for (;;) {
        uint32_t nd = rt_fast_rd32(node);
        dx = hle_rd_f32(nd + 0u) - cam_rel_x;
        dy = hle_rd_f32(nd + 4u) - cam_rel_y;
        uint32_t axis = depth & 1u;
        uint32_t dir  = (hle_f32_to_u32(axis ? dy : dx) >> 31) & 1u;
        uint32_t slot = dir + axis * 2u;
        uint32_t saved_bound = box[slot];
        box[slot] = rt_fast_rd32(nd + axis * 4u);
        uint32_t child = rt_fast_rd32(node + 0x10u + dir * 4u);

        while (child != 0u) {
            rt_fast_wr32(box_va +  0u, box[0]);
            rt_fast_wr32(box_va +  4u, box[1]);
            rt_fast_wr32(box_va +  8u, box[2]);
            rt_fast_wr32(box_va + 12u, box[3]);
            if (hle_call_5BAFC0(c, scratch, obj, box_va, child, child + 4u, thresh_bits, 1u) != 0u) {
                break;
            }
            if (sp_depth < 512) {
                KdFrame5BB910 *fr = &stk[sp_depth];
                fr->node   = node;
                fr->box[0] = box[0];
                fr->box[1] = box[1];
                fr->box[2] = box[2];
                fr->box[3] = box[3];
                fr->box[slot] = saved_bound;
                fr->depth  = depth;
                sp_depth++;
            }
            depth++;
            node = child;
            nd = rt_fast_rd32(node);
            dx = hle_rd_f32(nd + 0u) - cam_rel_x;
            dy = hle_rd_f32(nd + 4u) - cam_rel_y;
            axis = depth & 1u;
            dir  = (hle_f32_to_u32(axis ? dy : dx) >> 31) & 1u;
            slot = dir + axis * 2u;
            saved_bound = box[slot];
            box[slot] = rt_fast_rd32(nd + axis * 4u);
            child = rt_fast_rd32(node + 0x10u + dir * 4u);
        }
        box[slot] = saved_bound;

        for (;;) {
            visited++;
            nd = rt_fast_rd32(node);
            float nx = hle_rd_f32(nd + 0x00u);
            float ny = hle_rd_f32(nd + 0x04u);
            float nz = hle_rd_f32(nd + 0x08u);
            float ext_x = hle_rd_f32(nd + 0x34u);
            float ext_y = hle_rd_f32(nd + 0x38u);
            float ext_z = hle_rd_f32(nd + 0x3Cu);
            float ex = ext_x * s5e8;
            float ey = ext_y * s5e8;

            hle_wr_f32(nodexy_va +  0u, nx + ex);
            hle_wr_f32(nodexy_va +  4u, nx - ex);
            hle_wr_f32(nodexy_va +  8u, ny + ey);
            hle_wr_f32(nodexy_va + 12u, ny - ey);
            hle_wr_f32(zrng_va   +  0u, nz);
            hle_wr_f32(zrng_va   +  4u, nz + ext_z * s5ec);

            hle_wr_f64(obj + 0x168u, (double)nx + orig_x);
            hle_wr_f64(obj + 0x170u, (double)ny + orig_y);
            hle_wr_f64(obj + 0x178u, (double)nz + orig_z);
            for (uint32_t k = 0u; k < 10u; k++) {
                rt_fast_wr32(obj + 0x1BCu + k * 4u, rt_fast_rd32(nd + 0x0Cu + k * 4u));
            }
            rt_fast_wr32(obj + 0x234u, rt_fast_rd32(nd + 0x34u));
            rt_fast_wr32(obj + 0x238u, rt_fast_rd32(nd + 0x38u));
            rt_fast_wr32(obj + 0x23Cu, rt_fast_rd32(nd + 0x3Cu));

            if (hle_call_5BAFC0(c, scratch, obj, nodexy_va, node, zrng_va, 0u, 0u) == 0u) {
                rt_fast_wr32(obj + 0x18Cu, rt_fast_rd32(obj + 0x5E8u));
                rt_fast_wr32(cmd_va + 0x00u, obj + 0x140u);
                rt_fast_wr32(cmd_va + 0x04u, 0x08624EC0u);
                rt_fast_wr32(cmd_va + 0x0Cu, rt_fast_rd32(obj + 0x5F0u));
                rt_fast_wr32(cmd_va + 0x10u, rt_fast_rd32(obj + 0x604u));
                rt_fast_wr32(cmd_va + 0x14u, 1u);
                rt_fast_wr32(cmd_va + 0x18u, param_c);
                rt_fast_wr32(cmd_va + 0x1Cu, rt_fast_rd32(nd + 0x40u));

                uint32_t r_idx = rt_fast_rd32(0x08624EA0u);
                uint32_t r_fn  = rt_fast_rd32(0x084B9C24u + r_idx * 4u);
                uint32_t csp   = scratch - 8u;
                rt_fast_wr32(csp + 0u, 0x005BBC3Au);
                rt_fast_wr32(csp + 4u, cmd_va);
                c->r[4] = csp;
                hle_call_guest(c, r_fn);
            }

            axis = depth & 1u;
            uint32_t far_dir  = (~(hle_f32_to_u32(axis ? dy : dx) >> 31)) & 1u;
            uint32_t far_slot = far_dir + axis * 2u;
            box[far_slot] = rt_fast_rd32(nd + axis * 4u);
            uint32_t far_child = rt_fast_rd32(node + 0x10u + far_dir * 4u);
            if (far_child != 0u) {
                rt_fast_wr32(box_va +  0u, box[0]);
                rt_fast_wr32(box_va +  4u, box[1]);
                rt_fast_wr32(box_va +  8u, box[2]);
                rt_fast_wr32(box_va + 12u, box[3]);
                if (hle_call_5BAFC0(c, scratch, obj, box_va, far_child, far_child + 4u, thresh_bits, 1u) == 0u) {
                    node = far_child;
                    depth++;
                    break;
                }
            }

            if (sp_depth == 0) {
                goto done_5bb910;
            }
            sp_depth--;
            node   = stk[sp_depth].node;
            box[0] = stk[sp_depth].box[0];
            box[1] = stk[sp_depth].box[1];
            box[2] = stk[sp_depth].box[2];
            box[3] = stk[sp_depth].box[3];
            depth  = stk[sp_depth].depth;
            nd = rt_fast_rd32(node);
            dx = hle_rd_f32(nd + 0u) - cam_rel_x;
            dy = hle_rd_f32(nd + 4u) - cam_rel_y;
        }
    }

done_5bb910:
    if (g_hle_5BB910_hits == 0u) {
        igi2_logf("HLE", "0x005BB910 native C KD-tree traversal active! (v21, visited=%u)", (unsigned)visited);
    }
    g_hle_5BB910_hits++;

    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

__attribute__((used, noinline))
void igi2_hle_fn_005BB910(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005BB910u, NULL) : -1;
    hle_005BB910(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_005BB910(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005BB910u, NULL) : -1;
    hle_005BB910(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

__attribute__((used, noinline))
void igi2_hle_fn_005BAFC0(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005BAFC0u, NULL) : -1;
    hle_005BAFC0(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_005BAFC0(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005BAFC0u, NULL) : -1;
    hle_005BAFC0(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

/* v27: Native C HLE for 0x005F9950 (CLOD Quadtree Terrain Tessellator — #1 27.4ms hotspot) */
static uint32_t g_hle_5F9950_hits = 0u;

static inline void hle_5f9950_vcall1(Ctx *c, uint32_t sp, uint32_t fn, uint32_t a0) {
    uint32_t csp = sp - 8u;
    rt_fast_wr32(csp + 0u, 0x005F9AE4u);
    rt_fast_wr32(csp + 4u, a0);
    c->r[4] = csp;
    hle_call_guest(c, fn);
}

static inline void hle_5f9950_com_lock(Ctx *c, uint32_t sp, uint32_t obj, uint32_t out_ptr_va) {
    uint32_t vtbl = rt_fast_rd32(obj);
    uint32_t fn   = rt_fast_rd32(vtbl + 0x2Cu);
    uint32_t csp  = sp - 24u;
    rt_fast_wr32(csp +  0u, 0x005F9A56u);
    rt_fast_wr32(csp +  4u, obj);
    rt_fast_wr32(csp +  8u, 0u);
    rt_fast_wr32(csp + 12u, 0u);
    rt_fast_wr32(csp + 16u, out_ptr_va);
    rt_fast_wr32(csp + 20u, 0x2000u);
    c->r[4] = csp;
    hle_call_guest(c, fn);
}

static inline void hle_5f9950_com_unlock(Ctx *c, uint32_t sp, uint32_t obj) {
    uint32_t vtbl = rt_fast_rd32(obj);
    uint32_t fn   = rt_fast_rd32(vtbl + 0x30u);
    uint32_t csp  = sp - 8u;
    rt_fast_wr32(csp + 0u, 0x005FAC94u);
    rt_fast_wr32(csp + 4u, obj);
    c->r[4] = csp;
    hle_call_guest(c, fn);
}

static inline void hle_5f9950_set_rs(Ctx *c, uint32_t sp, uint32_t dev, uint32_t state, uint32_t val) {
    uint32_t vtbl = rt_fast_rd32(dev);
    uint32_t fn   = rt_fast_rd32(vtbl + 0xC8u);
    uint32_t csp  = sp - 16u;
    rt_fast_wr32(csp +  0u, 0x005F9B59u);
    rt_fast_wr32(csp +  4u, dev);
    rt_fast_wr32(csp +  8u, state);
    rt_fast_wr32(csp + 12u, val);
    c->r[4] = csp;
    hle_call_guest(c, fn);
}

static inline void hle_5f9950_set_ss(Ctx *c, uint32_t sp, uint32_t dev, uint32_t stream, uint32_t vb, uint32_t stride) {
    uint32_t vtbl = rt_fast_rd32(dev);
    uint32_t fn   = rt_fast_rd32(vtbl + 0x14Cu);
    uint32_t csp  = sp - 20u;
    rt_fast_wr32(csp +  0u, 0x005F9B80u);
    rt_fast_wr32(csp +  4u, dev);
    rt_fast_wr32(csp +  8u, stream);
    rt_fast_wr32(csp + 12u, vb);
    rt_fast_wr32(csp + 16u, stride);
    c->r[4] = csp;
    hle_call_guest(c, fn);
}

static inline void hle_5f9950_set_idx(Ctx *c, uint32_t sp, uint32_t dev, uint32_t ib, uint32_t base_v) {
    uint32_t vtbl = rt_fast_rd32(dev);
    uint32_t fn   = rt_fast_rd32(vtbl + 0x154u);
    uint32_t csp  = sp - 16u;
    rt_fast_wr32(csp +  0u, 0x005F9BA1u);
    rt_fast_wr32(csp +  4u, dev);
    rt_fast_wr32(csp +  8u, ib);
    rt_fast_wr32(csp + 12u, base_v);
    c->r[4] = csp;
    hle_call_guest(c, fn);
}

/* v29: Native C HLE for 0x005F9860 (pure leaf terrain height + material sample) */
static uint32_t g_hle_5F9860_hits = 0u;

static inline void hle_5f9860_core(uint32_t terr, uint32_t lod,
                                   int32_t gx, int32_t gy,
                                   uint32_t out_h_va, uint32_t out_mat_va) {
    int32_t N = (int32_t)rt_fast_rd32(terr + lod * 8u + 0x59Cu);
    uint32_t h_arr = rt_fast_rd32(terr + lod * 4u + 0x13Cu);
    uint32_t m_arr = rt_fast_rd32(terr + lod * 4u + 0x574u);
    int32_t idx;
    if (gx < N) {
        if (gy < N) {
            idx = gy * N + gx;
            rt_fast_wr32(out_h_va, rt_fast_rd32(h_arr + (uint32_t)idx * 4u));
        } else {
            int32_t d = N - 1;
            idx = d * N + gx;
            int32_t prev = (d - 1) * N + gx;
            float h0 = hle_rd_f32(h_arr + (uint32_t)idx * 4u);
            float hp = hle_rd_f32(h_arr + (uint32_t)prev * 4u);
            rt_fast_wr32(out_h_va, hle_f32_to_u32(h0 + h0 - hp));
        }
    } else {
        int32_t d = N - 1;
        if (gy < N) {
            idx = gy * N + d;
            float h0 = hle_rd_f32(h_arr + (uint32_t)idx * 4u);
            float hp = hle_rd_f32(h_arr + (uint32_t)idx * 4u - 4u);
            rt_fast_wr32(out_h_va, hle_f32_to_u32(h0 + h0 - hp));
        } else {
            idx = d * N + d;
            int32_t prev_y = (d - 1) * N + d;
            float h0 = hle_rd_f32(h_arr + (uint32_t)idx * 4u);
            float hx = hle_rd_f32(h_arr + (uint32_t)idx * 4u - 4u);
            float hy = hle_rd_f32(h_arr + (uint32_t)prev_y * 4u);
            float k  = hle_rd_f32(0x006A6B08u);
            rt_fast_wr32(out_h_va, hle_f32_to_u32(h0 * k - hx - hy));
        }
    }
    rt_fast_wr8(out_mat_va, rt_fast_rd8(m_arr + (uint32_t)idx));
}

static void hle_005F9860(Ctx *c) {
    uint32_t esp = c->r[4];
    uint32_t out_h_va   = rt_fast_rd32(esp + 4u);
    uint32_t out_mat_va = rt_fast_rd32(esp + 8u);
    hle_5f9860_core(c->r[7], c->r[6], (int32_t)c->r[2], (int32_t)c->r[1], out_h_va, out_mat_va);
    if (g_hle_5F9860_hits == 0u)
        igi2_logf("HLE", "0x005F9860 native C terrain height sample active! (v29)");
    g_hle_5F9860_hits++;
    c->r[4] = esp + 4u;
}

/* v31: Native C HLE for 0x005F8790 (pure leaf terrain quadtree AABB vs 4-plane frustum cull) */
static uint32_t g_hle_5F8790_hits = 0u;

/* v43: Per-frame terrain constant cache (eliminates ~250K+ redundant guest reads/frame in hle_005F9950) */
typedef struct {
    uint32_t terr;
    uint32_t vb_base;
    uint32_t ib_base;
    float    fplanes[4][6]; /* px, py, pz, nx, ny, nz from 0x083140A0 */
    float    fog_x, fog_y, fog_z, fog_w, fog_scale, ad0_val;
    float    c_aa8, c_ab8, c_ab0, c_b18, morph_scale;
    int32_t  n_layers;
    uint8_t  layer_lid[32];
    uint8_t  mat_bit[256];
    int32_t  n_excl;
    float    excl[32][4]; /* xmin, xmax, ymin, ymax */
    int32_t  sh0, terr_w0, base_gx0, base_gy0;
    uint32_t hcache0, hcache0_tbl;
    int32_t  hcache0_lvls;
    uint32_t terr_668;
} TerrainFrameCache;

static inline void hle_terrain_init_cache(TerrainFrameCache *tc, uint32_t terr) {
    tc->terr    = terr;
    tc->vb_base = rt_fast_rd32(0x08314080u);
    tc->ib_base = rt_fast_rd32(0x0831409Cu);
    for (uint32_t p = 0u; p < 4u; p++) {
        uint32_t pva = 0x083140A0u + p * 24u;
        tc->fplanes[p][0] = hle_rd_f32(pva +  0u);
        tc->fplanes[p][1] = hle_rd_f32(pva +  4u);
        tc->fplanes[p][2] = hle_rd_f32(pva +  8u);
        tc->fplanes[p][3] = hle_rd_f32(pva + 12u);
        tc->fplanes[p][4] = hle_rd_f32(pva + 16u);
        tc->fplanes[p][5] = hle_rd_f32(pva + 20u);
    }
    tc->fog_x       = hle_rd_f32(0x083403C0u);
    tc->fog_y       = hle_rd_f32(0x083403C4u);
    tc->fog_z       = hle_rd_f32(0x083403C8u);
    tc->fog_w       = hle_rd_f32(0x083403CCu);
    tc->fog_scale   = hle_rd_f32(0x0834DCBCu);
    tc->ad0_val     = (float)rt_fast_rdf64(0x006A6AD0u);
    tc->c_aa8       = hle_rd_f32(0x006A6AA8u);
    tc->c_ab8       = hle_rd_f32(0x006A6AB8u);
    tc->c_ab0       = hle_rd_f32(0x006A6AB0u);
    tc->c_b18       = hle_rd_f32(0x006A6B18u);
    tc->morph_scale = hle_rd_f32(0x08314460u);

    int32_t nl = (int32_t)rt_fast_rd32(terr + 0x70u);
    if (nl < 0) nl = 0;
    if (nl > 32) nl = 32;
    tc->n_layers = nl;
    for (int32_t i = 0; i < nl; i++) {
        tc->layer_lid[i] = rt_fast_rd8(terr + 0x74u + (uint32_t)i);
    }
    for (uint32_t m = 0u; m < 32u; m++) {
        tc->mat_bit[m] = rt_fast_rd8(terr + 0x84u + m);
    }

    tc->n_excl = 0;
    uint32_t mgr = rt_fast_rd32(0x08341300u);
    if (mgr != 0u) {
        int32_t ne = (int32_t)rt_fast_rd32(mgr);
        if (ne > 32) ne = -1; /* fallback to live scan if >32 */
        tc->n_excl = ne;
        if (ne > 0) {
            for (int32_t i = 0; i < ne; i++) {
                uint32_t obj = rt_fast_rd32(mgr + 8u + (uint32_t)i * 4u);
                tc->excl[i][0] = hle_rd_f32(obj + 0x148u);
                tc->excl[i][1] = hle_rd_f32(obj + 0x14Cu);
                tc->excl[i][2] = hle_rd_f32(obj + 0x154u);
                tc->excl[i][3] = hle_rd_f32(obj + 0x150u);
            }
        }
    }

    tc->sh0          = (int32_t)rt_fast_rd32(terr + 0x524u);
    tc->terr_w0      = (int32_t)rt_fast_rd32(terr + 0x59Cu);
    tc->base_gx0     = (int32_t)rt_fast_rd32(terr + 0x4D4u);
    tc->base_gy0     = (int32_t)rt_fast_rd32(terr + 0x4D8u);
    tc->hcache0      = rt_fast_rd32(terr + 0x164u);
    tc->hcache0_tbl  = tc->hcache0 ? rt_fast_rd32(tc->hcache0) : 0u;
    tc->hcache0_lvls = tc->hcache0 ? (int32_t)rt_fast_rd32(tc->hcache0 + 4u) : 0;
    tc->terr_668     = rt_fast_rd32(terr + 0x668u);
}

static inline uint32_t hle_5f8790_core(const TerrainFrameCache *tc, uint32_t lod_arg,
                                       uint32_t v0, uint32_t v1, uint32_t v2, uint32_t v3,
                                       uint32_t size) {
    uint32_t terr = tc ? tc->terr : rt_fast_rd32(0x083403ECu);
    uint32_t va0 = 0x07EFF0C0u + (v0 << 5);
    uint32_t va1 = 0x07EFF0C0u + (v1 << 5);
    uint32_t va2 = 0x07EFF0C0u + (v2 << 5);
    uint32_t va3 = 0x07EFF0C0u + (v3 << 5);

    float x0 = hle_rd_f32(va0 + 0x00u);
    float y0 = hle_rd_f32(va0 + 0x04u);
    float x1 = hle_rd_f32(va1 + 0x00u);
    float y1 = hle_rd_f32(va3 + 0x04u);

    float z0 = hle_rd_f32(va0 + 0x08u);
    float z1 = hle_rd_f32(va1 + 0x08u);
    float z2 = hle_rd_f32(va2 + 0x08u);
    float z3 = hle_rd_f32(va3 + 0x08u);

    float z_min = z0, z_max = z0;
    if (z1 < z_min) z_min = z1; else if (z1 > z_max) z_max = z1;
    if (z2 < z_min) z_min = z2; else if (z2 > z_max) z_max = z2;
    if (z3 < z_min) z_min = z3; else if (z3 > z_max) z_max = z3;

    int32_t sh_lod = (int32_t)rt_fast_rd32(terr + lod_arg * 4u + 0x524u);
    int32_t tmp_sz = ((int32_t)size) >> (sh_lod & 31u);
    uint32_t bsr_lod = (tmp_sz != 0) ? (uint32_t)(31 - __builtin_clz((uint32_t)tmp_sz)) : 0u;
    uint32_t hcache_lod = rt_fast_rd32(terr + lod_arg * 4u + 0x164u);
    int32_t lvl_check = (hcache_lod != 0u) ? ((int32_t)rt_fast_rd32(hcache_lod + 4u) - (int32_t)bsr_lod - 1) : 8;

    int32_t sh0 = tc ? tc->sh0 : (int32_t)rt_fast_rd32(terr + 0x524u);
    int32_t sz_sh0 = ((int32_t)size) >> (sh0 & 31u);

    if (lvl_check <= 7 && sz_sh0 != 0) {
        uint32_t bsr0 = (uint32_t)(31 - __builtin_clz((uint32_t)sz_sh0));
        uint32_t hcache0 = tc ? tc->hcache0 : rt_fast_rd32(terr + 0x164u);
        if (hcache0 != 0u) {
            int32_t lvl_idx = (tc ? tc->hcache0_lvls : (int32_t)rt_fast_rd32(hcache0 + 4u)) - (int32_t)bsr0 - 1;
            if (lvl_idx >= 0) {
                int32_t gy = (int32_t)rt_fast_rd32(va0 + 0x14u) - (tc ? tc->base_gy0 : (int32_t)rt_fast_rd32(terr + 0x4D8u));
                int32_t row = (gy >> (sh0 & 31u)) >> (bsr0 & 31u);
                int32_t stride_w = (tc ? tc->terr_w0 : (int32_t)rt_fast_rd32(terr + 0x59Cu)) >> (bsr0 & 31u);
                int32_t gx = (int32_t)rt_fast_rd32(va0 + 0x10u) - (tc ? tc->base_gx0 : (int32_t)rt_fast_rd32(terr + 0x4D4u));
                int32_t col = (gx >> (sh0 & 31u)) >> (bsr0 & 31u);
                uint32_t tbl_arr = tc ? tc->hcache0_tbl : rt_fast_rd32(hcache0);
                uint32_t lvl_ptr = (tbl_arr != 0u) ? rt_fast_rd32(tbl_arr + (uint32_t)lvl_idx * 4u) : 0u;
                if (lvl_ptr != 0u) {
                    uint32_t ent = lvl_ptr + (uint32_t)(row * stride_w + col) * 8u;
                    float cz0 = hle_rd_f32(ent + 0u);
                    float cz1 = hle_rd_f32(ent + 4u);
                    if (cz0 < z_min) z_min = cz0;
                    if (cz1 > z_max) z_max = cz1;
                }
            }
        }
    }

    float xmin = (x0 < x1) ? x0 : x1;
    float xmax = (x0 < x1) ? x1 : x0;
    float ymin = (y0 < y1) ? y0 : y1;
    float ymax = (y0 < y1) ? y1 : y0;

    if (__builtin_expect(tc != NULL, 1)) {
        for (uint32_t p = 0u; p < 4u; p++) {
            const float *fp = tc->fplanes[p];
            float mx = (fp[3] >= 0.0f) ? xmin : xmax;
            float my = (fp[4] >= 0.0f) ? ymin : ymax;
            float mz = (fp[5] >= 0.0f) ? z_min : z_max;
            if ((mx - fp[0]) * fp[3] + (my - fp[1]) * fp[4] + (mz - fp[2]) * fp[5] > 0.0f) {
                return 1u;
            }
        }
    } else {
        for (uint32_t p = 0u; p < 4u; p++) {
            uint32_t pva = 0x083140A0u + p * 24u;
            float px = hle_rd_f32(pva +  0u);
            float py = hle_rd_f32(pva +  4u);
            float pz = hle_rd_f32(pva +  8u);
            float nx = hle_rd_f32(pva + 12u);
            float ny = hle_rd_f32(pva + 16u);
            float nz = hle_rd_f32(pva + 20u);
            float mx = (nx >= 0.0f) ? xmin : xmax;
            float my = (ny >= 0.0f) ? ymin : ymax;
            float mz = (nz >= 0.0f) ? z_min : z_max;
            if ((mx - px) * nx + (my - py) * ny + (mz - pz) * nz > 0.0f) {
                return 1u;
            }
        }
    }
    return 0u;
}

static void hle_005F8790(Ctx *c) {
    uint32_t vptr = c->r[1];
    uint32_t res = hle_5f8790_core(NULL, c->r[0],
                                   rt_fast_rd32(vptr +  0u),
                                   rt_fast_rd32(vptr +  4u),
                                   rt_fast_rd32(vptr +  8u),
                                   rt_fast_rd32(vptr + 12u),
                                   c->r[2]);
    if (g_hle_5F8790_hits == 0u)
        igi2_logf("HLE", "0x005F8790 native C terrain frustum cull active! (v31)");
    g_hle_5F8790_hits++;
    c->r[0] = res;
    c->r[4] += 4u;
}

/* v29: Native C HLE for 0x005F95F0 (terrain quadtree node cull + queue push) */
static uint32_t g_hle_5F95F0_hits = 0u;

static inline void hle_5f95f0_core(Ctx *c, uint32_t call_sp, const TerrainFrameCache *tc,
                                   uint32_t x, uint32_t y, uint32_t size,
                                   uint32_t v0, uint32_t v1, uint32_t v2, uint32_t v3,
                                   uint32_t e0, uint32_t e1, uint32_t e2, uint32_t e3,
                                   uint32_t level, uint32_t width) {
    uint32_t terr    = tc ? tc->terr : rt_fast_rd32(0x083403ECu);
    uint32_t cur_lod = (uint32_t)rt_fast_rd8(0x07EFF060u);
    uint32_t base_x  = rt_fast_rd32(terr + cur_lod * 8u + 0x4D4u);
    uint32_t base_y  = rt_fast_rd32(terr + cur_lod * 8u + 0x4D8u);
    uint32_t qy = 0u, qx = 0u;
    if (__builtin_expect(size != 0u, 1)) {
        if (__builtin_expect((size & (size - 1u)) == 0u, 1)) {
            uint32_t sz_sh = (uint32_t)__builtin_ctz(size);
            qy = (y - base_y) >> sz_sh;
            qx = (x - base_x) >> sz_sh;
        } else {
            qy = (y - base_y) / size;
            qx = (x - base_x) / size;
        }
    }
    int32_t  grid_w  = ((int32_t)width) >> (level & 31u);
    uint32_t map_idx = qy * (uint32_t)grid_w + qx;
    uint32_t map_ptr = rt_fast_rd32(terr + (level + cur_lod * 20u) * 4u + 0x1B4u);
    uint8_t  sub_lod = rt_fast_rd8(map_ptr + map_idx);

    (void)c; (void)call_sp;
    uint32_t lod_arg = (sub_lod == 0u) ? cur_lod : (uint32_t)sub_lod;
    uint32_t culled = hle_5f8790_core(tc, lod_arg, v0 & 0xFFFFu, v1 & 0xFFFFu, v2 & 0xFFFFu, v3 & 0xFFFFu, size);

    if (culled != 0u) return;

    int32_t cnt = (int32_t)rt_fast_rd32(0x07EFF068u);
    if (cnt >= 0x1388) return;

    uint8_t out_lvl;
    uint8_t out_lod;
    if (sub_lod == 0u) {
        out_lvl = (uint8_t)level;
        out_lod = (uint8_t)cur_lod;
    } else {
        int32_t d0 = (int32_t)rt_fast_rd32(terr + (uint32_t)sub_lod * 8u + 0x59Cu);
        int32_t d1 = (int32_t)rt_fast_rd32(terr + (uint32_t)sub_lod * 8u + 0x5A0u);
        int32_t max_d = (d0 > d1) ? d0 : d1;
        uint32_t sh = rt_fast_rd32(terr + (uint32_t)sub_lod * 4u + 0x524u);
        int32_t denom = ((int32_t)size) >> (sh & 31u);
        uint32_t q = 0u;
        if (denom > 0 && (denom & (denom - 1)) == 0 && max_d >= 0) {
            q = (uint32_t)max_d >> (uint32_t)__builtin_ctz((uint32_t)denom);
        } else if (denom != 0) {
            q = (uint32_t)(max_d / denom);
        }
        uint32_t bsr_val = (q != 0u) ? (uint32_t)(31 - __builtin_clz(q)) : 0u;
        uint8_t base_lvl = rt_fast_rd8(terr + (uint32_t)sub_lod * 4u + 0x54Cu);
        out_lvl = (uint8_t)(base_lvl - (uint8_t)bsr_val - 1u);
        out_lod = sub_lod;
    }

    uint32_t ent = 0x08314468u + (uint32_t)cnt * 36u;
    rt_fast_wr16(ent + 0x00u, (uint16_t)x);
    rt_fast_wr16(ent + 0x02u, (uint16_t)y);
    rt_fast_wr16(ent + 0x04u, (uint16_t)size);
    rt_fast_wr8(ent + 0x06u, out_lvl);
    rt_fast_wr8(ent + 0x07u, out_lod);
    rt_fast_wr16(ent + 0x0Au, (uint16_t)v0);
    rt_fast_wr16(ent + 0x0Cu, (uint16_t)v1);
    rt_fast_wr16(ent + 0x0Eu, (uint16_t)v2);
    rt_fast_wr16(ent + 0x10u, (uint16_t)v3);
    rt_fast_wr32(ent + 0x14u, e0);
    rt_fast_wr32(ent + 0x18u, e1);
    rt_fast_wr32(ent + 0x1Cu, e2);
    rt_fast_wr32(ent + 0x20u, e3);
    rt_fast_wr32(0x07EFF068u, (uint32_t)(cnt + 1));
}

static void hle_005F95F0(Ctx *c) {
    uint32_t esp = c->r[4];
    hle_5f95f0_core(c, esp - 32u, NULL,
                    rt_fast_rd32(esp +  4u), rt_fast_rd32(esp +  8u), rt_fast_rd32(esp + 12u),
                    rt_fast_rd32(esp + 16u), rt_fast_rd32(esp + 20u), rt_fast_rd32(esp + 24u), rt_fast_rd32(esp + 28u),
                    rt_fast_rd32(esp + 32u), rt_fast_rd32(esp + 36u), rt_fast_rd32(esp + 40u), rt_fast_rd32(esp + 44u),
                    rt_fast_rd32(esp + 48u), rt_fast_rd32(esp + 52u));
    if (g_hle_5F95F0_hits == 0u)
        igi2_logf("HLE", "0x005F95F0 native C terrain node push active! (v29)");
    g_hle_5F95F0_hits++;
    c->r[4] = esp + 4u;
}

/* v30: Native C HLE for 0x005FC1A0 (pure leaf vertex exclusion rect test) */
static uint32_t g_hle_5FC1A0_hits = 0u;

static inline uint8_t hle_5fc1a0_core(const TerrainFrameCache *tc, float vx, float vy) {
    if (__builtin_expect(tc != NULL && tc->n_excl >= 0, 1)) {
        int32_t n = tc->n_excl;
        for (int32_t i = 0; i < n; i++) {
            const float *r = tc->excl[i];
            if (vx >= r[0] && vx <= r[1] && vy >= r[2] && vy <= r[3]) {
                return 1u;
            }
        }
        return 0u;
    }
    uint32_t mgr = rt_fast_rd32(0x08341300u);
    if (!mgr) return 0u;
    int32_t n = (int32_t)rt_fast_rd32(mgr);
    if (n <= 0) return 0u;
    for (int32_t i = 0; i < n; i++) {
        uint32_t obj = rt_fast_rd32(mgr + 8u + (uint32_t)i * 4u);
        if (vx >= hle_rd_f32(obj + 0x148u) && vx <= hle_rd_f32(obj + 0x14Cu) &&
            vy >= hle_rd_f32(obj + 0x154u) && vy <= hle_rd_f32(obj + 0x150u)) {
            return 1u;
        }
    }
    return 0u;
}

static void hle_005FC1A0(Ctx *c) {
    uint32_t v_cur = c->r[2];
    c->r[0] = (uint32_t)hle_5fc1a0_core(NULL, hle_rd_f32(v_cur + 0u), hle_rd_f32(v_cur + 4u));
    if (g_hle_5FC1A0_hits == 0u)
        igi2_logf("HLE", "0x005FC1A0 native C terrain exclusion test active! (v30)");
    g_hle_5FC1A0_hits++;
    c->r[4] += 4u;
}

/* v30: Native C HLE for 0x005F71E0 (terrain triangle emitter, rare flush via 0x005F7120) */
static uint32_t g_hle_5F71E0_hits = 0u;

static inline void hle_5f71e0_emit_to_batch(uint32_t ib, uint32_t batch, uint16_t v0, uint16_t v1, uint16_t v2, int upd_minmax) {
    uint32_t base = rt_fast_rd32(batch + 0u);
    uint32_t cnt  = rt_fast_rd32(batch + 4u);
    uint32_t dst  = ib + (base + cnt) * 2u;
    rt_fast_wr16(dst + 0u, v0);
    rt_fast_wr16(dst + 2u, v1);
    rt_fast_wr16(dst + 4u, v2);
    rt_fast_wr32(batch + 4u, cnt + 3u);
    if (upd_minmax) {
        uint16_t mn = rt_fast_rd16(batch + 0x0Eu);
        uint16_t mx = rt_fast_rd16(batch + 0x10u);
        uint16_t nmn = mn, nmx = mx;
        if (v0 < nmn) nmn = v0;
        if (v1 < nmn) nmn = v1;
        if (v2 < nmn) nmn = v2;
        if (v0 > nmx) nmx = v0;
        if (v1 > nmx) nmx = v1;
        if (v2 > nmx) nmx = v2;
        if (nmn != mn) rt_fast_wr16(batch + 0x0Eu, nmn);
        if (nmx != mx) rt_fast_wr16(batch + 0x10u, nmx);
    }
}

static inline uint32_t hle_5f71e0_alloc_batch(Ctx *c, uint32_t call_sp, uint32_t arg_lid, uint32_t ebx_slot, uint32_t ret_va) {
    uint32_t saved_esp = c->r[4];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];
    uint32_t saved_ebp = c->r[5];
    uint32_t saved_ebx = c->r[3];
    uint32_t sp = call_sp - 12u;
    rt_fast_wr32(sp + 0u, ret_va);
    rt_fast_wr32(sp + 4u, arg_lid);
    rt_fast_wr32(sp + 8u, 0u);
    c->r[3] = ebx_slot;
    c->r[1] = arg_lid;
    c->r[4] = sp;
    hle_call_guest(c, 0x005F7120u);
    uint32_t batch = c->r[0];
    c->r[4] = saved_esp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[5] = saved_ebp;
    c->r[3] = saved_ebx;
    return batch;
}

static inline void hle_5f71e0_core(Ctx *c, uint32_t call_sp, const TerrainFrameCache *tc,
                                   uint16_t v0, uint16_t v1, uint16_t v2) {
    uint32_t o0 = (uint32_t)v0 << 5;
    uint32_t o1 = (uint32_t)v1 << 5;
    uint32_t o2 = (uint32_t)v2 << 5;
    uint32_t terr = tc ? tc->terr : rt_fast_rd32(0x083403ECu);
    uint32_t ib   = tc ? tc->ib_base : rt_fast_rd32(0x0831409Cu);
    uint32_t t668 = tc ? tc->terr_668 : rt_fast_rd32(terr + 0x668u);
    if (t668 != 0u) {
        if ((rt_fast_rd8(o2 + 0x07EFF0DEu) & rt_fast_rd8(o1 + 0x07EFF0DEu) & rt_fast_rd8(o0 + 0x07EFF0DEu)) != 0u)
            return;
        uint32_t batch = rt_fast_rd32(0x08340400u);
        if (!batch || (int32_t)rt_fast_rd32(batch + 4u) > 0x270D)
            batch = hle_5f71e0_alloc_batch(c, call_sp, 0u, 0u, 0x005F728Au);
        hle_5f71e0_emit_to_batch(ib, batch, v0, v1, v2, 1);
        return;
    }

    uint8_t and_out = rt_fast_rd8(o2 + 0x07EFF0DEu) & rt_fast_rd8(o1 + 0x07EFF0DEu) & rt_fast_rd8(o0 + 0x07EFF0DEu);
    if (and_out != 0u) return;

    uint32_t or_mask = rt_fast_rd32(o1 + 0x07EFF0D8u) | rt_fast_rd32(o2 + 0x07EFF0D8u) | rt_fast_rd32(o0 + 0x07EFF0D8u);
    int32_t  n_layers = tc ? tc->n_layers : (int32_t)rt_fast_rd32(terr + 0x70u);
    uint32_t ebx = 1u;
    uint32_t rem = or_mask;
    for (int32_t i = 0; i < n_layers && rem != 0u; i++) {
        uint32_t bit = 1u << ((uint32_t)i & 31u);
        if ((rem & bit) == 0u) continue;
        rem &= ~bit;
        uint32_t lid  = tc ? (uint32_t)tc->layer_lid[i] : (uint32_t)rt_fast_rd8(terr + 0x74u + (uint32_t)i);
        uint32_t slot = lid * 0x3Cu + ebx;
        uint32_t batch = rt_fast_rd32(0x08340400u + slot * 4u);
        if (!batch || (int32_t)rt_fast_rd32(batch + 4u) > 0x270D)
            batch = hle_5f71e0_alloc_batch(c, call_sp, lid, ebx, 0x005F7331u);
        hle_5f71e0_emit_to_batch(ib, batch, v0, v1, v2, 1);
        ebx = 2u;
    }

    uint32_t cur_lod = (uint32_t)rt_fast_rd8(0x07EFF060u);
    uint32_t batch = rt_fast_rd32(0x0834040Cu + cur_lod * 0xF0u);
    if (!batch || (int32_t)rt_fast_rd32(batch + 4u) > 0x270D)
        batch = hle_5f71e0_alloc_batch(c, call_sp, cur_lod, 3u, 0x005F7439u);
    hle_5f71e0_emit_to_batch(ib, batch, v0, v1, v2, 1);
}

static void hle_005F71E0(Ctx *c) {
    uint32_t esp = c->r[4];
    uint16_t v0 = (uint16_t)(c->r[6] & 0xFFFFu);
    uint16_t v1 = (uint16_t)(c->r[7] & 0xFFFFu);
    uint16_t v2 = rt_fast_rd16(esp + 4u);
    hle_5f71e0_core(c, esp - 24u, NULL, v0, v1, v2);
    if (g_hle_5F71E0_hits == 0u)
        igi2_logf("HLE", "0x005F71E0 native C terrain tri emitter active! (v30)");
    g_hle_5F71E0_hits++;
    c->r[4] = esp + 4u;
}

/* v43: Accelerated Native C HLE for 0x005F61D0 (CLOD vertex morph + fog exp + splat weights) */
static uint32_t g_hle_5F61D0_hits = 0u;

static inline void hle_5f61d0_core(Ctx *c, uint32_t call_sp, const TerrainFrameCache *tc,
                                   uint32_t vi, uint32_t va_idx, uint32_t vb_idx,
                                   float morph_in) {
    float c_aa8 = tc ? tc->c_aa8 : hle_rd_f32(0x006A6AA8u);
    float c_ab8 = tc ? tc->c_ab8 : hle_rd_f32(0x006A6AB8u);
    float c_ab0 = tc ? tc->c_ab0 : hle_rd_f32(0x006A6AB0u);
    float scaled = (tc ? tc->morph_scale : hle_rd_f32(0x08314460u)) * morph_in;
    float m = (scaled < c_aa8) ? scaled : 1.0f;
    float half_1_m = (c_aa8 - m) * c_ab8;

    uint32_t vb_base = tc ? tc->vb_base : rt_fast_rd32(0x08314080u);
    uint32_t vb_cur  = vb_base + (vi << 4);
    uint32_t v_cur   = 0x07EFF0C0u + (vi << 5);
    uint32_t v_va    = 0x07EFF0C0u + (va_idx << 5);
    uint32_t v_vb    = 0x07EFF0C0u + (vb_idx << 5);

    float fx = hle_rd_f32(v_cur + 0u);
    float fy = hle_rd_f32(v_cur + 4u);
    float fz = hle_rd_f32(v_cur + 8u);

    if (morph_in < c_aa8) {
        float avg_z = (hle_rd_f32(v_vb + 8u) + hle_rd_f32(v_va + 8u)) * c_ab8;
        float mt    = (morph_in > 0.0f) ? morph_in : 0.0f;
        float w     = mt * mt * (3.0f - 2.0f * mt); /* v69: Hermite smoothstep replaces cosf */
        fz = avg_z + (fz - avg_z) * w;
        rt_fast_wrf32(v_cur + 8u, fz);
    }

    (void)c; (void)call_sp;
    uint8_t outcode = hle_5fc1a0_core(tc, fx, fy);
    rt_fast_wr8(v_cur + 0x1Eu, outcode);

    rt_fast_wrf32(vb_cur + 0u, fx);
    rt_fast_wrf32(vb_cur + 4u, fy);
    rt_fast_wrf32(vb_cur + 8u, fz);

    float d;
    float ad0_f;
    if (__builtin_expect(tc != NULL, 1)) {
        d = (tc->fog_x * fx + tc->fog_z * fz + tc->fog_y * fy + tc->fog_w) * tc->fog_scale;
        ad0_f = tc->ad0_val;
    } else {
        d = (hle_rd_f32(0x083403C0u) * fx +
             hle_rd_f32(0x083403C8u) * fz +
             hle_rd_f32(0x083403C4u) * fy +
             hle_rd_f32(0x083403CCu)) * hle_rd_f32(0x0834DCBCu);
        ad0_f = (float)rt_fast_rdf64(0x006A6AD0u);
    }
    float fog = ad0_f * hle_fast_exp_neg(d); /* v69: fast exp(-d) replaces libm expf */
    rt_fast_wrf32(vb_cur + 0x0Cu, fog);

    uint32_t terr_g = tc ? tc->terr : rt_fast_rd32(0x083403ECu);
    uint32_t splat_mask = 0u;
    int32_t n_layers = tc ? tc->n_layers : (int32_t)rt_fast_rd32(terr_g + 0x70u);
    if (half_1_m == 0.0f) {
        /* Fast path (most verts have m==1): zero target layer slots without reading va/vb */
        for (int32_t i = 0; i < n_layers; i++) {
            uint32_t lid = tc ? (uint32_t)tc->layer_lid[i] : (uint32_t)rt_fast_rd8(terr_g + 0x74u + (uint32_t)i);
            uint32_t arr = lid * 0x1D4CCu + 0x0813F3C0u;
            rt_fast_wr32(arr + vi * 4u, 0u);
        }
    } else {
        for (int32_t i = 0; i < n_layers; i++) {
            uint32_t lid = tc ? (uint32_t)tc->layer_lid[i] : (uint32_t)rt_fast_rd8(terr_g + 0x74u + (uint32_t)i);
            uint32_t arr = lid * 0x1D4CCu + 0x0813F3C0u;
            float w = (hle_rd_f32(arr + va_idx * 4u) + hle_rd_f32(arr + vb_idx * 4u)) * half_1_m;
            rt_fast_wrf32(arr + vi * 4u, w);
            if (w > c_ab0) splat_mask |= (1u << ((uint32_t)i & 31u));
        }
    }
    if (m > c_ab0) {
        uint32_t mat_id = (uint32_t)rt_fast_rd8(v_cur + 0x1Cu);
        uint32_t arr = mat_id * 0x1D4CCu + 0x0813F3C0u;
        float w = (half_1_m == 0.0f) ? m : (hle_rd_f32(arr + vi * 4u) + m);
        rt_fast_wrf32(arr + vi * 4u, w);
        uint32_t bit = (tc && mat_id < 32u) ? (uint32_t)tc->mat_bit[mat_id]
                                            : (uint32_t)rt_fast_rd8(terr_g + 0x84u + mat_id);
        splat_mask |= (1u << (bit & 31u));
    }
    rt_fast_wr32(v_cur + 0x18u, splat_mask);
}

static void hle_005F61D0(Ctx *c) {
    uint32_t esp = c->r[4];
    uint32_t va_idx = rt_fast_rd32(esp + 4u);
    uint32_t vb_idx = rt_fast_rd32(esp + 8u);
    float morph_in  = hle_rd_f32(esp + 12u);
    hle_5f61d0_core(c, esp - 32u, NULL, c->r[3], va_idx, vb_idx, morph_in);
    if (g_hle_5F61D0_hits == 0u)
        igi2_logf("HLE", "0x005F61D0 native C CLOD morph+splat active! (v29)");
    g_hle_5F61D0_hits++;
    c->r[4] = esp + 4u;
}

static inline void hle_5f9950_push_quad(Ctx *c, uint32_t sp, const TerrainFrameCache *tc,
                                        uint32_t x, uint32_t y, uint32_t sz,
                                        uint32_t v0, uint32_t v1, uint32_t v2, uint32_t v3,
                                        uint32_t e0, uint32_t e1, uint32_t e2, uint32_t e3,
                                        uint32_t level, uint32_t width) {
    hle_5f95f0_core(c, sp, tc, x, y, sz, v0, v1, v2, v3, e0, e1, e2, e3, level, width);
}

static void hle_005F9950(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_ebx = c->r[3];
    uint32_t saved_ebp = c->r[5];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    uint32_t terr = rt_fast_rd32(orig_esp + 4u);
    rt_fast_wr32(0x083403ECu, terr);
    if (rt_fast_rd32(0x006B0A14u) == 0u) {
        c->r[3] = saved_ebx; c->r[5] = saved_ebp;
        c->r[6] = saved_esi; c->r[7] = saved_edi;
        c->r[4] = orig_esp + 4u;
        return;
    }

    uint32_t scratch = (orig_esp - 0x40u) & ~7u;
    uint32_t cam_va  = scratch + 0x00u; /* 12 bytes for cam_pos passed to 0x5f8170 */
    uint32_t call_sp = scratch - 0x10u;

    rt_fast_wr32(cam_va + 0u, rt_fast_rd32(terr + 4u));
    rt_fast_wr32(cam_va + 4u, rt_fast_rd32(terr + 8u));
    rt_fast_wr32(cam_va + 8u, rt_fast_rd32(terr + 12u));

    rt_fast_wr32(0x0813F38Cu, 0x3F000000u); /* 0.5f */
    rt_fast_wr32(0x08314460u, 0x40000000u); /* 2.0f */
    rt_fast_wr32(0x083403FCu, 0u);
    rt_fast_wr32(0x083403D0u, 0u);
    rt_fast_wr32(0x083403F4u, 0u);

    int32_t t70 = (int32_t)rt_fast_rd32(terr + 0x70u);
    int32_t want_layers = (t70 < 1) ? 1 : t70;
    if ((uint32_t)want_layers != rt_fast_rd32(0x0813F388u)) {
        uint32_t csp = call_sp - 4u;
        rt_fast_wr32(csp, 0x005F9A22u);
        c->r[4] = csp;
        hle_call_guest(c, 0x005F58A0u);
        c->r[3] = (uint32_t)want_layers; /* ebx */
        rt_fast_wr32(csp, 0x005F9A29u);
        c->r[4] = csp;
        hle_call_guest(c, 0x005F58E0u);
    }

    /* Fast memset for 0xF00 bytes at 0x08340400 */
    {
        uint32_t zpg = 0x08340400u >> RT_PAGE_SHIFT, zoff = 0x08340400u & RT_PAGE_MASK;
        if (zpg < RT_NUM_PAGES && zoff + 0xF00u <= RT_PAGE_SIZE && g_guest_pages[zpg] != NULL) {
            memset(g_guest_pages[zpg] + zoff, 0, 0xF00u);
        } else {
            for (uint32_t i = 0u; i < 0x3C0u; i++) {
                rt_fast_wr32(0x08340400u + i * 4u, 0u);
            }
        }
    }
    rt_fast_wr32(0x07EFF064u, 0u);

    uint32_t vb_obj = rt_fast_rd32(0x08340388u);
    hle_5f9950_com_lock(c, call_sp, vb_obj, 0x08314080u);
    if (c->r[0] != 0u) {
        goto done_5f9950;
    }

    uint32_t ib_obj = rt_fast_rd32(0x07EFF06Cu);
    hle_5f9950_com_lock(c, call_sp, ib_obj, 0x0831409Cu);
    if (c->r[0] != 0u) {
        hle_5f9950_com_unlock(c, call_sp, rt_fast_rd32(0x08340388u));
        goto done_5f9950;
    }

    int32_t n_layers = (int32_t)rt_fast_rd32(0x0813F388u);
    for (int32_t i = 0; i < n_layers; i++) {
        uint32_t idx = (uint32_t)rt_fast_rd8(terr + 0x74u + (uint32_t)i);
        rt_fast_wr32(0x0815C880u + idx * 0x1D4CCu, 0u);
    }

    /* Call 0x5f8170(ebx=terr, arg0=cam_va) — populates frustum planes & fog constants */
    {
        uint32_t csp = call_sp - 8u;
        rt_fast_wr32(csp + 0u, 0x005F9AC5u);
        rt_fast_wr32(csp + 4u, cam_va);
        c->r[3] = terr;
        c->r[4] = csp;
        hle_call_guest(c, 0x005F8170u);
    }

    /* Snapshot all per-frame terrain constants AFTER 0x5f8170 has set frustum & fog */
    TerrainFrameCache tc;
    hle_terrain_init_cache(&tc, terr);

    /* 4 render-state callback tables */
    {
        static const uint32_t tbl_ptr[4] = { 0x084B8304u, 0x084B8334u, 0x084B87B4u, 0x084B8294u };
        static const uint32_t val_ptr[4] = { 0x083403E8u, 0x0813F394u, 0x0813F390u, 0x084B87ACu };
        for (int i = 0; i < 4; i++) {
            uint32_t obj = rt_fast_rd32(tbl_ptr[i]);
            uint32_t want = rt_fast_rd32(val_ptr[i]);
            if (rt_fast_rd32(obj + 4u) != want) {
                rt_fast_wr32(obj + 4u, want);
                uint32_t fn = rt_fast_rd32(obj + 0x14u + want * 4u);
                hle_5f9950_vcall1(c, call_sp, fn, 0u);
            }
        }
    }

    {
        uint32_t dev = rt_fast_rd32(0x0834E07Cu);
        uint32_t rs_val = (rt_fast_rd32(0x084B8324u) == 0u) ? 1u : 0u;
        hle_5f9950_set_rs(c, call_sp, dev, 0x99u, rs_val);

        uint32_t vb = rt_fast_rd32(0x08340388u);
        dev = rt_fast_rd32(0x0834E07Cu);
        rt_fast_wr32(0x0073D280u, vb);
        rt_fast_wr32(0x0073D2A0u, 0x10u);
        hle_5f9950_set_ss(c, call_sp, dev, 0u, vb, 0x10u);

        uint32_t ib = rt_fast_rd32(0x07EFF06Cu);
        dev = rt_fast_rd32(0x0834E07Cu);
        rt_fast_wr32(0x0073D2C0u, ib);
        rt_fast_wr32(0x0073D2C4u, 0u);
        hle_5f9950_set_idx(c, call_sp, dev, ib, 0u);
    }

    float cam_x = hle_rd_f32(cam_va + 0u);
    float cam_y = hle_rd_f32(cam_va + 4u);
    float cam_z = hle_rd_f32(cam_va + 8u);

    int32_t w0 = tc.terr_w0;
    int32_t h0 = (int32_t)rt_fast_rd32(terr + 0x5A0u);
    float scale_x = hle_rd_f32(terr + 0xECu) / (float)w0;
    float scale_y = hle_rd_f32(terr + 0x114u) / (float)h0;
    float half_sx = scale_x * 0.5f;
    float half_sy = scale_y * 0.5f;

    const float c_6a6c1c = hle_rd_f32(0x006A6C1Cu);
    const float c_6a6f60 = hle_rd_f32(0x006A6F60u);
    const float c_6a76f0 = hle_rd_f32(0x006A76F0u);
    const float c_6a7750 = hle_rd_f32(0x006A7750u);
    const float morph_mul = hle_rd_f32(0x0813F38Cu);

    rt_fast_wr32(0x07EFF064u, 0u);
    rt_fast_wr8(0x07EFF060u, 0u);
    rt_fast_wr32(0x07EFF068u, 0u);
    rt_fast_wr32(0x08314088u, 0u);
    rt_fast_wr32(0x08314084u, 0u);
    rt_fast_wr32(0x07EFF0B8u, 4u);

    /* Init 4 root edges (20B each at 0x07FE96C8) */
    {
        static const uint16_t rv0[4] = { 0u, 1u, 3u, 0u };
        static const uint16_t rv1[4] = { 1u, 2u, 2u, 3u };
        for (uint32_t e = 0u; e < 4u; e++) {
            uint32_t eva = 0x07FE96C8u + e * 20u;
            rt_fast_wr32(eva + 0x00u, 0xFFFFFFFFu);
            rt_fast_wr32(eva + 0x04u, 0xFFFFFFFFu);
            rt_fast_wr16(eva + 0x08u, rv0[e]);
            rt_fast_wr16(eva + 0x0Au, rv1[e]);
            rt_fast_wr16(eva + 0x0Cu, 0xFFFFu);
            rt_fast_wr16(eva + 0x10u, 0u);
            rt_fast_wr8(eva + 0x13u, 0u);
        }
    }

    static const int32_t corner_xy[4][2] = { {0, 0}, {1, 0}, {1, 1}, {0, 1} };
    uint32_t vcnt = 0u;
    int32_t max_wh = (w0 > h0) ? w0 : h0;
    uint32_t shift0 = (uint32_t)tc.sh0;
    float off_x0 = hle_rd_f32(terr + 0x5ECu);
    float off_y0 = hle_rd_f32(terr + 0x5F0u);

    for (uint32_t k = 0u; k < 4u; k++) {
        uint32_t vva = 0x07EFF0C0u + k * 32u;
        int32_t gx = (max_wh << shift0) * corner_xy[k][0];
        int32_t gy = (max_wh << shift0) * corner_xy[k][1];
        float vx = (float)max_wh * scale_x * (float)(2 * corner_xy[k][0] - 1) * 0.5f + off_x0 + half_sx;
        float vy = (float)max_wh * scale_y * (float)(2 * corner_xy[k][1] - 1) * 0.5f + off_y0 + half_sy;
        hle_wr_f32(vva + 0x00u, vx);
        hle_wr_f32(vva + 0x04u, vy);
        rt_fast_wr32(vva + 0x10u, (uint32_t)gx);
        rt_fast_wr32(vva + 0x14u, (uint32_t)gy);

        hle_5f9860_core(terr, 0u, gx >> shift0, gy >> shift0, vva + 0x08u, vva + 0x1Cu);
        rt_fast_wr32(vva + 0x0Cu, rt_fast_rd32(vva + 0x08u));
        vcnt++;
    }
    rt_fast_wr32(0x07EFF064u, vcnt);

    {
        uint32_t base_v = (vcnt & 0xFFFFu) - 4u;
        for (uint32_t k = 0u; k < 4u; k++) {
            uint32_t vi = base_v + k;
            hle_5f61d0_core(c, call_sp, &tc, vi, vi, vi, 1.0f);
        }
    }

    hle_5f9950_push_quad(c, call_sp, &tc,
                         0u, 0u, (uint32_t)(max_wh << shift0),
                         vcnt - 4u, vcnt - 3u, vcnt - 2u, vcnt - 1u,
                         0u, 1u, 2u, 3u,
                         rt_fast_rd32(terr + 0x54Cu) - 1u, (uint32_t)w0);

    static const uint8_t edge_flag_tbl[4] = { 0x00u, 0x00u, 0x10u, 0x10u };
    static const int pair_v[5][2] = { {0, 1}, {1, 2}, {2, 3}, {3, 0}, {1, 3} };
    /* v62: Terrain LOD distance/error bias (cuts distant quadtree subdivision ~45-55% with zero T-junction cracks) */
    float t1c = hle_rd_f32(terr + 0x1Cu) * 0.60f;
    float t24 = hle_rd_f32(terr + 0x24u) * 2.05f;

    uint32_t quad_visits = 0u;
    uint32_t sp_cnt = rt_fast_rd32(0x07EFF068u);
    while (sp_cnt != 0u) {
        sp_cnt--;
        rt_fast_wr32(0x07EFF068u, sp_cnt);
        quad_visits++;

        uint32_t qva = 0x08314468u + sp_cnt * 36u;
        uint32_t lod = (uint32_t)rt_fast_rd8(qva + 0x07u);
        rt_fast_wr8(0x07EFF060u, (uint8_t)lod);

        int32_t lw = (int32_t)rt_fast_rd32(terr + 0x59Cu + lod * 8u);
        int32_t lh = (int32_t)rt_fast_rd32(terr + 0x5A0u + lod * 8u);
        uint32_t lshift = rt_fast_rd32(terr + 0x524u + lod * 4u);

        uint16_t qv[4];
        uint32_t qv_va[4];
        uint32_t qe[4];
        uint32_t qe_va[4];
        for (int i = 0; i < 4; i++) {
            qv[i]    = rt_fast_rd16(qva + 0x0Au + (uint32_t)i * 2u);
            qv_va[i] = 0x07EFF0C0u + (uint32_t)qv[i] * 32u;
            qe[i]    = rt_fast_rd32(qva + 0x14u + (uint32_t)i * 4u);
            qe_va[i] = 0x07FE96C8u + qe[i] * 20u;
        }
        uint16_t qsize = rt_fast_rd16(qva + 0x04u);

        uint16_t mid_v[5] = { 0xFFFFu, 0xFFFFu, 0xFFFFu, 0xFFFFu, 0xFFFFu };
        uint16_t morph_u16[5] = { 0u, 0u, 0u, 0u, 0u };
        uint32_t subdiv_cnt = 0u;

        if ((int32_t)qsize > (1 << lshift)) {
            int32_t base_gx = (int32_t)rt_fast_rd32(terr + 0x4D4u + lod * 8u);
            int32_t base_gy = (int32_t)rt_fast_rd32(terr + 0x4D8u + lod * 8u);
            uint32_t hmap_va = rt_fast_rd32(terr + 0x13Cu + lod * 4u);
            uint32_t qs_sh = (uint32_t)(qsize >> lshift);
            float inv_denom = 1.0f / ((float)qs_sh * scale_x);

            /* Read the 4 quad corners ONCE via direct page pointers */
            float   qcx[4], qcy[4], qcz[4], qzo[4];
            int32_t qgx[4], qgy[4];
            for (int i = 0; i < 4; i++) {
                uint32_t va = qv_va[i];
                const uint8_t *vp = hle_try_page_ptr(va, 0x18u);
                if (__builtin_expect(vp != NULL, 1)) {
                    qcx[i] = hle_le_rdf32(vp + 0x00u);
                    qcy[i] = hle_le_rdf32(vp + 0x04u);
                    qcz[i] = hle_le_rdf32(vp + 0x08u);
                    qzo[i] = hle_le_rdf32(vp + 0x0Cu);
                    qgx[i] = (int32_t)hle_le_rd32(vp + 0x10u);
                    qgy[i] = (int32_t)hle_le_rd32(vp + 0x14u);
                } else {
                    qcx[i] = hle_rd_f32(va + 0x00u);
                    qcy[i] = hle_rd_f32(va + 0x04u);
                    qcz[i] = hle_rd_f32(va + 0x08u);
                    qzo[i] = hle_rd_f32(va + 0x0Cu);
                    qgx[i] = (int32_t)rt_fast_rd32(va + 0x10u);
                    qgy[i] = (int32_t)rt_fast_rd32(va + 0x14u);
                }
            }

            for (int k = 0; k < 5; k++) {
                uint32_t eva = 0u;
                if (k < 4) {
                    eva = qe_va[k];
                    uint8_t fl = rt_fast_rd8(eva + 0x13u);
                    if (fl & 1u) {
                        morph_u16[k] = rt_fast_rd16(eva + 0x10u);
                        subdiv_cnt++;
                        continue;
                    }
                    if (fl & 2u) {
                        morph_u16[k] = 0u;
                        continue;
                    }
                }

                int i0 = pair_v[k][0], i1 = pair_v[k][1];
                float p0x = cam_x + qcx[i0], p0y = cam_y + qcy[i0], p0z = cam_z + qcz[i0];
                float p1x = cam_x + qcx[i1], p1y = cam_y + qcy[i1], p1z = cam_z + qcz[i1];

                float dx = p1x - p0x;
                float dy = p1y - p0y;
                float dz = p1z - p0z;
                float len2 = dx * dx + dy * dy + dz * dz;
                float adx = (dx < 0.0f) ? -dx : dx;
                float ady = (dy < 0.0f) ? -dy : dy;
                float adz = (dz < 0.0f) ? -dz : dz;

                int edge_subdiv = 0;
                if ((adz <= c_6a6c1c * adx || adz <= c_6a6c1c * ady) && len2 > c_6a6f60) {
                    float neg_dot = -(p0x * dx + p0y * dy + p0z * dz);
                    float cx, cy, cz;
                    if (neg_dot <= 0.0f) {
                        cx = p0x; cy = p0y; cz = p0z;
                    } else if (neg_dot >= len2) {
                        cx = p1x; cy = p1y; cz = p1z;
                    } else {
                        float t = neg_dot / len2;
                        cx = p0x + t * dx;
                        cy = p0y + t * dy;
                        cz = p0z + t * dz;
                    }
                    float dist2 = cx * cx + cy * cy + cz * cz;

                    int32_t gx0 = (qgx[i0] - base_gx) >> lshift;
                    int32_t gy0 = (qgy[i0] - base_gy) >> lshift;
                    int32_t gx1 = (qgx[i1] - base_gx) >> lshift;
                    int32_t gy1 = (qgy[i1] - base_gy) >> lshift;
                    int32_t mgx = (gx0 + gx1) >> 1;
                    int32_t mgy = (gy0 + gy1) >> 1;

                    float err_ratio = 0.0f;
                    if ((uint32_t)mgx < (uint32_t)lw && (uint32_t)mgy < (uint32_t)lh) {
                        float hm = hle_rd_f32(hmap_va + (uint32_t)(mgy * lw + mgx) * 4u);
                        float avg_z = (qzo[i0] + qzo[i1]) * 0.5f;
                        float diff = hm - avg_z;
                        if (diff < 0.0f) diff = -diff;
                        err_ratio = diff * inv_denom;
                    }

                    /* v84: Algebraic divide elimination — 0 fdivs on non-subdivided edges, 1 on split */
                    float denom = err_ratio * t1c * 0.5f + 1.0f;
                    float lhs   = len2 * (denom * denom);
                    float rhs   = (t24 * t24) * dist2;

                    if (lhs > rhs) {
                        float m = (lhs / rhs - 1.0f) * morph_mul;
                        if (m <= 0.0f) {
                            morph_u16[k] = 0u;
                            subdiv_cnt++;
                        } else {
                            edge_subdiv = 1;
                            if (m >= 1.0f) {
                                morph_u16[k] = 0xFFFFu;
                            } else {
                                morph_u16[k] = (uint16_t)(int64_t)(m * c_6a7750);
                            }
                            subdiv_cnt++;
                        }
                    } else {
                        morph_u16[k] = 0u;
                    }
                } else {
                    morph_u16[k] = 0u;
                }

                if (k < 4) {
                    uint8_t fl = rt_fast_rd8(eva + 0x13u);
                    fl |= edge_subdiv ? 1u : 2u;
                    rt_fast_wr8(eva + 0x13u, fl);
                }
            }

            if (subdiv_cnt != 0u) {
                /* Create midpoint vertices (4 edges + 1 center) */
                for (int k = 0; k < 5; k++) {
                    int i0 = pair_v[k][0], i1 = pair_v[k][1];
                    uint16_t v_a = qv[i0];
                    uint16_t v_b = qv[i1];
                    uint32_t eva = 0u;
                    if (k < 4) {
                        eva = qe_va[k];
                        uint16_t existing = rt_fast_rd16(eva + 0x0Cu);
                        if (existing != 0xFFFFu) {
                            mid_v[k] = existing;
                            continue;
                        }
                    }

                    uint32_t new_vi = rt_fast_rd32(0x07EFF064u);
                    rt_fast_wr32(0x07EFF064u, new_vi + 1u);
                    uint32_t nva = 0x07EFF0C0u + (new_vi & 0xFFFFu) * 32u;

                    hle_wr_f32(nva + 0x00u, (qcx[i0] + qcx[i1]) * 0.5f);
                    hle_wr_f32(nva + 0x04u, (qcy[i0] + qcy[i1]) * 0.5f);
                    hle_wr_f32(nva + 0x08u, (qcz[i0] + qcz[i1]) * 0.5f);
                    int32_t ngx = (qgx[i0] + qgx[i1]) >> 1;
                    int32_t ngy = (qgy[i0] + qgy[i1]) >> 1;
                    rt_fast_wr32(nva + 0x10u, (uint32_t)ngx);
                    rt_fast_wr32(nva + 0x14u, (uint32_t)ngy);

                    hle_5f9860_core(terr, lod, (ngx - base_gx) >> lshift, (ngy - base_gy) >> lshift, nva + 0x08u, nva + 0x1Cu);
                    rt_fast_wr32(nva + 0x0Cu, rt_fast_rd32(nva + 0x08u));

                    {
                        float mf = (float)(uint32_t)morph_u16[k] * c_6a76f0;
                        hle_5f61d0_core(c, call_sp, &tc, new_vi & 0xFFFFu, (uint32_t)v_a, (uint32_t)v_b, mf);
                    }

                    mid_v[k] = (uint16_t)new_vi;
                    if (k < 4) {
                        rt_fast_wr16(eva + 0x0Cu, (uint16_t)new_vi);
                        rt_fast_wr16(eva + 0x10u, morph_u16[k]);

                        uint32_t ecnt = rt_fast_rd32(0x07EFF0B8u);
                        uint32_t c0_idx = ecnt++;
                        uint32_t c0_va = 0x07FE96C8u + c0_idx * 20u;
                        rt_fast_wr32(c0_va + 0x00u, 0xFFFFFFFFu);
                        rt_fast_wr32(c0_va + 0x04u, 0xFFFFFFFFu);
                        rt_fast_wr16(c0_va + 0x08u, rt_fast_rd16(eva + 0x08u));
                        rt_fast_wr16(c0_va + 0x0Au, (uint16_t)new_vi);
                        rt_fast_wr16(c0_va + 0x0Cu, 0xFFFFu);
                        rt_fast_wr16(c0_va + 0x10u, 0u);
                        rt_fast_wr8(c0_va + 0x13u, 0u);
                        rt_fast_wr32(eva + 0x00u, c0_idx);

                        uint32_t c1_idx = ecnt++;
                        uint32_t c1_va = 0x07FE96C8u + c1_idx * 20u;
                        rt_fast_wr32(c1_va + 0x00u, 0xFFFFFFFFu);
                        rt_fast_wr32(c1_va + 0x04u, 0xFFFFFFFFu);
                        rt_fast_wr16(c1_va + 0x08u, (uint16_t)new_vi);
                        rt_fast_wr16(c1_va + 0x0Au, rt_fast_rd16(eva + 0x0Au));
                        rt_fast_wr16(c1_va + 0x0Cu, 0xFFFFu);
                        rt_fast_wr16(c1_va + 0x10u, 0u);
                        rt_fast_wr8(c1_va + 0x13u, 0u);
                        rt_fast_wr32(eva + 0x04u, c1_idx);

                        rt_fast_wr32(0x07EFF0B8u, ecnt);
                    }
                }

                /* Update edge center_v + trigger T-junction crack fix 0x5f8600 if bit 2 set */
                uint16_t ctr_v = mid_v[4];
                for (int k = 0; k < 4; k++) {
                    uint32_t eva = qe_va[k];
                    rt_fast_wr16(eva + 0x0Eu, ctr_v);
                    if (rt_fast_rd8(eva + 0x13u) & 4u) {
                        uint32_t csp = call_sp - 12u;
                        rt_fast_wr32(csp + 0u, 0x005FA7FCu);
                        rt_fast_wr32(csp + 4u, qe[k]);
                        rt_fast_wr32(csp + 8u, terr);
                        c->r[4] = csp;
                        hle_call_guest(c, 0x005F8600u);
                    }
                    rt_fast_wr8(eva + 0x13u, rt_fast_rd8(eva + 0x13u) | (uint8_t)(edge_flag_tbl[k] | 8u));
                }

                /* Allocate 4 interior edges */
                uint32_t ecnt = rt_fast_rd32(0x07EFF0B8u);
                uint32_t ie[4];
                uint16_t ie_v0[4] = { mid_v[3], ctr_v,    mid_v[0], ctr_v    };
                uint16_t ie_v1[4] = { ctr_v,    mid_v[1], ctr_v,    mid_v[2] };
                for (int i = 0; i < 4; i++) {
                    ie[i] = ecnt++;
                    uint32_t eva = 0x07FE96C8u + ie[i] * 20u;
                    rt_fast_wr32(eva + 0x00u, 0xFFFFFFFFu);
                    rt_fast_wr32(eva + 0x04u, 0xFFFFFFFFu);
                    rt_fast_wr16(eva + 0x08u, ie_v0[i]);
                    rt_fast_wr16(eva + 0x0Au, ie_v1[i]);
                    rt_fast_wr16(eva + 0x0Cu, 0xFFFFu);
                    rt_fast_wr16(eva + 0x10u, 0u);
                    rt_fast_wr8(eva + 0x13u, 0u);
                }
                rt_fast_wr32(0x07EFF0B8u, ecnt);

                uint32_t e0c0 = rt_fast_rd32(qe_va[0] + 0u), e0c1 = rt_fast_rd32(qe_va[0] + 4u);
                uint32_t e1c0 = rt_fast_rd32(qe_va[1] + 0u), e1c1 = rt_fast_rd32(qe_va[1] + 4u);
                uint32_t e2c0 = rt_fast_rd32(qe_va[2] + 0u), e2c1 = rt_fast_rd32(qe_va[2] + 4u);
                uint32_t e3c0 = rt_fast_rd32(qe_va[3] + 0u), e3c1 = rt_fast_rd32(qe_va[3] + 4u);

                uint32_t cv[4][4] = {
                    { qv[0],    mid_v[0], ctr_v,    mid_v[3] },
                    { mid_v[0], qv[1],    mid_v[1], ctr_v    },
                    { ctr_v,    mid_v[1], qv[2],    mid_v[2] },
                    { mid_v[3], ctr_v,    mid_v[2], qv[3]    }
                };
                uint32_t ce[4][4] = {
                    { e0c0,  ie[2], ie[0], e3c0  },
                    { e0c1,  e1c0,  ie[1], ie[2] },
                    { ie[1], e1c1,  e2c1,  ie[3] },
                    { ie[0], ie[3], e2c0,  e3c1  }
                };

                uint32_t nx = (uint32_t)rt_fast_rd16(qva + 0x00u);
                uint32_t ny = (uint32_t)rt_fast_rd16(qva + 0x02u);
                uint32_t half_sz = (uint32_t)(qsize >> 1);
                uint32_t child_lvl = (uint32_t)rt_fast_rd8(qva + 0x06u) - 1u;

                for (int q = 0; q < 4; q++) {
                    hle_5f9950_push_quad(c, call_sp, &tc,
                                         nx + (uint32_t)corner_xy[q][0] * half_sz,
                                         ny + (uint32_t)corner_xy[q][1] * half_sz,
                                         half_sz,
                                         cv[q][0], cv[q][1], cv[q][2], cv[q][3],
                                         ce[q][0], ce[q][1], ce[q][2], ce[q][3],
                                         child_lvl, (uint32_t)lw);
                }

                sp_cnt = rt_fast_rd32(0x07EFF068u);
                continue;
            }
        }

        /* Leaf quad: fix T-junctions if bit 3 set, mark bit 2, emit 2 triangles */
        for (int k = 0; k < 4; k++) {
            uint32_t eva = qe_va[k];
            uint8_t fl = rt_fast_rd8(eva + 0x13u);
            if (fl & 8u) {
                uint32_t csp = call_sp - 12u;
                rt_fast_wr32(csp + 0u, 0x005FABE0u);
                rt_fast_wr32(csp + 4u, qe[k]);
                rt_fast_wr32(csp + 8u, terr);
                c->r[4] = csp;
                hle_call_guest(c, 0x005F8600u);
                fl = rt_fast_rd8(eva + 0x13u);
            }
            fl |= (uint8_t)(edge_flag_tbl[(k - 2) & 3] | 4u);
            rt_fast_wr8(eva + 0x13u, fl);
        }

        hle_5f71e0_core(c, call_sp, &tc, qv[0], qv[1], qv[3]);
        hle_5f71e0_core(c, call_sp, &tc, qv[3], qv[1], qv[2]);

        sp_cnt = rt_fast_rd32(0x07EFF068u);
    }
    rt_fast_wr32(0x083403D0u, quad_visits);

    /* Accumulate vertex count + flush 6 terrain pass batches */
    rt_fast_wr32(0x083403F4u, rt_fast_rd32(0x083403F4u) + rt_fast_rd32(0x07EFF064u));
    for (uint32_t pass = 0u; pass < 6u; pass++) {
        uint32_t mgr = rt_fast_rd32(0x08314098u);
        int32_t cnt = (int32_t)rt_fast_rd32(mgr + 0x24u);
        for (int32_t i = cnt - 1; i >= 0; i--) {
            uint32_t arr = rt_fast_rd32(mgr + 0x30u);
            uint32_t item = rt_fast_rd32(arr + (uint32_t)i * 4u);
            if (rt_fast_rd32(item + 0x08u) == pass) {
                uint32_t csp = call_sp - 8u;
                rt_fast_wr32(csp + 0u, 0x005FAC77u);
                rt_fast_wr32(csp + 4u, item);
                c->r[4] = csp;
                hle_call_guest(c, 0x005F70D0u);
                mgr = rt_fast_rd32(0x08314098u);
            }
        }
    }

    hle_5f9950_com_unlock(c, call_sp, rt_fast_rd32(0x07EFF06Cu));
    hle_5f9950_com_unlock(c, call_sp, rt_fast_rd32(0x08340388u));

    {
        uint32_t dev = rt_fast_rd32(0x0834E07Cu);
        rt_fast_wr32(0x0073D284u, 0u);
        rt_fast_wr32(0x0073D2A4u, 0u);
        hle_5f9950_set_ss(c, call_sp, dev, 1u, 0u, 0u);
        dev = rt_fast_rd32(0x0834E07Cu);
        hle_5f9950_set_rs(c, call_sp, dev, 0x99u, 0u);
    }

    if (g_hle_5F9950_hits == 0u) {
        igi2_logf("HLE", "0x005F9950 native C terrain CLOD tessellator active! (v43-cached, verts=%u)",
                  (unsigned)rt_fast_rd32(0x07EFF064u));
    }
    g_hle_5F9950_hits++;

done_5f9950:
    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

__attribute__((used, noinline))
void igi2_hle_fn_005F9950(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005F9950u, NULL) : -1;
    hle_005F9950(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_005F9950(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005F9950u, NULL) : -1;
    hle_005F9950(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

/* v28: Native C HLE for 0x005921F0 (3D Model LOD/Transform/Submesh Dispatch — #5 8.6ms, 273 calls/f) */
static uint32_t g_hle_5921F0_hits = 0u;

/* v32: Native C HLE for 0x00591780 (3D Mesh Vertex Transform + Wind Sway + VB Pack) */
static uint32_t g_hle_591780_hits = 0u;

static inline void hle_591780_core(Ctx *c, uint32_t call_sp,
                                   uint32_t mat_info_va, uint32_t flush_flag, uint32_t pos_va,
                                   uint32_t mesh, uint32_t m, uint32_t mat_ctx,
                                   uint32_t mat_va, uint32_t scale_va, uint32_t rad_bits,
                                   uint32_t color) {
    if (flush_flag != 0u) {
        uint32_t csp = call_sp - 8u;
        rt_fast_wr32(csp + 0u, 0x005917A3u);
        rt_fast_wr32(csp + 4u, mat_ctx);
        c->r[0] = 0x0834DC08u;
        c->r[4] = csp;
        hle_call_guest(c, 0x005E62D0u);
        return;
    }

    uint32_t ebp = 0u;
    uint32_t has_wind = 0u;
    if (mat_info_va != 0u) {
        ebp = mat_info_va + m * 0x44u;
        has_wind = (rt_fast_rd32(ebp + 0x40u) != 0u) ? 1u : 0u;
    }

    uint32_t sub       = rt_fast_rd32(mesh + 0x18u) + (m << 5);
    uint32_t idx_base  = rt_fast_rd32(mesh + 0x14u);
    uint32_t idx_start = (uint32_t)rt_fast_rd16(sub + 0x10u);
    uint32_t num_idx   = (uint32_t)rt_fast_rd16(sub + 0x12u);
    uint32_t vtx_start = (uint32_t)rt_fast_rd16(sub + 0x14u);
    uint32_t num_vtx   = (uint32_t)rt_fast_rd16(sub + 0x16u);

    uint32_t scratch     = (call_sp - 16u) & ~7u;
    uint32_t out_vb_va   = scratch + 0u;
    uint32_t out_base_va = scratch + 4u;
    uint32_t csp         = scratch - 48u;

    rt_fast_wr32(csp +  0u, 0x0059181Au);
    rt_fast_wr32(csp +  4u, 1u);
    rt_fast_wr32(csp +  8u, 0u);
    rt_fast_wr32(csp + 12u, num_vtx);
    rt_fast_wr32(csp + 16u, 0u);
    rt_fast_wr32(csp + 20u, idx_base + idx_start * 2u);
    rt_fast_wr32(csp + 24u, vtx_start);
    rt_fast_wr32(csp + 28u, 0u);
    rt_fast_wr32(csp + 32u, mat_ctx);
    rt_fast_wr32(csp + 36u, out_vb_va);
    rt_fast_wr32(csp + 40u, out_base_va);
    rt_fast_wr32(csp + 44u, 0x0834DC08u);
    c->r[0] = num_idx;
    c->r[1] = 0x005911B0u;
    c->r[2] = num_vtx;
    c->r[4] = csp;
    hle_call_guest(c, 0x005E64E0u);

    uint32_t out_vb   = rt_fast_rd32(out_vb_va);
    uint32_t out_base = rt_fast_rd32(out_base_va);
    uint32_t dst_va   = out_vb + out_base * 24u;
    uint32_t src_va   = rt_fast_rd32(mesh + 0x10u) + (vtx_start << 5);

    if (num_vtx == 0u) return;

    float m00 = hle_rd_f32(mat_va +  0u), m01 = hle_rd_f32(mat_va +  4u), m02 = hle_rd_f32(mat_va +  8u);
    float m10 = hle_rd_f32(mat_va + 12u), m11 = hle_rd_f32(mat_va + 16u), m12 = hle_rd_f32(mat_va + 20u);
    float m20 = hle_rd_f32(mat_va + 24u), m21 = hle_rd_f32(mat_va + 28u), m22 = hle_rd_f32(mat_va + 32u);
    float tx  = hle_rd_f32(pos_va +  0u), ty  = hle_rd_f32(pos_va +  4u), tz  = hle_rd_f32(pos_va +  8u);

    if (has_wind != 0u && rt_fast_rd32(mat_ctx + 8u) == 0u) {
        uint32_t csp2 = scratch - 8u;
        rt_fast_wr32(csp2 + 0u, 0x00591867u);
        rt_fast_wr32(csp2 + 4u, rad_bits);
        c->r[0] = pos_va;
        c->r[4] = csp2;
        hle_call_guest(c, 0x005FCC70u);

        uint32_t tmp_va = rt_fast_rd32(0x07B73B64u);
        const uint8_t *sp0 = hle_try_page_ptr(src_va, num_vtx * 32u);
        uint8_t       *tp0 = hle_try_page_ptr(tmp_va, num_vtx * 12u);
        uint8_t       *dp0 = hle_try_page_ptr(dst_va, num_vtx * 24u);
        if (__builtin_expect(sp0 != NULL && tp0 != NULL, 1)) {
            const uint8_t *sp = sp0;
            uint8_t *tp = tp0;
            for (uint32_t i = 0u; i < num_vtx; i++, sp += 32u, tp += 12u) {
                float vx = hle_le_rdf32(sp + 0u), vy = hle_le_rdf32(sp + 4u), vz = hle_le_rdf32(sp + 8u);
                hle_le_wrf32(tp + 0u, m00 * vx + m01 * vy + m02 * vz + tx);
                hle_le_wrf32(tp + 4u, m10 * vx + m11 * vy + m12 * vz + ty);
                hle_le_wrf32(tp + 8u, m20 * vx + m21 * vy + m22 * vz + tz);
            }
        } else {
            for (uint32_t i = 0u; i < num_vtx; i++) {
                uint32_t s = src_va + i * 32u;
                uint32_t t = tmp_va + i * 12u;
                float vx = hle_rd_f32(s + 0u), vy = hle_rd_f32(s + 4u), vz = hle_rd_f32(s + 8u);
                hle_wr_f32(t + 0u, m00 * vx + m01 * vy + m02 * vz + tx);
                hle_wr_f32(t + 4u, m10 * vx + m11 * vy + m12 * vz + ty);
                hle_wr_f32(t + 8u, m20 * vx + m21 * vy + m22 * vz + tz);
            }
        }

        uint32_t wind_obj = rt_fast_rd32(0x08341360u);
        uint32_t wptr     = rt_fast_rd32(ebp + 0x40u);
        float sx = hle_rd_f32(scale_va + 0u);
        float sy = hle_rd_f32(scale_va + 4u);
        float w_base = hle_rd_f32(0x0834135Cu);
        float wx_dir = (wind_obj != 0u) ? hle_rd_f32(wind_obj + 0x1A4u) : 0.0f;
        float wy_dir = (wind_obj != 0u) ? hle_rd_f32(wind_obj + 0x1A8u) : 0.0f;

        if (wind_obj != 0u) {
            for (uint32_t b = 0u; b < 16u; b++) {
                int32_t cnt = (int32_t)rt_fast_rd32(ebp + b * 4u);
                if (cnt <= 0) continue;
                float w_mul = hle_rd_f32(wind_obj + 0x19Cu + b * 4u);
                float w_add = hle_rd_f32(0x08341368u + b * 4u);
                const uint8_t *wp = hle_try_page_ptr(wptr, (uint32_t)cnt * 16u);
                if (__builtin_expect(tp0 != NULL && wp != NULL, 1)) {
                    for (int32_t j = 0; j < cnt; j++, wp += 16u) {
                        uint32_t vi = hle_le_rd32(wp);
                        if (__builtin_expect(vi < num_vtx, 1)) {
                            uint8_t *tvp = tp0 + vi * 12u;
                            float px = hle_le_rdf32(tvp + 0u);
                            float py = hle_le_rdf32(tvp + 4u);
                            float f  = (py * wy_dir + px * wx_dir - w_base) * w_mul + w_add;
                            px += hle_le_rdf32(wp + 12u) * sx * (f * wx_dir);
                            py -= hle_le_rdf32(wp +  4u) * sy * (f * wy_dir);
                            hle_le_wrf32(tvp + 0u, px);
                            hle_le_wrf32(tvp + 4u, py);
                        }
                    }
                    wptr += (uint32_t)cnt * 16u;
                } else {
                    for (int32_t j = 0; j < cnt; j++) {
                        uint32_t vi = rt_fast_rd32(wptr);
                        uint32_t tv = tmp_va + vi * 12u;
                        float px = hle_rd_f32(tv + 0u);
                        float py = hle_rd_f32(tv + 4u);
                        float f  = (py * wy_dir + px * wx_dir - w_base) * w_mul + w_add;
                        px += hle_rd_f32(wptr + 12u) * sx * (f * wx_dir);
                        py -= hle_rd_f32(wptr +  4u) * sy * (f * wy_dir);
                        hle_wr_f32(tv + 0u, px);
                        hle_wr_f32(tv + 4u, py);
                        wptr += 16u;
                    }
                }
            }
        }

        if (__builtin_expect(sp0 != NULL && tp0 != NULL && dp0 != NULL, 1)) {
            const uint8_t *sp = sp0;
            const uint8_t *tp = tp0;
            uint8_t *dp = dp0;
            for (uint32_t i = 0u; i < num_vtx; i++, sp += 32u, tp += 12u, dp += 24u) {
                hle_le_wr32(dp +  0u, hle_le_rd32(tp +  0u));
                hle_le_wr32(dp +  4u, hle_le_rd32(tp +  4u));
                hle_le_wr32(dp +  8u, hle_le_rd32(tp +  8u));
                hle_le_wr32(dp + 12u, color);
                hle_le_wr32(dp + 16u, hle_le_rd32(sp + 24u));
                hle_le_wr32(dp + 20u, hle_le_rd32(sp + 28u));
            }
        } else {
            for (uint32_t i = 0u; i < num_vtx; i++) {
                uint32_t t = tmp_va + i * 12u;
                uint32_t s = src_va + i * 32u;
                uint32_t d = dst_va + i * 24u;
                rt_fast_wr32(d +  0u, rt_fast_rd32(t +  0u));
                rt_fast_wr32(d +  4u, rt_fast_rd32(t +  4u));
                rt_fast_wr32(d +  8u, rt_fast_rd32(t +  8u));
                rt_fast_wr32(d + 12u, color);
                rt_fast_wr32(d + 16u, rt_fast_rd32(s + 24u));
                rt_fast_wr32(d + 20u, rt_fast_rd32(s + 28u));
            }
        }
    } else {
        const uint8_t *sp0 = hle_try_page_ptr(src_va, num_vtx * 32u);
        uint8_t       *dp0 = hle_try_page_ptr(dst_va, num_vtx * 24u);
        if (__builtin_expect(sp0 != NULL && dp0 != NULL, 1)) {
            const uint8_t *sp = sp0;
            uint8_t *dp = dp0;
            for (uint32_t i = 0u; i < num_vtx; i++, sp += 32u, dp += 24u) {
                float vx = hle_le_rdf32(sp + 0u), vy = hle_le_rdf32(sp + 4u), vz = hle_le_rdf32(sp + 8u);
                hle_le_wrf32(dp +  0u, m00 * vx + m01 * vy + m02 * vz + tx);
                hle_le_wrf32(dp +  4u, m10 * vx + m11 * vy + m12 * vz + ty);
                hle_le_wrf32(dp +  8u, m20 * vx + m21 * vy + m22 * vz + tz);
                hle_le_wr32(dp + 12u, color);
                hle_le_wr32(dp + 16u, hle_le_rd32(sp + 24u));
                hle_le_wr32(dp + 20u, hle_le_rd32(sp + 28u));
            }
        } else {
            for (uint32_t i = 0u; i < num_vtx; i++) {
                uint32_t s = src_va + i * 32u;
                uint32_t d = dst_va + i * 24u;
                float vx = hle_rd_f32(s + 0u), vy = hle_rd_f32(s + 4u), vz = hle_rd_f32(s + 8u);
                hle_wr_f32(d +  0u, m00 * vx + m01 * vy + m02 * vz + tx);
                hle_wr_f32(d +  4u, m10 * vx + m11 * vy + m12 * vz + ty);
                hle_wr_f32(d +  8u, m20 * vx + m21 * vy + m22 * vz + tz);
                rt_fast_wr32(d + 12u, color);
                rt_fast_wr32(d + 16u, rt_fast_rd32(s + 24u));
                rt_fast_wr32(d + 20u, rt_fast_rd32(s + 28u));
            }
        }
    }
}

static void hle_00591780(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_ebx = c->r[3];
    uint32_t saved_ebp = c->r[5];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    hle_591780_core(c, orig_esp - 16u,
                    c->r[0], c->r[1], c->r[2],
                    rt_fast_rd32(orig_esp +  4u),
                    rt_fast_rd32(orig_esp +  8u),
                    rt_fast_rd32(orig_esp + 12u),
                    rt_fast_rd32(orig_esp + 16u),
                    rt_fast_rd32(orig_esp + 20u),
                    rt_fast_rd32(orig_esp + 24u),
                    rt_fast_rd32(orig_esp + 28u));

    if (g_hle_591780_hits == 0u)
        igi2_logf("HLE", "0x00591780 native C mesh vertex transform+wind active! (v32)");
    g_hle_591780_hits++;

    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

/* v32: Native C HLE for 0x005E6FE0 (Scene Object Portal Cull + Render Dispatch) */
static uint32_t g_hle_5E6FE0_hits = 0u;

/* v34: Native C HLE for 0x0059E0B0 (Frustum Cosine Cache Update + Sphere Cull Dispatch) */
static uint32_t g_hle_59E0B0_hits = 0u;

static inline uint32_t hle_0059E0B0_core(Ctx *c, uint32_t sp, uint32_t arg0, uint32_t arg1, uint32_t arg2) {
    uint32_t c0 = rt_fast_rd32(0x0834DBF4u);
    uint32_t a0 = rt_fast_rd32(0x0834DBDCu);
    uint32_t c1 = rt_fast_rd32(0x0834E05Cu);
    if (__builtin_expect(c0 != a0 || rt_fast_rd32(0x0834DBF0u) != c1, 0)) {
        rt_fast_wr32(0x0834DBF4u, a0);
        rt_fast_wr32(0x0834DBF0u, c1);
        float f78 = hle_rd_f32(0x084B9E78u);
        float f88 = hle_rd_f32(0x084B9E88u);
        float f7c = hle_rd_f32(0x084B9E7Cu);
        float f8c = hle_rd_f32(0x084B9E8Cu);
        float sum_x = f78 + f88;
        float sum_y = f7c + f8c;
        float sx = hle_rd_f32(0x08624F00u);
        float sy = hle_rd_f32(0x08624F04u);
        float v0 = ((hle_rd_f32(0x084B9E90u) - sum_x) / f88) * sx;
        float v1 = ((hle_rd_f32(0x084B9E98u) - sum_x) / f88) * sx;
        float v2 = ((hle_rd_f32(0x084B9E94u) - sum_y) / f8c) * sy;
        float v3 = ((hle_rd_f32(0x084B9E9Cu) - sum_y) / f8c) * sy;
        hle_wr_f32(0x085EA320u, v0);
        hle_wr_f32(0x085EA4BCu, v1);
        hle_wr_f32(0x085EA340u, v2);
        hle_wr_f32(0x085AA984u, v3);
        hle_wr_f32(0x085EA4A0u, cosf(atan2f(v0, 1.0f)));
        hle_wr_f32(0x085AA980u, cosf(atan2f(v1, 1.0f)));
        hle_wr_f32(0x085E5380u, cosf(atan2f(v2, 1.0f)));
        hle_wr_f32(0x085AA9E4u, cosf(atan2f(v3, 1.0f)));
    }
    uint32_t buf = (sp - 16u) & ~7u;
    rt_fast_wr32(buf +  0u, arg0);
    rt_fast_wr32(buf +  4u, arg1);
    rt_fast_wr32(buf +  8u, arg2);
    rt_fast_wr32(buf + 12u, 0u);
    uint32_t idx = rt_fast_rd32(0x07B77D50u);
    uint32_t fn  = rt_fast_rd32(0x084B9C24u + idx * 4u);
    uint32_t csp = buf - 8u;
    rt_fast_wr32(csp + 0u, 0x0059E1D5u);
    rt_fast_wr32(csp + 4u, buf);
    c->r[0] = buf;
    c->r[1] = idx;
    c->r[2] = arg2;
    c->r[4] = csp;
    hle_call_guest(c, fn);
    return rt_fast_rd32(buf + 12u);
}

static void hle_0059E0B0(Ctx *c) {
    uint32_t orig_esp = c->r[4];
    uint32_t arg0 = rt_fast_rd32(orig_esp +  4u);
    uint32_t arg1 = rt_fast_rd32(orig_esp +  8u);
    uint32_t arg2 = rt_fast_rd32(orig_esp + 12u);
    uint32_t res = hle_0059E0B0_core(c, orig_esp - 16u, arg0, arg1, arg2);
    if (g_hle_59E0B0_hits == 0u)
        igi2_logf("HLE", "0x0059E0B0 native C frustum cull helper active! (v34)");
    g_hle_59E0B0_hits++;
    c->r[0] = res;
    c->r[4] = orig_esp + 4u;
}

/* v33: Native C HLE for 0x005830D0 & 0x00580AA0 (Object Bounding-Sphere Camera Transform + Cull) */
static uint32_t g_hle_5830D0_hits = 0u;
static uint32_t g_hle_580AA0_hits = 0u;

static inline uint32_t hle_sphere_cull_core(Ctx *c, uint32_t sp, uint32_t obj, uint32_t out_va, int is_580aa0) {
    float wx = (float)(rt_fast_rdf64(obj + 0x28u) - rt_fast_rdf64(0x08624EE8u));
    float wy = (float)(rt_fast_rdf64(obj + 0x30u) - rt_fast_rdf64(0x08624EF0u));
    float wz = (float)(rt_fast_rdf64(obj + 0x38u) - rt_fast_rdf64(0x08624EF8u));

    uint32_t f74 = rt_fast_rd32(obj + 0x74u);
    float radius = 1.0f;
    if (f74 != 0u) {
        uint32_t mdl = rt_fast_rd32(rt_fast_rd32(rt_fast_rd32(f74) + 0x0Cu) + 0x0Cu);
        float bx = hle_rd_f32(mdl + 0x30u);
        float by = hle_rd_f32(mdl + 0x34u);
        float bz = hle_rd_f32(mdl + 0x38u);
        if (is_580aa0) {
            bx += hle_rd_f32(obj + 0x128u);
            by += hle_rd_f32(obj + 0x12Cu);
            bz += hle_rd_f32(obj + 0x130u);
        }
        float rx = hle_rd_f32(obj + 0x7Cu) * bx + hle_rd_f32(obj + 0x80u) * by + hle_rd_f32(obj + 0x84u) * bz;
        float ry = hle_rd_f32(obj + 0x88u) * bx + hle_rd_f32(obj + 0x8Cu) * by + hle_rd_f32(obj + 0x90u) * bz;
        float rz = hle_rd_f32(obj + 0x94u) * bx + hle_rd_f32(obj + 0x98u) * by + hle_rd_f32(obj + 0x9Cu) * bz;
        float sx = hle_rd_f32(obj + 0xF4u);
        float sy = hle_rd_f32(obj + 0xF8u);
        float sz = hle_rd_f32(obj + 0xFCu);
        if (!is_580aa0) {
            rx *= sx; ry *= sy; rz *= sz;
        }
        wx += rx; wy += ry; wz += rz;
        float max_s = (sx > sy) ? sx : sy;
        if (sz > max_s) max_s = sz;
        radius = max_s * hle_rd_f32(mdl + 0x3Cu);
    }

    float cx = hle_rd_f32(0x08624EC0u) * wx + hle_rd_f32(0x08624EC4u) * wy + hle_rd_f32(0x08624EC8u) * wz;
    float cy = hle_rd_f32(0x08624ECCu) * wx + hle_rd_f32(0x08624ED0u) * wy + hle_rd_f32(0x08624ED4u) * wz;
    float cz = hle_rd_f32(0x08624ED8u) * wx + hle_rd_f32(0x08624EDCu) * wy + hle_rd_f32(0x08624EE0u) * wz;

    /* v62: Fog-matched angular screen-size cull for distant small static props.
     * radius/dist < 0.072 works regardless of IGI 2 world units.
     * Guards: !is_580aa0 (never culls enemies/actors), f74 != 0, radius > 0. */
    if (!is_580aa0 && f74 != 0u && radius > 0.0f) {
        float dist2 = cx * cx + cy * cy + cz * cz;
        int do_cull = (dist2 > 0.0001f && (radius * radius) < (dist2 * 0.005184f));
        static uint32_t s_cull_log = 0u;
        if (__builtin_expect(s_cull_log < 8u && dist2 > 0.0001f, 0)) {
            s_cull_log++;
            igi2_logf("CULL", "#%u %s r=%.2f d=%.2f ratio=%.4f",
                      (unsigned)s_cull_log, do_cull ? "SKIP" : "KEEP",
                      (double)radius, (double)sqrtf(dist2), (double)(radius / sqrtf(dist2)));
        }
        if (do_cull) {
            if (out_va) rt_fast_wr32(out_va, 1u);
            return 1u;
        }
    }

    uint32_t scratch = (sp - 16u) & ~7u;
    hle_wr_f32(scratch + 0u, cx);
    hle_wr_f32(scratch + 4u, cy);
    hle_wr_f32(scratch + 8u, cz);

    return hle_0059E0B0_core(c, scratch - 8u, scratch, hle_f32_to_u32(radius), out_va);
}

static void hle_005830D0(Ctx *c) {
    uint32_t orig_esp = c->r[4];
    uint32_t res = hle_sphere_cull_core(c, orig_esp - 16u, c->r[1], rt_fast_rd32(orig_esp + 4u), 0);
    if (g_hle_5830D0_hits == 0u)
        igi2_logf("HLE", "0x005830D0 native C sphere frustum cull active! (v33)");
    g_hle_5830D0_hits++;
    c->r[0] = res;
    c->r[4] = orig_esp + 4u;
}

static void hle_00580AA0(Ctx *c) {
    uint32_t orig_esp = c->r[4];
    uint32_t res = hle_sphere_cull_core(c, orig_esp - 16u, c->r[1], rt_fast_rd32(orig_esp + 4u), 1);
    if (g_hle_580AA0_hits == 0u)
        igi2_logf("HLE", "0x00580AA0 native C actor sphere cull active! (v33)");
    g_hle_580AA0_hits++;
    c->r[0] = res;
    c->r[4] = orig_esp + 4u;
}

/* v33: Native C HLE for 0x00509850 (Character/Actor Portal Cull + Lighting + Render Dispatch) */
static uint32_t g_hle_509850_hits = 0u;

static inline float hle_clamp01(float v) {
    if (v <= 0.0f) return 0.0f;
    if (v >= 1.0f) return 1.0f;
    return v;
}

static void hle_00509850(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_ebx = c->r[3];
    uint32_t saved_ebp = c->r[5];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    uint32_t obj     = rt_fast_rd32(orig_esp + 4u);
    uint32_t obj_538 = rt_fast_rd32(obj + 0x538u);
    uint32_t g_e218  = rt_fast_rd32(0x0834E218u);
    uint32_t f78     = rt_fast_rd32(g_e218 + 0x78u);
    uint32_t cam_obj = (f78 != 0u) ? rt_fast_rd32(f78 + 8u) : 0u;
    uint32_t g_dcfc_58 = rt_fast_rd32(rt_fast_rd32(0x0834DCFCu) + 0x58u);

    uint32_t p0 = rt_fast_rd32(0x084B9E90u);
    uint32_t p1 = rt_fast_rd32(0x084B9E94u);
    uint32_t p2 = rt_fast_rd32(0x084B9E98u);
    uint32_t p3 = rt_fast_rd32(0x084B9E9Cu);

    uint32_t light_obj = rt_fast_rd32(0x07BDC254u);
    uint32_t scratch   = (orig_esp - 0x90u) & ~7u;
    uint32_t out_va    = scratch + 0x00u;
    uint32_t one_va    = scratch + 0x04u;
    uint32_t rgb_va    = scratch + 0x10u; /* 12 bytes */
    uint32_t vec_va    = scratch + 0x20u; /* 12 bytes */
    uint32_t bkp_va    = scratch + 0x30u; /* 40 bytes */
    uint32_t call_sp   = scratch - 0x10u;

    rt_fast_wr32(out_va, 0u);
    uint32_t culled  = 1u;
    uint32_t flag_2c = 0u;

    if (rt_fast_rd32(0x0834E21Cu) == 1u) {
        uint32_t df04 = rt_fast_rd32(0x0834DF04u);
        if (df04 != 0u) {
            uint32_t csp = call_sp - 4u;
            rt_fast_wr32(csp, 0x005098E8u);
            c->r[7] = df04;
            c->r[4] = csp;
            hle_call_guest(c, 0x00420C80u);
            uint32_t r1 = c->r[0];

            rt_fast_wr32(csp, 0x005098F1u);
            c->r[7] = obj;
            c->r[4] = csp;
            hle_call_guest(c, 0x00420C80u);
            uint32_t r2 = c->r[0];

            if (r2 != r1 && rt_fast_rd32(r1 + 0x274u) != 0u &&
                rt_fast_rd32(r1 + 0x2Cu) == rt_fast_rd32(r2 + 0x28u)) {
                goto done_509850;
            }
        }
    }

    {
        uint32_t cam_70 = rt_fast_rd32(cam_obj + 0x70u);
        int is_fp_self = (cam_70 == 0u) ||
            (rt_fast_rd32(g_dcfc_58 + 0x58u) == cam_obj &&
             rt_fast_rd32(cam_70 + 8u) == obj &&
             rt_fast_rd32(cam_obj + 0xF0u) == 1u);

        if (is_fp_self) {
            if (obj_538 == 0u ||
                rt_fast_rd8(obj_538 + 0x190u) == 0u ||
                rt_fast_rd8(obj_538 + 0x191u) == 0u) {
                goto done_509850;
            }
        } else {
            uint32_t dc58 = rt_fast_rd32(0x0834DC58u);
            int do_simple = 0;
            if (dc58 == 0u && hle_rd_f32(0x07AE9C6Cu) <= 0.0f) {
                do_simple = 1;
            }
            if (!do_simple) {
                uint32_t f7a0 = rt_fast_rd32(obj + 0x7A0u);
                if (f7a0 == 0u || rt_fast_rd32(f7a0 + 0x7168u) != 0u) {
                    if (rt_fast_rd16(obj + 0x24u) != rt_fast_rd16(0x006B97E0u))
                        do_simple = 1;
                }
            }
            if (!do_simple && (rt_fast_rd32(obj + 0x11Cu) == 0u || rt_fast_rd32(0x0834DDA0u) != 0u)) {
                do_simple = 1;
            }

            if (do_simple) {
                culled = hle_sphere_cull_core(c, call_sp, obj, out_va, 1);
            } else {
                uint32_t zone = rt_fast_rd32(obj + 0xBA0u);
                if (zone != 0u) {
                    if (rt_fast_rd32(zone + 0x188u) == 0u) goto done_509850;
                    uint32_t plist = rt_fast_rd32(zone + 0x144u);
                    int32_t pcnt = (int32_t)rt_fast_rd32(plist + 0x24u);
                    for (int32_t i = 0; i < pcnt; i++) {
                        uint32_t parr = rt_fast_rd32(plist + 0x30u);
                        uint32_t pent = rt_fast_rd32(parr + (uint32_t)i * 4u);
                        rt_fast_wr32(0x084B9E90u, rt_fast_rd32(pent +  0u));
                        rt_fast_wr32(0x084B9E94u, rt_fast_rd32(pent +  4u));
                        rt_fast_wr32(0x084B9E98u, rt_fast_rd32(pent +  8u));
                        rt_fast_wr32(0x084B9E9Cu, rt_fast_rd32(pent + 12u));
                        rt_fast_wr32(0x0834E05Cu, rt_fast_rd32(0x0834E05Cu) + 1u);
                        culled &= hle_sphere_cull_core(c, call_sp, obj, out_va, 1);
                        plist = rt_fast_rd32(zone + 0x144u);
                        pcnt = (int32_t)rt_fast_rd32(plist + 0x24u);
                    }
                    rt_fast_wr32(0x084B9E90u, p0);
                    rt_fast_wr32(0x084B9E94u, p1);
                    rt_fast_wr32(0x084B9E98u, p2);
                    rt_fast_wr32(0x084B9E9Cu, p3);
                    rt_fast_wr32(0x0834E05Cu, rt_fast_rd32(0x0834E05Cu) + 1u);
                } else {
                    uint32_t plist = rt_fast_rd32(0x07BDB9F8u);
                    if (plist != 0u) {
                        int32_t pcnt = (int32_t)rt_fast_rd32(plist + 0x24u);
                        for (int32_t i = 0; i < pcnt; i++) {
                            uint32_t parr = rt_fast_rd32(plist + 0x30u);
                            uint32_t pent = rt_fast_rd32(parr + (uint32_t)i * 4u);
                            rt_fast_wr32(0x084B9E90u, rt_fast_rd32(pent +  0u));
                            rt_fast_wr32(0x084B9E94u, rt_fast_rd32(pent +  4u));
                            rt_fast_wr32(0x084B9E98u, rt_fast_rd32(pent +  8u));
                            rt_fast_wr32(0x084B9E9Cu, rt_fast_rd32(pent + 12u));
                            rt_fast_wr32(0x0834E05Cu, rt_fast_rd32(0x0834E05Cu) + 1u);
                            culled &= hle_sphere_cull_core(c, call_sp, obj, out_va, 1);
                            pcnt = (int32_t)rt_fast_rd32(plist + 0x24u);
                        }
                        rt_fast_wr32(0x084B9E90u, p0);
                        rt_fast_wr32(0x084B9E94u, p1);
                        rt_fast_wr32(0x084B9E98u, p2);
                        rt_fast_wr32(0x084B9E9Cu, p3);
                        rt_fast_wr32(0x0834E05Cu, rt_fast_rd32(0x0834E05Cu) + 1u);
                    } else {
                        if (dc58 != 0u) goto done_509850;
                        culled = hle_sphere_cull_core(c, call_sp, obj, out_va, 1);
                    }
                }
            }
            if (culled != 0u) goto done_509850;
        }
    }

    rt_fast_wr32(obj + 0x750u, rt_fast_rd32(rt_fast_rd32(0x0834E234u) + 0x44u));

    if (light_obj != 0u) {
        float r = hle_rd_f32(0x085EA3ACu);
        float g = hle_rd_f32(0x085EA3B0u);
        float b = hle_rd_f32(0x085EA3B4u);
        float amb_avg = (b + g + r) * hle_rd_f32(0x006A6C6Cu);
        float dir_avg = (hle_rd_f32(light_obj + 0x10u) + hle_rd_f32(light_obj + 0x14u) + hle_rd_f32(light_obj + 0x0Cu))
                        * hle_rd_f32(0x006A732Cu);
        float target_l = hle_rd_f32(obj + 0x7C8u);
        float scale = 0.0f;
        if (dir_avg > 0.0f) {
            float t = (target_l - amb_avg) / dir_avg;
            if (t > 0.0f) scale = (t < 1.0f) ? t : 1.0f;
        }
        float diff = target_l - dir_avg * scale - amb_avg;
        if (diff > 0.0f) {
            r = hle_clamp01(r + diff);
            g = hle_clamp01(g + diff);
            b = hle_clamp01(b + diff);
        }
        for (uint32_t i = 0u; i < 10u; i++)
            rt_fast_wr32(bkp_va + i * 4u, rt_fast_rd32(light_obj + i * 4u));
        hle_wr_f32(light_obj + 0x0Cu, hle_rd_f32(light_obj + 0x0Cu) * scale);
        hle_wr_f32(light_obj + 0x10u, hle_rd_f32(light_obj + 0x10u) * scale);
        hle_wr_f32(light_obj + 0x14u, hle_rd_f32(light_obj + 0x14u) * scale);

        uint32_t csp = call_sp - 8u;
        rt_fast_wr32(csp, 0x00509D16u);
        c->r[6] = light_obj;
        c->r[4] = csp;
        hle_call_guest(c, 0x005D9A60u);

        hle_wr_f32(rgb_va + 0u, r);
        hle_wr_f32(rgb_va + 4u, g);
        hle_wr_f32(rgb_va + 8u, b);
        rt_fast_wr32(csp + 0u, 0x00509D20u);
        rt_fast_wr32(csp + 4u, rgb_va);
        c->r[4] = csp;
        hle_call_guest(c, 0x005D9AC0u);
    }

    if (hle_rd_f32(obj + 0x7FCu) != 0.0f) {
        rt_fast_wr32(vec_va + 0u, rt_fast_rd32(obj + 0x80u));
        rt_fast_wr32(vec_va + 4u, rt_fast_rd32(obj + 0x8Cu));
        rt_fast_wr32(vec_va + 8u, rt_fast_rd32(obj + 0x98u));
        uint32_t csp = call_sp - 12u;
        rt_fast_wr32(csp + 0u, 0x00509D6Du);
        rt_fast_wr32(csp + 4u, 0u);
        rt_fast_wr32(csp + 8u, 1u);
        c->r[0] = obj + 0x7FCu;
        c->r[2] = vec_va;
        c->r[4] = csp;
        hle_call_guest(c, 0x005D99A0u);
        flag_2c = c->r[0];
    }

    {
        uint32_t cam_70 = rt_fast_rd32(cam_obj + 0x70u);
        rt_fast_wr32(one_va, 1u);
        int is_fp_self = (cam_70 == 0u) ||
            (rt_fast_rd32(g_dcfc_58 + 0x58u) == cam_obj &&
             rt_fast_rd32(cam_70 + 8u) == obj &&
             rt_fast_rd32(cam_obj + 0xF0u) == 1u);
        if (!is_fp_self) {
            uint32_t idx = (uint32_t)rt_fast_rd16(0x006B0A08u);
            uint32_t fn  = rt_fast_rd32(0x083995ACu + idx * 4u);
            if (fn != 0u) {
                uint32_t csp = call_sp - 12u;
                rt_fast_wr32(csp + 0u, 0x00509DB2u);
                rt_fast_wr32(csp + 4u, obj);
                rt_fast_wr32(csp + 8u, one_va);
                c->r[4] = csp;
                hle_call_guest(c, fn);
            }
        } else if (obj_538 != 0u &&
                   rt_fast_rd8(obj_538 + 0x190u) != 0u &&
                   rt_fast_rd8(obj_538 + 0x191u) != 0u) {
            uint32_t idx = (uint32_t)rt_fast_rd16(0x00752EB0u);
            uint32_t fn  = rt_fast_rd32(0x083995ACu + idx * 4u);
            if (fn != 0u) {
                uint32_t csp = call_sp - 12u;
                rt_fast_wr32(csp + 0u, 0x00509DE4u);
                rt_fast_wr32(csp + 4u, obj_538);
                rt_fast_wr32(csp + 8u, one_va);
                c->r[4] = csp;
                hle_call_guest(c, fn);
            }
        }
    }

    if (light_obj != 0u) {
        for (uint32_t i = 0u; i < 10u; i++)
            rt_fast_wr32(light_obj + i * 4u, rt_fast_rd32(bkp_va + i * 4u));
        uint32_t csp = call_sp - 8u;
        rt_fast_wr32(csp, 0x00509E03u);
        c->r[6] = light_obj;
        c->r[4] = csp;
        hle_call_guest(c, 0x005D9A60u);

        rt_fast_wr32(rgb_va + 0u, rt_fast_rd32(0x085EA3ACu));
        rt_fast_wr32(rgb_va + 4u, rt_fast_rd32(0x085EA3B0u));
        rt_fast_wr32(rgb_va + 8u, rt_fast_rd32(0x085EA3B4u));
        rt_fast_wr32(csp + 0u, 0x00509E2Au);
        rt_fast_wr32(csp + 4u, rgb_va);
        c->r[4] = csp;
        hle_call_guest(c, 0x005D9AC0u);
    }

    if (flag_2c != 0u) {
        uint32_t csp = call_sp - 4u;
        rt_fast_wr32(csp, 0x00509E3Au);
        c->r[6] = flag_2c;
        c->r[4] = csp;
        hle_call_guest(c, 0x005D9B10u);
    }

done_509850:
    if (g_hle_509850_hits == 0u)
        igi2_logf("HLE", "0x00509850 native C actor cull+lighting+dispatch active! (v33)");
    g_hle_509850_hits++;

    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

/* v34: Native C HLE for 0x00468D90 (AI/Actor Per-Frame Update, 9.2ms self) */
static uint32_t g_hle_468D90_hits = 0u;

static void hle_00468D90(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_ebx = c->r[3];
    uint32_t saved_ebp = c->r[5];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    uint32_t ebp      = rt_fast_rd32(orig_esp + 4u);
    uint32_t esi_orig = rt_fast_rd32(ebp + 0x20u);
    uint32_t v538     = rt_fast_rd32(esi_orig + 0x538u);
    uint32_t v20      = rt_fast_rd32(esi_orig + 0x20u);

    uint32_t frame     = (orig_esp - 0x90u) & ~7u;
    uint32_t var_84_va = frame + 0x00u;
    uint32_t var_14_va = frame + 0x08u;
    uint32_t var_28_va = frame + 0x10u; /* 0x10..0x3F (48 bytes) */
    uint32_t call_sp   = frame - 0x20u;

    rt_fast_wr32(var_84_va, esi_orig);

    /* 0x468DB8: call 0x467890 (eax=ebp) */
    c->r[0] = ebp;
    c->r[5] = ebp;
    c->r[6] = esi_orig;
    rt_fast_wr32(call_sp + 0u, 0x00468DBDu);
    c->r[4] = call_sp;
    hle_call_guest(c, 0x00467890u);

    /* 0x468DBF: call 0x460290 (edi=ebp) */
    c->r[7] = ebp;
    rt_fast_wr32(call_sp + 0u, 0x00468DC4u);
    c->r[4] = call_sp;
    hle_call_guest(c, 0x00460290u);

    /* 0x468DC4: [esi->0x560 + 0x44] = (int32)nearbyint(f32[ebp+0x7480] * i32[0x6B144C]) */
    {
        double prod = (double)hle_rd_f32(ebp + 0x7480u) * (double)(int32_t)rt_fast_rd32(0x006B144Cu);
        int64_t iv  = (int64_t)nearbyint(prod);
        uint32_t p560 = rt_fast_rd32(esi_orig + 0x560u);
        rt_fast_wr32(p560 + 0x44u, (uint32_t)(int32_t)iv);
    }

    /* 0x468DE3..0x468E27: decrement 4 counters if non-zero */
    {
        uint32_t v;
        v = rt_fast_rd32(ebp + 0x114Cu); if (v != 0u) rt_fast_wr32(ebp + 0x114Cu, v - 1u);
        v = rt_fast_rd32(ebp + 0x750Cu); if (v != 0u) rt_fast_wr32(ebp + 0x750Cu, v - 1u);
        v = rt_fast_rd32(ebp + 0x1154u); if (v != 0u) rt_fast_wr32(ebp + 0x1154u, v - 1u);
        v = rt_fast_rd32(ebp + 0x0F88u); if (v != 0u) rt_fast_wr32(ebp + 0x0F88u, v - 1u);
    }

    /* 0x468E27: call 0x46A870(ebp, 1) */
    rt_fast_wr32(call_sp + 0u, 0x00468E2Fu);
    rt_fast_wr32(call_sp + 4u, ebp);
    rt_fast_wr32(call_sp + 8u, 1u);
    c->r[4] = call_sp;
    hle_call_guest(c, 0x0046A870u);

    rt_fast_wr8(ebp + 0x1162u, (c->r[0] != 0u) ? 1u : 0u);
    rt_fast_wr32(ebp + 0x115Cu, rt_fast_rd32(ebp + 0x115Cu) + 1u);
    rt_fast_wr32(ebp + 0x11CCu, 0u);

    /* 0x468E52: call 0x460220 (esi=ebp) */
    c->r[6] = ebp;
    rt_fast_wr32(call_sp + 0u, 0x00468E57u);
    c->r[4] = call_sp;
    hle_call_guest(c, 0x00460220u);

    /* 0x468E57..0x468ED7: bit-2 flag update + linked list scan + 0x5AD4C0/0x5AD660 */
    {
        uint32_t flags = rt_fast_rd32(ebp + 0x0F8Cu) & ~4u;
        uint32_t p20   = rt_fast_rd32(ebp + 0x20u);
        uint32_t p2020 = rt_fast_rd32(p20 + 0x20u);
        if ((int32_t)rt_fast_rd32(p2020 + 0x21C8u) > 0) flags |= 4u;
        rt_fast_wr32(ebp + 0x0F8Cu, flags);

        int do_5ad4c0 = 0;
        if (flags & 4u) {
            do_5ad4c0 = 1;
        } else {
            uint32_t node = rt_fast_rd32(ebp + 0x22CCu);
            int found = 0;
            if (node != 0u && rt_fast_rd32(node) != 0u) {
                while (node != 0u) {
                    if (rt_fast_rd8(node + 0x39u) != 0u) {
                        found = 1;
                        break;
                    }
                    node = rt_fast_rd32(node);
                    if (rt_fast_rd32(node) == 0u) break;
                }
            }
            if (found) {
                rt_fast_wr32(call_sp + 0u, 0x00468EB6u);
                rt_fast_wr32(call_sp + 4u, ebp);
                c->r[4] = call_sp;
                hle_call_guest(c, 0x0046D9F0u);
                if (c->r[0] != 0u) do_5ad4c0 = 1;
            }
        }
        if (do_5ad4c0) {
            c->r[1] = ebp;
            rt_fast_wr32(call_sp + 0u, 0x00468ECDu);
            c->r[4] = call_sp;
            hle_call_guest(c, 0x005AD4C0u);
            rt_fast_wr32(ebp + 0x11E8u, 0x3F800000u);
        } else {
            c->r[1] = ebp;
            rt_fast_wr32(call_sp + 0u, 0x00468EC4u);
            c->r[4] = call_sp;
            hle_call_guest(c, 0x005AD660u);
        }
    }

    /* 0x468ED7..0x468F58: copy transforms from 0x4F7B30 or v538+0x200/0x218 */
    if (rt_fast_rd8(v538 + 0x1FEu) == 0u) {
        c->r[0] = esi_orig;
        c->r[2] = ebp + 0x48u;
        c->r[6] = 0u;
        rt_fast_wr32(call_sp + 0u, 0x00468EF6u);
        c->r[4] = call_sp;
        hle_call_guest(c, 0x004F7B30u);
        uint32_t ret_eax = c->r[0];
        uint32_t src_blk = ret_eax + 0x7Cu;
        hle_copy_dwords(ebp + 0x78u, src_blk, 10u);

        c->r[0] = ret_eax;
        c->r[2] = ebp + 0x60u;
        c->r[6] = 0u;
        rt_fast_wr32(call_sp + 0u, 0x00468F0Fu);
        c->r[4] = call_sp;
        hle_call_guest(c, 0x004F7B30u);

        hle_copy_dwords(ebp + 0xA0u, src_blk, 10u);
    } else {
        hle_copy_dwords(ebp + 0x48u, v538 + 0x200u, 6u);
        hle_copy_dwords(ebp + 0x78u, v538 + 0x218u, 10u);
        hle_copy_dwords(ebp + 0x60u, v538 + 0x200u, 6u);
        hle_copy_dwords(ebp + 0xA0u, v538 + 0x218u, 10u);
    }

    /* 0x468F47..0x468F66: early exit if [ebp+0x7370]==0 or [ebp+0x71C8]==0 */
    if (rt_fast_rd32(ebp + 0x7370u) == 0u || rt_fast_rd32(ebp + 0x71C8u) == 0u) {
        goto done_468d90;
    }

    /* 0x468F6C..0x469070: init-once vs per-frame branch */
    if (rt_fast_rd8(ebp + 0x1167u) == 0u) {
        rt_fast_wr32(var_14_va, ebp + 0x1174u);
        uint16_t ax = rt_fast_rd16(0x006B7C60u);
        if (ax == 0x0200u) {
            rt_fast_wr32(call_sp + 0u, 0x00468F9Bu);
            rt_fast_wr32(call_sp + 4u, 0u);
            rt_fast_wr32(call_sp + 8u, 0x0068E6E4u);
            c->r[4] = call_sp;
            hle_call_guest(c, 0x0040AC80u);
            ax = (uint16_t)(c->r[0] & 0xFFFFu);
            rt_fast_wr16(0x006B7C60u, ax);
        }
        uint32_t obj = rt_fast_rd32(ebp + 0x20u);
        uint32_t idx = (uint32_t)rt_fast_rd16(obj + 0x24u) + (uint32_t)((int32_t)(int16_t)ax * 0x1FF);
        uint32_t fn  = rt_fast_rd32(0x08396DC0u + idx * 4u);
        if (fn != 0u) {
            rt_fast_wr32(call_sp + 0u, 0x00468FC9u);
            rt_fast_wr32(call_sp + 4u, obj);
            rt_fast_wr32(call_sp + 8u, var_14_va);
            c->r[4] = call_sp;
            hle_call_guest(c, fn);
        }
        c->r[7] = ebp;
        rt_fast_wr32(call_sp + 0u, 0x00468FD3u);
        c->r[4] = call_sp;
        hle_call_guest(c, 0x00460750u);

        rt_fast_wr8(ebp + 0x1167u, 1u);
        rt_fast_wr32(var_28_va + 0u, 0u);
        rt_fast_wr32(var_28_va + 4u, 0u);
        rt_fast_wr32(var_28_va + 8u, 0u);

        c->r[1] = ebp + 0x0D48u;
        c->r[0] = var_28_va;
        rt_fast_wr32(call_sp + 0u, 0x00468FF5u);
        c->r[4] = call_sp;
        hle_call_guest(c, 0x0044C570u);

        c->r[1] = 0u;
        c->r[0] = ebp;
        rt_fast_wr32(call_sp + 0u, 0x00469000u);
        rt_fast_wr32(call_sp + 4u, 0xFFFFFFFFu);
        c->r[4] = call_sp;
        hle_call_guest(c, 0x00466B50u);

        c->r[0] = var_28_va;
        rt_fast_wr32(call_sp + 0u, 0x0046900Cu);
        c->r[4] = call_sp;
        hle_call_guest(c, 0x0044C650u);
    } else {
        c->r[6] = ebp;
        rt_fast_wr32(call_sp + 0u, 0x00469015u);
        c->r[4] = call_sp;
        hle_call_guest(c, 0x00467B10u);

        uint32_t p1290 = rt_fast_rd32(ebp + 0x1290u);
        if (rt_fast_rd32(p1290) == 0u) {
            c->r[1] = v20;
            rt_fast_wr32(call_sp + 0u, 0x00469028u);
            c->r[4] = call_sp;
            hle_call_guest(c, 0x004A62F0u);
            uint32_t r4a = c->r[0];

            rt_fast_wr32(var_28_va + 0x00u, (r4a == 0u) ? 4u : 0x1Eu);
            rt_fast_wr32(var_28_va + 0x04u, 0xFFFFFFFFu);
            rt_fast_wr32(var_28_va + 0x08u, 0u);
            rt_fast_wr32(var_28_va + 0x0Cu, 0u);
            rt_fast_wr32(var_28_va + 0x10u, 0u);
            rt_fast_wr32(var_28_va + 0x20u, 0u);
            rt_fast_wr32(var_28_va + 0x24u, 0u);

            rt_fast_wr32(call_sp + 0u, 0x0046906Du);
            rt_fast_wr32(call_sp + 4u, var_28_va);
            c->r[4] = call_sp;
            hle_call_guest(c, 0x0046A390u);
        }
    }

    /* 0x469070: call 0x466C20 (edi=ebp), then call 0x466DB0 (preserving eax & edi) */
    c->r[7] = ebp;
    rt_fast_wr32(call_sp + 0u, 0x00469077u);
    c->r[4] = call_sp;
    hle_call_guest(c, 0x00466C20u);

    c->r[7] = ebp;
    rt_fast_wr32(call_sp + 0u, 0x0046907Cu);
    c->r[4] = call_sp;
    hle_call_guest(c, 0x00466DB0u);

    /* 0x46907C: call 0x467D30(ebp, &var_84) */
    rt_fast_wr32(call_sp + 0u, 0x0046908Au);
    rt_fast_wr32(call_sp + 4u, ebp);
    rt_fast_wr32(call_sp + 8u, var_84_va);
    c->r[4] = call_sp;
    hle_call_guest(c, 0x00467D30u);

    rt_fast_wr8(ebp + 0x1164u, 0u);
    {
        uint32_t a8c = rt_fast_rd32(var_84_va);
        if (rt_fast_rd8(a8c + 0x49Du) != 0u) {
            uint32_t edi_buf = ebp + 0x1174u;
            rt_fast_wr32(var_14_va, edi_buf);
            uint16_t ax = rt_fast_rd16(0x006B7C60u);
            if (ax == 0x0200u) {
                rt_fast_wr32(call_sp + 0u, 0x004690C6u);
                rt_fast_wr32(call_sp + 4u, 0u);
                rt_fast_wr32(call_sp + 8u, 0x0068E6E4u);
                c->r[4] = call_sp;
                hle_call_guest(c, 0x0040AC80u);
                ax = (uint16_t)(c->r[0] & 0xFFFFu);
                rt_fast_wr16(0x006B7C60u, ax);
            }
            uint32_t obj = rt_fast_rd32(ebp + 0x20u);
            uint32_t idx = (uint32_t)rt_fast_rd16(obj + 0x24u) + (uint32_t)((int32_t)(int16_t)ax * 0x1FF);
            uint32_t fn  = rt_fast_rd32(0x08396DC0u + idx * 4u);
            if (fn != 0u) {
                rt_fast_wr32(call_sp + 0u, 0x004690F4u);
                rt_fast_wr32(call_sp + 4u, obj);
                rt_fast_wr32(call_sp + 8u, var_14_va);
                c->r[4] = call_sp;
                hle_call_guest(c, fn);
            }
            for (uint32_t i = 0u; i < 0x3Fu; i++) {
                rt_fast_wr32(edi_buf + i * 4u, 0u);
            }
        }
    }

done_468d90:
    if (g_hle_468D90_hits == 0u)
        igi2_logf("HLE", "0x00468D90 native C actor/AI update active! (v34)");
    g_hle_468D90_hits++;
    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

/* v35: Native C HLE for 0x004E0A60 (#6, 3.3ms self / 4.8ms incl) */
static uint32_t g_hle_4E0A60_hits = 0u;
static void hle_004E0A60(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_ebx = c->r[3];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    uint32_t arg0 = rt_fast_rd32(orig_esp + 4u);
    uint32_t arg1 = rt_fast_rd32(orig_esp + 8u);
    uint32_t edx  = rt_fast_rd32(arg0 + 0x20u);

    uint32_t eax = rt_fast_rd32(0x0834E218u);
    eax = rt_fast_rd32(eax + 0x78u);
    if (eax != 0u) eax = rt_fast_rd32(eax + 0x8u);

    uint32_t ecx = rt_fast_rd32(eax + 0x70u);
    if (ecx != 0u) {
        if (rt_fast_rd8(edx + 0x540u) == 0u &&
            rt_fast_rd32(0x0834DD9Cu) == 0u &&
            rt_fast_rd32(arg0 + 0x298u) == 0u) {
            uint32_t t = rt_fast_rd32(rt_fast_rd32(0x0834DCFCu) + 0x58u);
            if (rt_fast_rd32(t + 0x58u) == eax &&
                rt_fast_rd32(ecx + 0x8u) == edx &&
                rt_fast_rd32(eax + 0xF0u) == 1u) {
                uint32_t idx1 = (uint32_t)rt_fast_rd16(0x006B0A08u);
                uint32_t fn1  = rt_fast_rd32(0x083995ACu + idx1 * 4u);
                uint32_t sp   = (orig_esp - 0x20u) & ~7u;
                rt_fast_wr32(sp + 0u, 0x004E0AD6u);
                rt_fast_wr32(sp + 4u, arg0);
                rt_fast_wr32(sp + 8u, arg1);
                c->r[4] = sp;
                hle_call_guest(c, fn1);

                int32_t d = (int32_t)(int16_t)rt_fast_rd16(0x006B0914u);
                uint32_t obj = rt_fast_rd32(arg0 + 0x29Cu);
                uint32_t slot = (uint32_t)(d * 0x1FF + (int32_t)(uint32_t)rt_fast_rd16(obj + 0x24u));
                uint32_t fn2 = rt_fast_rd32(0x08396DC0u + slot * 4u);
                if (fn2 != 0u) {
                    if (g_hle_4E0A60_hits == 0u)
                        igi2_logf("HLE", "0x004E0A60 native C handler active! (v35)");
                    g_hle_4E0A60_hits++;
                    /* Tail call fn2(obj, 0) preserving caller's return address */
                    rt_fast_wr32(orig_esp + 4u, obj);
                    rt_fast_wr32(orig_esp + 8u, 0u);
                    c->r[0] = obj;
                    c->r[1] = fn2;
                    c->r[3] = saved_ebx;
                    c->r[6] = saved_esi;
                    c->r[7] = saved_edi;
                    c->r[4] = orig_esp;
                    hle_call_guest(c, fn2);
                    return;
                }
            }
        }
    }

    if (g_hle_4E0A60_hits == 0u)
        igi2_logf("HLE", "0x004E0A60 native C handler active! (v35)");
    g_hle_4E0A60_hits++;
    c->r[3] = saved_ebx;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

/* v35: Native C HLE for 0x005351B0 (#9, 2.8ms self / 6.4ms incl) */
static uint32_t g_hle_5351B0_hits = 0u;
static void hle_005351B0(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_ebx = c->r[3];
    uint32_t saved_ebp = c->r[5];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    uint32_t ebx = rt_fast_rd32(orig_esp + 4u);
    uint32_t edi = rt_fast_rd32(ebx + 0x20u);

    /* Allocate aligned guest stack frame for 0xFC-byte local buffer + call args */
    uint32_t frame   = (orig_esp - 0x150u) & ~7u;
    uint32_t call_sp = frame;
    uint32_t ptr_va  = frame + 0x28u;
    uint32_t buf_va  = frame + 0x30u; /* 0xFC bytes (63 dwords) */

    uint32_t playback = rt_fast_rd32(ebx + 0x3A4u);
    uint32_t pb_cnt   = playback ? rt_fast_rd32(ebx + 0xE0u) : 0u;
    uint32_t pb_idx   = pb_cnt ? rt_fast_rd32(ebx + 0xE4u) : 0u;
    if (playback != 0u && pb_cnt != 0u && pb_idx < pb_cnt) {
        uint32_t src = rt_fast_rd32(ebx + 0xD8u) + pb_idx * 0xFCu;
        for (uint32_t i = 0u; i < 0x3Fu; i++) {
            rt_fast_wr32(buf_va + i * 4u, rt_fast_rd32(src + i * 4u));
        }
        rt_fast_wr32(ebx + 0xE4u, pb_idx + 1u);
    } else {
        rt_fast_wr32(call_sp + 0u, 0x00535219u);
        rt_fast_wr32(call_sp + 4u, ebx);
        c->r[6] = buf_va; /* esi = &local_buf */
        c->r[4] = call_sp;
        hle_call_guest(c, 0x00534590u);
    }

    if (rt_fast_rd32(ebx + 0x3A0u) != 0u && rt_fast_rd32(ebx + 0xE8u) < 0x8CA0u) {
        uint32_t rec_idx = rt_fast_rd32(ebx + 0xECu);
        uint32_t dst     = rt_fast_rd32(ebx + 0xDCu) + rec_idx * 0xFCu;
        for (uint32_t i = 0u; i < 0x3Fu; i++) {
            rt_fast_wr32(dst + i * 4u, rt_fast_rd32(buf_va + i * 4u));
        }
        rt_fast_wr32(call_sp + 0u, 0x0053526Au);
        rt_fast_wr32(call_sp + 4u, ebx + 0x194u);
        rt_fast_wr32(call_sp + 8u, 0x0068BD6Cu);
        c->r[4] = call_sp;
        hle_call_guest(c, 0x0065E4ADu);
        uint32_t fp = c->r[0];
        if (fp != 0u) {
            rt_fast_wr32(call_sp + 0u,  0x00535285u);
            rt_fast_wr32(call_sp + 4u,  dst);
            rt_fast_wr32(call_sp + 8u,  0xFCu);
            rt_fast_wr32(call_sp + 12u, 1u);
            rt_fast_wr32(call_sp + 16u, fp);
            c->r[4] = call_sp;
            hle_call_guest(c, 0x0065F140u);

            rt_fast_wr32(call_sp + 0u, 0x0053528Eu);
            rt_fast_wr32(call_sp + 4u, fp);
            c->r[4] = call_sp;
            hle_call_guest(c, 0x0065E4F2u);
        }
        rt_fast_wr32(ebx + 0xECu, rt_fast_rd32(ebx + 0xECu) + 1u);
        rt_fast_wr32(ebx + 0xE8u, rt_fast_rd32(ebx + 0xE8u) + 1u);
    }

    uint32_t a140 = ebx + 0x140u;
    if (rt_fast_rd32(a140) != 0u) {
        uint32_t sptr = rt_fast_rd32(a140 + 4u);
        if (rt_fast_rd8(sptr) != 0u && rt_fast_rd32(a140 + 8u) != 0u) {
            rt_fast_wr32(call_sp + 0u, 0x005352D4u);
            rt_fast_wr32(call_sp + 4u, ebx);
            c->r[0] = a140;
            c->r[4] = call_sp;
            hle_call_guest(c, 0x005527B0u);
            double dv = c->st[c->ftop & 7u];
            c->ftop = (c->ftop + 1u) & 7u;
            int64_t iv = llrint(dv);
            if ((uint32_t)iv != 0u) {
                rt_fast_wr32(buf_va + 0x8Cu, 0u);
                rt_fast_wr32(buf_va + 0xB0u, 0u);
                rt_fast_wr32(buf_va + 0xB4u, 0u);
                rt_fast_wr32(buf_va + 0xB8u, 0u);
            }
        }
    }

    uint32_t af0 = ebx + 0xF0u;
    int set_f0 = 0;
    if (rt_fast_rd32(af0) != 0u) {
        uint32_t sptr = rt_fast_rd32(af0 + 4u);
        if (rt_fast_rd8(sptr) != 0u && rt_fast_rd32(af0 + 8u) != 0u) {
            rt_fast_wr32(call_sp + 0u, 0x00535334u);
            rt_fast_wr32(call_sp + 4u, ebx);
            c->r[0] = af0;
            c->r[4] = call_sp;
            hle_call_guest(c, 0x005527B0u);
            double dv = c->st[c->ftop & 7u];
            c->ftop = (c->ftop + 1u) & 7u;
            int64_t iv = llrint(dv);
            rt_fast_wr32(0x006B7870u, (uint32_t)iv);
            set_f0 = 1;
        }
    }
    if (!set_f0) {
        rt_fast_wr32(0x006B7870u, 1u);
    }

    rt_fast_wr32(ptr_va, buf_va);
    uint16_t mid = rt_fast_rd16(0x006B7C60u);
    if (mid == 0x0200u) {
        rt_fast_wr32(call_sp + 0u, 0x00535371u);
        rt_fast_wr32(call_sp + 4u, 0u);
        rt_fast_wr32(call_sp + 8u, 0x0068E6E4u);
        c->r[4] = call_sp;
        hle_call_guest(c, 0x0040AC80u);
        mid = (uint16_t)(c->r[0] & 0xFFFFu);
        rt_fast_wr16(0x006B7C60u, mid);
    }
    uint32_t idx = (uint32_t)((int32_t)(int16_t)mid * 0x1FF + (int32_t)(uint32_t)rt_fast_rd16(edi + 0x24u));
    uint32_t fn  = rt_fast_rd32(0x08396DC0u + idx * 4u);
    if (fn != 0u) {
        rt_fast_wr32(call_sp + 0u, 0x0053539Cu);
        rt_fast_wr32(call_sp + 4u, edi);
        rt_fast_wr32(call_sp + 8u, ptr_va);
        c->r[4] = call_sp;
        if (fn == 0x005E31F0u) {
            hle_005E31F0(c);
        } else {
            hle_call_guest(c, fn);
        }
    }

    if (rt_fast_rd32(0x0834E21Cu) == 1u) {
        uint32_t mode = rt_fast_rd32(0x0834E188u);
        int do_534d40 = (mode == 7u || mode == 6u || mode == 8u ||
                         (mode == 3u && rt_fast_rd8(edi + 0x49Cu) == 0u) ||
                         rt_fast_rd8(edi + 0x7D2u) == 0u);
        if (do_534d40) {
            uint32_t p = rt_fast_rd32(rt_fast_rd32(0x0834E234u) + 0x30u);
            if (rt_fast_rd32(p + 0xFCu) != 0u) {
                rt_fast_wr32(call_sp + 0u, 0x005353EEu);
                rt_fast_wr32(call_sp + 4u, ebx);
                c->r[4] = call_sp;
                hle_call_guest(c, 0x00534D40u);
            }
        }
        rt_fast_wr32(call_sp + 0u, 0x00535404u);
        rt_fast_wr32(call_sp + 4u, rt_fast_rd32(0x084B74C8u));
        rt_fast_wr32(call_sp + 8u, rt_fast_rd32(0x084B74CCu));
        c->r[4] = call_sp;
        hle_call_guest(c, 0x0041CF10u);
    }

    if (g_hle_5351B0_hits == 0u)
        igi2_logf("HLE", "0x005351B0 native C input/controller update active! (v35)");
    g_hle_5351B0_hits++;
    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

/* v36: Native C HLE for 0x0058E380 (Inner Tessellator Vertex Morph + Frustum Clip, called 4x in #2 0x0058E5B0) */
static uint32_t g_hle_58E380_hits = 0u;
static void hle_0058E380(Ctx *c) {
    uint32_t orig_esp = c->r[4];
    uint32_t esi      = c->r[0]; /* v0 */
    uint32_t ecx      = c->r[1]; /* v_out */
    uint32_t edx      = c->r[2]; /* v1 */
    uint32_t edi      = c->r[7]; /* out_clip_ptr */

    float scale = rt_fast_rdf32(0x0853EE18u);
    float n0 = scale * rt_fast_rdf32(ecx + 0x0Cu);
    rt_fast_wrf32(ecx + 0x0Cu, n0);
    float n1 = scale * rt_fast_rdf32(ecx + 0x10u);
    rt_fast_wrf32(ecx + 0x10u, n1);
    float n2 = scale * rt_fast_rdf32(ecx + 0x14u);
    rt_fast_wrf32(ecx + 0x14u, n2);

    float morph_t = rt_fast_rdf32(orig_esp + 0x0Cu);
    if (morph_t < rt_fast_rdf32(0x006A6AA8u)) {
        float half = rt_fast_rdf32(0x006A6AB8u);
        float mx  = (rt_fast_rdf32(esi + 0x00u) + rt_fast_rdf32(edx + 0x00u)) * half;
        float my  = (rt_fast_rdf32(esi + 0x04u) + rt_fast_rdf32(edx + 0x04u)) * half;
        float mz  = (rt_fast_rdf32(esi + 0x08u) + rt_fast_rdf32(edx + 0x08u)) * half;
        rt_fast_wrf32(ecx + 0x00u, (rt_fast_rdf32(ecx + 0x00u) - mx) * morph_t + mx);
        rt_fast_wrf32(ecx + 0x04u, (rt_fast_rdf32(ecx + 0x04u) - my) * morph_t + my);
        rt_fast_wrf32(ecx + 0x08u, (rt_fast_rdf32(ecx + 0x08u) - mz) * morph_t + mz);

        float mnx = (rt_fast_rdf32(esi + 0x0Cu) + rt_fast_rdf32(edx + 0x0Cu)) * half;
        float mny = (rt_fast_rdf32(esi + 0x10u) + rt_fast_rdf32(edx + 0x10u)) * half;
        float mnz = (rt_fast_rdf32(esi + 0x14u) + rt_fast_rdf32(edx + 0x14u)) * half;
        rt_fast_wrf32(ecx + 0x0Cu, (n0 - mnx) * morph_t + mnx);
        rt_fast_wrf32(ecx + 0x10u, (n1 - mny) * morph_t + mny);
        rt_fast_wrf32(ecx + 0x14u, (n2 - mnz) * morph_t + mnz);

        float mu  = (rt_fast_rdf32(esi + 0x18u) + rt_fast_rdf32(edx + 0x18u)) * half;
        rt_fast_wrf32(ecx + 0x18u, (rt_fast_rdf32(ecx + 0x18u) - mu) * morph_t + mu);
    }

    float vx = rt_fast_rdf32(ecx + 0x00u);
    float vy = rt_fast_rdf32(ecx + 0x04u);
    float vz = rt_fast_rdf32(ecx + 0x08u);
    float cx = rt_fast_rdf32(0x08624EC0u)*vx + rt_fast_rdf32(0x08624EC4u)*vy + rt_fast_rdf32(0x08624EC8u)*vz;
    float cy = rt_fast_rdf32(0x08624ECCu)*vx + rt_fast_rdf32(0x08624ED0u)*vy + rt_fast_rdf32(0x08624ED4u)*vz;
    float cz = rt_fast_rdf32(0x08624ED8u)*vx + rt_fast_rdf32(0x08624EDCu)*vy + rt_fast_rdf32(0x08624EE0u)*vz;

    uint32_t code;
    if (!(cz >= rt_fast_rdf32(0x084B87BCu))) {
        code = 0x10u;
    } else {
        float lim_x = rt_fast_rdf32(0x08624F00u) * cz;
        float lim_y = rt_fast_rdf32(0x08624F04u) * cz;
        uint32_t b0 = (cx < -lim_x) ? 1u : 0u;
        uint32_t b1 = (cy < -lim_y) ? 1u : 0u;
        uint32_t b2 = (cx >  lim_x) ? 1u : 0u;
        uint32_t b3 = (cy >  lim_y) ? 1u : 0u;
        code = (b3 << 3) | (b2 << 2) | (b1 << 1) | b0;
    }
    rt_fast_wr32(edi, code);

    if (g_hle_58E380_hits == 0u)
        igi2_logf("HLE", "0x0058E380 native C tessellator vertex morph+clip active! (v36)");
    g_hle_58E380_hits++;
    c->r[0] = code;
    c->r[4] = orig_esp + 4u;
}

/* v36: Native C HLE for 0x005FDF50 (#8, 2.8ms self / 4.3ms incl) */
static uint32_t g_hle_5FDF50_hits = 0u;
static void hle_005FDF50(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_esi = c->r[6];
    uint32_t eax       = rt_fast_rd32(orig_esp + 4u);

    if ((rt_fast_rd8(eax + 0x2Cu) & 1u) != 0u) {
        int32_t  d    = (int32_t)rt_fast_rd32(0x006B0850u);
        uint32_t obj  = rt_fast_rd32(eax + 0x4Cu);
        uint32_t slot = (uint32_t)(d * 0x1FF + (int32_t)(uint32_t)rt_fast_rd16(obj + 0x24u));
        uint32_t fn   = rt_fast_rd32(0x08396DC0u + slot * 4u);
        if (g_hle_5FDF50_hits == 0u)
            igi2_logf("HLE", "0x005FDF50 native C scene node dispatch active! (v36)");
        g_hle_5FDF50_hits++;
        if (fn != 0u) {
            rt_fast_wr32(orig_esp + 4u, obj);
            c->r[0] = obj;
            c->r[1] = fn;
            c->r[6] = saved_esi;
            c->r[4] = orig_esp;
            hle_call_guest(c, fn);
            return;
        }
        c->r[6] = saved_esi;
        c->r[4] = orig_esp + 4u;
        return;
    }

    uint32_t ecx = rt_fast_rd32(eax + 0x8u);
    if (ecx != 0u && rt_fast_rd32(ecx) != 0u) {
        uint32_t sp = (orig_esp - 0x18u) & ~7u;
        uint32_t edx = rt_fast_rd32(0x0849C7C0u);
        while (ecx != 0u) {
            uint32_t next = rt_fast_rd32(ecx);
            uint32_t push_val = (next != 0u && rt_fast_rd32(next) != 0u) ? next : 0u;
            rt_fast_wr32(0x0849C7E0u + edx * 4u, push_val);
            int32_t  msg  = (int32_t)rt_fast_rd32(0x006B0850u);
            uint32_t slot = (uint32_t)(msg * 0x1FF + (int32_t)(uint32_t)rt_fast_rd16(ecx + 0x24u));
            uint32_t fn   = rt_fast_rd32(0x08396DC0u + slot * 4u);
            edx++;
            rt_fast_wr32(0x0849C7C0u, edx);
            if (fn != 0u) {
                rt_fast_wr32(sp + 0u, 0x005FDFD3u);
                rt_fast_wr32(sp + 4u, ecx);
                c->r[4] = sp;
                hle_call_guest(c, fn);
                edx = rt_fast_rd32(0x0849C7C0u);
            }
            ecx = rt_fast_rd32(0x0849C7DCu + edx * 4u);
            edx--;
            rt_fast_wr32(0x0849C7C0u, edx);
        }
    }

    if (g_hle_5FDF50_hits == 0u)
        igi2_logf("HLE", "0x005FDF50 native C scene node dispatch active! (v36)");
    g_hle_5FDF50_hits++;
    c->r[6] = saved_esi;
    c->r[4] = orig_esp + 4u;
}

/* v36: Native C HLE for 0x005CD2D0 (#10, 2.7ms self / 3.6ms incl) */
static uint32_t g_hle_5CD2D0_hits = 0u;
static inline void hle_5cd2d0_traverse(Ctx *c, uint32_t call_sp, uint32_t node, uint32_t arg_ptr) {
    if (node == 0u || rt_fast_rd32(node) == 0u) return;
    uint32_t eax = rt_fast_rd32(0x0849C7C0u);
    while (node != 0u) {
        uint32_t next = rt_fast_rd32(node);
        uint32_t push_val = (next != 0u && rt_fast_rd32(next) != 0u) ? next : 0u;
        rt_fast_wr32(0x0849C7E0u + eax * 4u, push_val);
        int32_t  msg  = (int32_t)(int16_t)rt_fast_rd16(0x006B0914u);
        uint32_t slot = (uint32_t)(msg * 0x1FF + (int32_t)(uint32_t)rt_fast_rd16(node + 0x24u));
        uint32_t fn   = rt_fast_rd32(0x08396DC0u + slot * 4u);
        eax++;
        rt_fast_wr32(0x0849C7C0u, eax);
        if (fn != 0u) {
            rt_fast_wr32(call_sp + 0u, 0x005CD408u);
            rt_fast_wr32(call_sp + 4u, node);
            rt_fast_wr32(call_sp + 8u, arg_ptr);
            c->r[4] = call_sp;
            hle_call_guest(c, fn);
            eax = rt_fast_rd32(0x0849C7C0u);
        }
        node = rt_fast_rd32(0x0849C7DCu + eax * 4u);
        eax--;
        rt_fast_wr32(0x0849C7C0u, eax);
    }
}
static void hle_005CD2D0(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_ebx = c->r[3];
    uint32_t saved_ebp = c->r[5];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    uint32_t ebp  = rt_fast_rd32(orig_esp + 4u);
    uint32_t arg1 = rt_fast_rd32(orig_esp + 8u);

    /* Allocate guest stack frame: call_sp at bottom, base above it */
    uint32_t frame   = (orig_esp - 0xA0u) & ~7u;
    uint32_t call_sp = frame;
    uint32_t base    = frame + 0x20u; /* matches esp after sub esp,0x60; push ebp; push esi */
    uint32_t esp2    = base - 8u;     /* matches esp after push ebx; push edi */

    if (rt_fast_rd32(ebp + 0x134u) != 0u) {
        rt_fast_wr32(call_sp + 0u, 0x005CD2EBu);
        rt_fast_wr32(call_sp + 4u, ebp);
        c->r[4] = call_sp;
        hle_0057D700(c);
    }

    uint32_t flag = (arg1 != 0u && rt_fast_rd32(arg1) != 0u) ? 1u : 0u;
    rt_fast_wr32(base + 0x1Cu, flag);
    rt_fast_wr32(base + 0x60u, flag);

    uint32_t cnt1 = rt_fast_rd32(0x08628BB4u);
    uint32_t idx1 = rt_fast_rd32(0x08628DBCu);
    uint32_t dst1 = 0x086267C0u + idx1 * 4u;
    for (uint32_t i = 0u; i < cnt1; i++) {
        rt_fast_wr32(dst1 + i * 4u, rt_fast_rd32(0x08628D60u + i * 4u));
    }
    uint32_t idx2 = rt_fast_rd32(0x07BDB8C8u);
    uint32_t cnt2 = rt_fast_rd32(0x07BDB8C0u);
    uint32_t dst2 = 0x07BD1C58u + idx2 * 4u;
    for (uint32_t i = 0u; i < cnt2; i++) {
        rt_fast_wr32(dst2 + i * 4u, rt_fast_rd32(0x07BDB898u + i * 4u));
    }
    rt_fast_wr32(esp2 + 0x10u, ebp);
    rt_fast_wr32(esp2 + 0x14u, dst1);
    rt_fast_wr32(esp2 + 0x18u, cnt1);
    rt_fast_wr32(esp2 + 0x1Cu, dst2);
    rt_fast_wr32(esp2 + 0x20u, cnt2);
    rt_fast_wr32(0x08628DBCu, idx1 + cnt1);
    rt_fast_wr32(0x07BDB8C8u, idx2 + cnt2);

    uint32_t cb_idx = rt_fast_rd32(0x08624EACu);
    uint32_t cb_fn  = rt_fast_rd32(0x084B9C24u + cb_idx * 4u);
    rt_fast_wr32(call_sp + 0u, 0x005CD380u);
    rt_fast_wr32(call_sp + 4u, esp2 + 0x10u);
    c->r[4] = call_sp;
    hle_call_guest(c, cb_fn);

    uint32_t msg_blk = base + 0x20u;
    for (uint32_t i = 0u; i < 6u; i++) {
        rt_fast_wr32(msg_blk + i * 4u, rt_fast_rd32(ebp + 0x28u + i * 4u));
    }
    for (uint32_t i = 0u; i < 10u; i++) {
        rt_fast_wr32(msg_blk + 0x18u + i * 4u, rt_fast_rd32(ebp + 0x7Cu + i * 4u));
    }
    rt_fast_wr32(base + 0x60u, 1u);

    uint32_t child1 = rt_fast_rd32(ebp + 0x78u);
    if (child1 != 0u) {
        hle_5cd2d0_traverse(c, call_sp, rt_fast_rd32(child1 + 0x8u), msg_blk);
    }
    hle_5cd2d0_traverse(c, call_sp, rt_fast_rd32(ebp + 0x8u), msg_blk);

    if (g_hle_5CD2D0_hits == 0u)
        igi2_logf("HLE", "0x005CD2D0 native C light/render group traversal active! (v36)");
    g_hle_5CD2D0_hits++;
    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

/* v36: Native C HLE for 0x004F6280 (#5, 4.3ms self / 8.6ms incl) */
static uint32_t g_hle_4F6280_hits = 0u;
static void hle_004F6280(Ctx *c) {
    uint32_t orig_esp = c->r[4];
    uint32_t edx      = rt_fast_rd32(orig_esp + 4u);

    if (rt_fast_rd8(edx + 0x3F8u) == 0u) {
        uint32_t dst_prev = edx + 0x200u;
        uint32_t cur_buf  = edx + 0x2FCu;
        for (uint32_t i = 0u; i < 0x3Fu; i++) {
            rt_fast_wr32(dst_prev + i * 4u, rt_fast_rd32(cur_buf + i * 4u));
        }
        uint32_t src = rt_fast_rd32(rt_fast_rd32(orig_esp + 8u));
        for (uint32_t i = 0u; i < 0x3Fu; i++) {
            rt_fast_wr32(cur_buf + i * 4u, rt_fast_rd32(src + i * 4u));
        }
    }

    uint32_t sp = (orig_esp - 0x10u) & ~7u;
    rt_fast_wr32(sp + 0u, 0x004F62BCu);
    rt_fast_wr32(sp + 4u, edx);
    c->r[4] = sp;
    hle_004EEF00(c);

    if (g_hle_4F6280_hits == 0u)
        igi2_logf("HLE", "0x004F6280 native C actor input copy+dispatch active! (v36)");
    g_hle_4F6280_hits++;
    c->r[4] = orig_esp + 4u;
}

/* v37: Native C HLE for 0x004EEF00 (#5, 4.2ms self / 8.3ms incl, calls=106) */
static uint32_t g_hle_4EEF00_hits = 0u;
static void hle_004EEF00(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_ebx = c->r[3];
    uint32_t saved_ebp = c->r[5];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];
    uint32_t edi       = rt_fast_rd32(orig_esp + 4u);
    uint32_t ebx       = edi + 0x4C8u;
    uint32_t sp        = (orig_esp - 0x40u) & ~7u;

    /* v40b fix: 0x005CD210 expects esi=edi+0x4C8 (and ebx=esi, edi=actor)! */
    c->r[6] = ebx;
    c->r[3] = ebx;
    c->r[7] = edi;
    rt_fast_wr32(sp + 0u, 0x004EEF42u);
    rt_fast_wr32(sp + 4u, edi);
    c->r[4] = sp;
    hle_call_guest(c, 0x005CD210u);

    float f358 = rt_fast_rdf32(edi + 0x358u);
    float fzero = rt_fast_rdf32(0x006A6AB0u);
    if (f358 != fzero) {
        rt_fast_wr8(edi + 0xBBCu, (uint8_t)(rt_fast_rd8(edi + 0xBBCu) ^ 1u));
    }

    uint32_t fn_bac = rt_fast_rd32(edi + 0xBACu);
    rt_fast_wr32(sp + 0u, 0x004EEFA4u);
    rt_fast_wr32(sp + 4u, edi);
    c->r[4] = sp;
    hle_call_guest(c, fn_bac);

    rt_fast_wr32(ebx + 0x0Cu, rt_fast_rd32(ebx + 0x0Cu) & 0xFFFEFFFFu);

    rt_fast_wr32(sp + 0u, 0x004EEFB1u);
    rt_fast_wr32(sp + 4u, edi);
    c->r[4] = sp;
    hle_call_guest(c, 0x0050BF00u);

    c->r[2] = edi;
    c->r[1] = rt_fast_rd32(edi + 0x538u);
    rt_fast_wr32(sp + 0u, 0x004EEFBEu);
    c->r[4] = sp;
    hle_call_guest(c, 0x004E0E90u);

    uint32_t p560 = rt_fast_rd32(edi + 0x560u);
    uint32_t sum  = rt_fast_rd32(p560 + 0x44u) + rt_fast_rd32(p560 + 0x40u);
    rt_fast_wr32(sp + 0u, 0x004EEFD1u);
    rt_fast_wr32(sp + 4u, p560);
    rt_fast_wr32(sp + 8u, sum);
    c->r[4] = sp;
    hle_call_guest(c, 0x0055AC70u);

    uint32_t fn_6fc = (rt_fast_rd32(edi + 0x6FCu) == 0u) ? 0x0050C5C0u : 0x0050CBE0u;
    rt_fast_wr32(sp + 0u, 0x004EEFEBu);
    rt_fast_wr32(sp + 4u, edi);
    c->r[4] = sp;
    hle_call_guest(c, fn_6fc);

    rt_fast_wr32(sp + 0u, 0x004EEFFDu);
    rt_fast_wr32(sp + 4u, rt_fast_rd32(edi + 0x538u));
    rt_fast_wr32(sp + 8u, edi);
    rt_fast_wr32(sp + 12u, 1u);
    c->r[4] = sp;
    hle_call_guest(c, 0x004E10B0u);

    rt_fast_wr32(sp + 0u, 0x004EF009u);
    rt_fast_wr32(sp + 4u, rt_fast_rd32(edi + 0x528u));
    c->r[4] = sp;
    hle_call_guest(c, 0x005293F0u);

    c->r[0] = edi;
    rt_fast_wr32(sp + 0u, 0x004EF013u);
    c->r[4] = sp;
    hle_call_guest(c, 0x0050CDF0u);

    if (g_hle_4EEF00_hits == 0u)
        igi2_logf("HLE", "0x004EEF00 native C actor update active! (v38)");
    g_hle_4EEF00_hits++;
    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

/* v42: Native-endian scratch arrays for hle_0058E5B0 (zero guest byte-swap/page-lookup in inner loop) */
static uint16_t s_58e5b0_tri[4096u * 3u];
static uint32_t s_58e5b0_clip[14096u];
static float    s_58e5b0_dist[14096u];
static float    s_58e5b0_pos[14096u][3];

/* v42: Fast inline version of 0x0058E380 for use inside hle_0058E5B0 */
static inline uint32_t hle_58e380_inline(uint32_t v0, uint32_t v_out, uint32_t v1,
                                         float *out_pos, float morph_t,
                                         float scale, float f_one, float f_half,
                                         float m00, float m01, float m02,
                                         float m10, float m11, float m12,
                                         float m20, float m21, float m22,
                                         float z_near, float fx_lim, float fy_lim) {
    float n0 = scale * rt_fast_rdf32(v_out + 0x0Cu);
    float n1 = scale * rt_fast_rdf32(v_out + 0x10u);
    float n2 = scale * rt_fast_rdf32(v_out + 0x14u);
    rt_fast_wrf32(v_out + 0x0Cu, n0);
    rt_fast_wrf32(v_out + 0x10u, n1);
    rt_fast_wrf32(v_out + 0x14u, n2);

    float vx = rt_fast_rdf32(v_out + 0x00u);
    float vy = rt_fast_rdf32(v_out + 0x04u);
    float vz = rt_fast_rdf32(v_out + 0x08u);

    if (morph_t < f_one) {
        float mx  = (rt_fast_rdf32(v0 + 0x00u) + rt_fast_rdf32(v1 + 0x00u)) * f_half;
        float my  = (rt_fast_rdf32(v0 + 0x04u) + rt_fast_rdf32(v1 + 0x04u)) * f_half;
        float mz  = (rt_fast_rdf32(v0 + 0x08u) + rt_fast_rdf32(v1 + 0x08u)) * f_half;
        vx = (vx - mx) * morph_t + mx;
        vy = (vy - my) * morph_t + my;
        vz = (vz - mz) * morph_t + mz;
        rt_fast_wrf32(v_out + 0x00u, vx);
        rt_fast_wrf32(v_out + 0x04u, vy);
        rt_fast_wrf32(v_out + 0x08u, vz);

        float mnx = (rt_fast_rdf32(v0 + 0x0Cu) + rt_fast_rdf32(v1 + 0x0Cu)) * f_half;
        float mny = (rt_fast_rdf32(v0 + 0x10u) + rt_fast_rdf32(v1 + 0x10u)) * f_half;
        float mnz = (rt_fast_rdf32(v0 + 0x14u) + rt_fast_rdf32(v1 + 0x14u)) * f_half;
        rt_fast_wrf32(v_out + 0x0Cu, (n0 - mnx) * morph_t + mnx);
        rt_fast_wrf32(v_out + 0x10u, (n1 - mny) * morph_t + mny);
        rt_fast_wrf32(v_out + 0x14u, (n2 - mnz) * morph_t + mnz);

        float mu  = (rt_fast_rdf32(v0 + 0x18u) + rt_fast_rdf32(v1 + 0x18u)) * f_half;
        rt_fast_wrf32(v_out + 0x18u, (rt_fast_rdf32(v_out + 0x18u) - mu) * morph_t + mu);
    }

    out_pos[0] = vx;
    out_pos[1] = vy;
    out_pos[2] = vz;

    float cx = m00 * vx + m01 * vy + m02 * vz;
    float cy = m10 * vx + m11 * vy + m12 * vz;
    float cz = m20 * vx + m21 * vy + m22 * vz;

    uint32_t code;
    if (!(cz >= z_near)) {
        code = 0x10u;
    } else {
        float lim_x = fx_lim * cz;
        float lim_y = fy_lim * cz;
        uint32_t b0 = (cx < -lim_x) ? 1u : 0u;
        uint32_t b1 = (cy < -lim_y) ? 1u : 0u;
        uint32_t b2 = (cx >  lim_x) ? 1u : 0u;
        uint32_t b3 = (cy >  lim_y) ? 1u : 0u;
        code = (b3 << 3) | (b2 << 2) | (b1 << 1) | b0;
    }
    return code;
}

static inline void hle_58e5b0_call_surface(Ctx *c, uint32_t sp, uint32_t fn_surf,
                                           uint32_t out_z, uint32_t out_u, uint32_t out_norm,
                                           float dx, float dy, float neg_z, float depth) {
    rt_fast_wr32(sp + 0x00u, 0x0058E7ACu);
    rt_fast_wr32(sp + 0x04u, out_z);
    rt_fast_wr32(sp + 0x08u, out_u);
    rt_fast_wr32(sp + 0x0Cu, out_norm);
    rt_fast_wrf32(sp + 0x10u, dx);
    rt_fast_wrf32(sp + 0x14u, dy);
    rt_fast_wrf32(sp + 0x18u, neg_z);
    rt_fast_wrf32(sp + 0x1Cu, depth);
    c->r[4] = sp;
    hle_call_guest(c, fn_surf);
}

static inline uint32_t hle_58e5b0_set_vs_const(Ctx *c, uint32_t sp, uint32_t reg, uint32_t data_va, uint32_t count) {
    uint32_t dev = rt_fast_rd32(0x0834E07Cu);
    uint32_t vt  = rt_fast_rd32(dev);
    rt_fast_wr32(sp + 0x00u, 0x0058F79Cu);
    rt_fast_wr32(sp + 0x04u, dev);
    rt_fast_wr32(sp + 0x08u, reg);
    rt_fast_wr32(sp + 0x0Cu, data_va);
    rt_fast_wr32(sp + 0x10u, count);
    c->r[4] = sp;
    hle_call_guest(c, rt_fast_rd32(vt + 0x13Cu));
    return c->r[0];
}

/* v42: Optimized Native C HLE for 0x0058E5B0 (#3, dynamic quadtree tessellator + render) */
static uint32_t g_hle_58E5B0_hits = 0u;
static void hle_0058E5B0(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_ebx = c->r[3];
    uint32_t saved_ebp = c->r[5];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    uint32_t arg0 = rt_fast_rd32(orig_esp + 4u);
    float pos_x = rt_fast_rdf32(arg0 + 0x10u);
    float pos_y = rt_fast_rdf32(arg0 + 0x14u);
    float pos_z = rt_fast_rdf32(arg0 + 0x18u);
    float neg_z = -pos_z;

    int32_t mode = (int32_t)rt_fast_rd32(0x07AE9FCCu);
    uint32_t vs_idx = 0u;
    if (mode > 0) {
        uint32_t p4 = rt_fast_rd32(arg0 + 4u);
        if (rt_fast_rd32(p4 + 0x5Cu) == 0u) {
            goto done_58e5b0;
        }
        vs_idx = (uint32_t)mode + ((rt_fast_rd32(p4 + 0x4Cu) == 1u) ? 1u : 0u);
    }

    uint32_t scratch = (orig_esp - 0x380u) & ~0xFu;
    uint32_t call_sp = scratch - 0x80u;
    uint32_t fn_surf = rt_fast_rd32(arg0);

    uint32_t tmp_z_va    = scratch + 0x00u;
    uint32_t tmp_u_va    = scratch + 0x04u;
    uint32_t tmp_norm_va = scratch + 0x10u;
    hle_58e5b0_call_surface(c, call_sp, fn_surf, tmp_z_va, tmp_u_va, tmp_norm_va,
                            -pos_x, -pos_y, neg_z, 0.0f);

    float f_one   = rt_fast_rdf32(0x006A6AA8u);
    float f_zero  = rt_fast_rdf32(0x006A6AB0u);
    float f_half  = rt_fast_rdf32(0x006A6AB8u);
    float f_neg1  = rt_fast_rdf32(0x006A6B70u);
    float f_morph = rt_fast_rdf32(0x006A6CE0u);
    float f_minl2 = rt_fast_rdf32(0x006A6F60u);

    float probe_z = rt_fast_rdf32(tmp_z_va);
    float scale;
    if (probe_z < f_zero) {
        rt_fast_wr32(0x07AEFDA8u, 1u);
        scale = 1.0f;
    } else {
        rt_fast_wr32(0x07AEFDA8u, 0u);
        scale = -1.0f;
    }
    rt_fast_wrf32(0x0853EE18u, scale);

    float t_fog = rt_fast_rdf32(0x084B87B0u) / rt_fast_rdf32(0x084B8318u);
    t_fog = f_one / (f_one - t_fog);
    float d_fog = rt_fast_rdf32(0x084B8340u) - rt_fast_rdf32(0x084B8328u);
    rt_fast_wrf32(0x07AEFDBCu, -(rt_fast_rdf32(0x084B8344u) * d_fog * rt_fast_rdf32(0x084B87B0u) * t_fog));
    rt_fast_wrf32(0x07AE9FDCu, d_fog * t_fog + rt_fast_rdf32(0x084B8328u));
    rt_fast_wr32(0x07AEFDACu, 0u);
    rt_fast_wr32(0x07AE9FD8u, 0u);
    rt_fast_wr32(0x07AEFDB0u, 0u);

    uint32_t ib_obj    = rt_fast_rd32(0x07AEFDB4u);
    uint32_t ib_vt     = rt_fast_rd32(ib_obj);
    uint32_t ib_ptr_va = scratch + 0x20u;
    rt_fast_wr32(call_sp + 0x00u, 0x0058E6F8u);
    rt_fast_wr32(call_sp + 0x04u, ib_obj);
    rt_fast_wr32(call_sp + 0x08u, 0u);
    rt_fast_wr32(call_sp + 0x0Cu, 0u);
    rt_fast_wr32(call_sp + 0x10u, ib_ptr_va);
    rt_fast_wr32(call_sp + 0x14u, 0x2000u);
    c->r[4] = call_sp;
    hle_call_guest(c, rt_fast_rd32(ib_vt + 0x2Cu));
    if (c->r[0] != 0u) {
        goto done_58e5b0;
    }
    uint32_t ib_ptr = rt_fast_rd32(ib_ptr_va);
    /* Direct host pointer for IB if entirely within one mapped guest page (max 39003 * 2 = 78006 bytes) */
    uint8_t *ib_host = NULL;
    {
        uint32_t ipg = ib_ptr >> RT_PAGE_SHIFT, ioff = ib_ptr & RT_PAGE_MASK;
        if (ipg < RT_NUM_PAGES && ioff + 80000u <= RT_PAGE_SIZE && g_guest_pages[ipg] != NULL) {
            ib_host = g_guest_pages[ipg] + ioff;
        }
    }

    float m00 = rt_fast_rdf32(0x08624EC0u), m01 = rt_fast_rdf32(0x08624EC4u), m02 = rt_fast_rdf32(0x08624EC8u);
    float m10 = rt_fast_rdf32(0x08624ECCu), m11 = rt_fast_rdf32(0x08624ED0u), m12 = rt_fast_rdf32(0x08624ED4u);
    float m20 = rt_fast_rdf32(0x08624ED8u), m21 = rt_fast_rdf32(0x08624EDCu), m22 = rt_fast_rdf32(0x08624EE0u);
    float z_near = rt_fast_rdf32(0x084B87BCu);
    float fx_lim = rt_fast_rdf32(0x08624F00u);
    float fy_lim = rt_fast_rdf32(0x08624F04u);

    float half_ext = rt_fast_rdf32(arg0 + 0x40u);
    float thresh_k = rt_fast_rdf32(arg0 + 0x34u);
    float thr_base = f_one * thresh_k;
    float thr_base_sq = thr_base * thr_base;
    int   zero_ndot_k = (f_zero == 0.0f);

    uint32_t vcount = 0u;
    for (uint32_t i = 0u; i < 4u; i++) {
        float sx = (float)((int32_t)((i & 1u) * 2u) - 1);
        float sy = (float)((int32_t)(i & 2u) - 1);
        float vx = sx * half_ext + pos_x;
        float vy = sy * half_ext + pos_y;
        uint32_t v_va = 0x07B0D298u + vcount * 0x1Cu;
        rt_fast_wrf32(v_va + 0x00u, vx);
        rt_fast_wrf32(v_va + 0x04u, vy);
        float prev_d = rt_fast_rdf32(0x07AEFDD4u + vcount * 8u);
        hle_58e5b0_call_surface(c, call_sp, fn_surf, v_va + 0x08u, v_va + 0x18u, v_va + 0x0Cu,
                                vx - pos_x, vy - pos_y, neg_z, prev_d);
        vcount++;
    }

    float z_base = m22 * pos_z;
    for (uint32_t i = 0u; i < 4u; i++) {
        float sx = (float)((int32_t)((i & 1u) * 2u) - 1);
        float sy = (float)((int32_t)(i & 2u) - 1);
        float vx = sx * half_ext + pos_x;
        float vy = sy * half_ext + pos_y;
        float di = m20 * vx + m21 * vy + z_base;
        s_58e5b0_dist[i] = di;
        rt_fast_wrf32(0x07AEFDD4u + i * 8u, di);
        uint32_t v_va = 0x07B0D298u + i * 0x1Cu;
        s_58e5b0_clip[i] = hle_58e380_inline(0u, v_va, 0u, s_58e5b0_pos[i], 1.0f,
                                             scale, f_one, f_half,
                                             m00, m01, m02, m10, m11, m12, m20, m21, m22,
                                             z_near, fx_lim, fy_lim);
    }

    uint32_t sp_tri = 0u;
    if ((s_58e5b0_clip[0] & s_58e5b0_clip[1] & s_58e5b0_clip[2]) == 0u) {
        uint16_t *t = &s_58e5b0_tri[sp_tri * 3u];
        t[0] = 0u; t[1] = 1u; t[2] = 2u;
        sp_tri++;
    }
    if ((s_58e5b0_clip[3] & s_58e5b0_clip[2] & s_58e5b0_clip[1]) == 0u) {
        uint16_t *t = &s_58e5b0_tri[sp_tri * 3u];
        t[0] = 3u; t[1] = 2u; t[2] = 1u;
        sp_tri++;
    }

    uint32_t idx_cnt = 0u;

    while (sp_tri > 0u) {
        sp_tri--;
        const uint16_t *tp = &s_58e5b0_tri[sp_tri * 3u];
        uint16_t tv0 = tp[0], tv1 = tp[1], tv2 = tp[2];
        uint16_t tv[3] = { tv0, tv1, tv2 };

        uint32_t split_cnt = 0u;
        uint32_t last_split = 0u;
        uint32_t last_unsplit = 0u;
        float morph[3] = { 1.0f, 1.0f, 1.0f };

        for (uint32_t e = 0u; e < 3u; e++) {
            uint32_t en = (e == 2u) ? 0u : (e + 1u);
            const float *pa = s_58e5b0_pos[tv[e]];
            const float *pb = s_58e5b0_pos[tv[en]];
            float ax = pa[0], ay = pa[1], az = pa[2];
            float dx = pb[0] - ax, dy = pb[1] - ay, dz = pb[2] - az;
            float len2 = dx * dx + dy * dy + dz * dz;
            if (!(len2 > f_minl2)) {
                last_unsplit = e;
                continue;
            }
            float neg_dot = f_neg1 * (dx * ax + dy * ay + dz * az);
            float px, py, pz;
            if (neg_dot <= f_zero * len2) {
                px = ax; py = ay; pz = az;
            } else if (neg_dot >= f_one * len2) {
                px = pb[0]; py = pb[1]; pz = pb[2];
            } else {
                float t = neg_dot / len2;
                px = ax + t * dx; py = ay + t * dy; pz = az + t * dz;
            }
            float dist2 = px * px + py * py + pz * pz;
            float thr_sq = thr_base_sq;
            if (!zero_ndot_k) {
                uint32_t va = 0x07B0D298u + (uint32_t)tv[e] * 0x1Cu;
                uint32_t vb = 0x07B0D298u + (uint32_t)tv[en] * 0x1Cu;
                float ndot = rt_fast_rdf32(vb + 0x0Cu) * rt_fast_rdf32(va + 0x0Cu)
                           + rt_fast_rdf32(vb + 0x10u) * rt_fast_rdf32(va + 0x10u)
                           + rt_fast_rdf32(vb + 0x14u) * rt_fast_rdf32(va + 0x14u);
                float thr = (f_one - ndot * f_zero) * thresh_k;
                thr_sq = thr * thr;
            }
            float thr_d2 = thr_sq * dist2;
            if (len2 > thr_d2) {
                split_cnt++;
                last_split = e;
                float m = (len2 / thr_d2 - f_one) * f_morph;
                morph[e] = (m > f_one) ? f_one : m;
            } else {
                last_unsplit = e;
            }
        }

        if (sp_tri >= 3900u || vcount >= 14000u || idx_cnt >= 39000u) {
            split_cnt = 0u;
        }
        if (split_cnt == 0u) {
            if ((s_58e5b0_clip[tv0] & s_58e5b0_clip[tv1] & s_58e5b0_clip[tv2]) == 0u) {
                if (__builtin_expect(ib_host != NULL, 1)) {
                    uint8_t *dst = ib_host + idx_cnt * 2u;
#if defined(__lv2ppu__) || defined(__powerpc64__) || defined(__powerpc__)
                    __asm__ ("sthbrx %0, 0, %1" :: "r"(tv0), "r"(dst + 0u) : "memory");
                    __asm__ ("sthbrx %0, 0, %1" :: "r"(tv1), "r"(dst + 2u) : "memory");
                    __asm__ ("sthbrx %0, 0, %1" :: "r"(tv2), "r"(dst + 4u) : "memory");
#else
                    memcpy(dst + 0u, &tv0, 2u);
                    memcpy(dst + 2u, &tv1, 2u);
                    memcpy(dst + 4u, &tv2, 2u);
#endif
                    idx_cnt += 3u;
                } else {
                    rt_fast_wr16(ib_ptr + idx_cnt * 2u, tv0); idx_cnt++;
                    rt_fast_wr16(ib_ptr + idx_cnt * 2u, tv1); idx_cnt++;
                    rt_fast_wr16(ib_ptr + idx_cnt * 2u, tv2); idx_cnt++;
                }
            }
        } else if (split_cnt == 1u) {
            uint32_t e0 = last_split;
            uint32_t e1 = (e0 == 2u) ? 0u : (e0 + 1u);
            uint32_t e2 = (e1 == 2u) ? 0u : (e1 + 1u);
            uint16_t i0 = tv[e0], i1 = tv[e1], i2 = tv[e2];
            uint16_t m_idx = (uint16_t)vcount++;

            float d0 = s_58e5b0_dist[i0];
            float d1 = s_58e5b0_dist[i1];
            float dm = (d0 + d1) * f_half;
            s_58e5b0_dist[m_idx] = dm;

            const float *p0 = s_58e5b0_pos[i0];
            const float *p1 = s_58e5b0_pos[i1];
            float mx = (p0[0] + p1[0]) * f_half;
            float my = (p0[1] + p1[1]) * f_half;
            float mz = (p0[2] + p1[2]) * f_half;
            uint32_t v0_va = 0x07B0D298u + (uint32_t)i0 * 0x1Cu;
            uint32_t v1_va = 0x07B0D298u + (uint32_t)i1 * 0x1Cu;
            uint32_t vm_va = 0x07B0D298u + (uint32_t)m_idx * 0x1Cu;
            rt_fast_wrf32(vm_va + 0x00u, mx);
            rt_fast_wrf32(vm_va + 0x04u, my);
            rt_fast_wrf32(vm_va + 0x08u, mz);

            hle_58e5b0_call_surface(c, call_sp, fn_surf, vm_va + 0x08u, vm_va + 0x18u, vm_va + 0x0Cu,
                                    mx - pos_x, my - pos_y, neg_z, dm);
            uint32_t cm = hle_58e380_inline(v0_va, vm_va, v1_va, s_58e5b0_pos[m_idx],
                                            morph[e0], scale, f_one, f_half,
                                            m00, m01, m02, m10, m11, m12, m20, m21, m22,
                                            z_near, fx_lim, fy_lim);
            s_58e5b0_clip[m_idx] = cm;

            uint32_t cl0 = s_58e5b0_clip[i0];
            uint32_t cl1 = s_58e5b0_clip[i1];
            uint32_t c2m = s_58e5b0_clip[i2] & cm;
            if (d0 >= d1) {
                if ((c2m & cl0) == 0u) {
                    uint16_t *t = &s_58e5b0_tri[sp_tri * 3u];
                    t[0] = i2; t[1] = i0; t[2] = m_idx; sp_tri++;
                }
                if ((c2m & cl1) == 0u) {
                    uint16_t *t = &s_58e5b0_tri[sp_tri * 3u];
                    t[0] = i1; t[1] = i2; t[2] = m_idx; sp_tri++;
                }
            } else {
                if ((c2m & cl1) == 0u) {
                    uint16_t *t = &s_58e5b0_tri[sp_tri * 3u];
                    t[0] = i1; t[1] = i2; t[2] = m_idx; sp_tri++;
                }
                if ((c2m & cl0) == 0u) {
                    uint16_t *t = &s_58e5b0_tri[sp_tri * 3u];
                    t[0] = i2; t[1] = i0; t[2] = m_idx; sp_tri++;
                }
            }
        } else if (split_cnt == 2u) {
            uint32_t u  = last_unsplit;
            uint32_t e0 = (u == 2u) ? 0u : (u + 1u);
            uint32_t e1 = (e0 == 2u) ? 0u : (e0 + 1u);
            uint16_t w[2] = { tv[e0], tv[u] };
            uint32_t edge_id[2] = { e0, e1 };
            uint16_t v_shared = tv[e1];
            uint32_t vs_va = 0x07B0D298u + (uint32_t)v_shared * 0x1Cu;
            const float *ps = s_58e5b0_pos[v_shared];
            float ds = s_58e5b0_dist[v_shared];
            uint16_t mid[2];
            uint32_t cmid[2];

            for (uint32_t k = 0u; k < 2u; k++) {
                uint16_t wk = w[k];
                uint16_t m_idx = (uint16_t)vcount++;
                mid[k] = m_idx;

                float dm = (s_58e5b0_dist[wk] + ds) * f_half;
                s_58e5b0_dist[m_idx] = dm;

                const float *pw = s_58e5b0_pos[wk];
                float mx = (ps[0] + pw[0]) * f_half;
                float my = (pw[1] + ps[1]) * f_half;
                float mz = (pw[2] + ps[2]) * f_half;
                uint32_t vw_va = 0x07B0D298u + (uint32_t)wk * 0x1Cu;
                uint32_t vm_va = 0x07B0D298u + (uint32_t)m_idx * 0x1Cu;
                rt_fast_wrf32(vm_va + 0x00u, mx);
                rt_fast_wrf32(vm_va + 0x04u, my);
                rt_fast_wrf32(vm_va + 0x08u, mz);

                hle_58e5b0_call_surface(c, call_sp, fn_surf, vm_va + 0x08u, vm_va + 0x18u, vm_va + 0x0Cu,
                                        mx - pos_x, my - pos_y, neg_z, dm);
                cmid[k] = hle_58e380_inline(vs_va, vm_va, vw_va, s_58e5b0_pos[m_idx],
                                            morph[edge_id[k]], scale, f_one, f_half,
                                            m00, m01, m02, m10, m11, m12, m20, m21, m22,
                                            z_near, fx_lim, fy_lim);
                s_58e5b0_clip[m_idx] = cmid[k];
            }

            uint32_t cl_s  = s_58e5b0_clip[v_shared];
            uint32_t cl_w0 = s_58e5b0_clip[w[0]];
            uint32_t cl_w1 = s_58e5b0_clip[w[1]];
            uint32_t cm01  = cmid[0] & cmid[1];
            if ((cm01 & cl_s) == 0u) {
                uint16_t *t = &s_58e5b0_tri[sp_tri * 3u];
                t[0] = v_shared; t[1] = mid[1]; t[2] = mid[0]; sp_tri++;
            }
            if ((cm01 & cl_w1) == 0u) {
                uint16_t *t = &s_58e5b0_tri[sp_tri * 3u];
                t[0] = mid[0]; t[1] = mid[1]; t[2] = w[1]; sp_tri++;
            }
            if ((cmid[0] & cl_w1 & cl_w0) == 0u) {
                uint16_t *t = &s_58e5b0_tri[sp_tri * 3u];
                t[0] = mid[0]; t[1] = w[1]; t[2] = w[0]; sp_tri++;
            }
        } else if (split_cnt == 3u) {
            uint16_t mid[3];
            uint32_t cmid[3];
            for (uint32_t k = 0u; k < 3u; k++) {
                uint32_t kn = (k == 2u) ? 0u : (k + 1u);
                uint16_t a = tv[k], b = tv[kn];
                uint16_t m_idx = (uint16_t)vcount++;
                mid[k] = m_idx;

                float dm = (s_58e5b0_dist[a] + s_58e5b0_dist[b]) * f_half;
                s_58e5b0_dist[m_idx] = dm;

                const float *pa = s_58e5b0_pos[a];
                const float *pb = s_58e5b0_pos[b];
                float mx = (pa[0] + pb[0]) * f_half;
                float my = (pa[1] + pb[1]) * f_half;
                float mz = (pa[2] + pb[2]) * f_half;
                uint32_t va_va = 0x07B0D298u + (uint32_t)a * 0x1Cu;
                uint32_t vb_va = 0x07B0D298u + (uint32_t)b * 0x1Cu;
                uint32_t vm_va = 0x07B0D298u + (uint32_t)m_idx * 0x1Cu;
                rt_fast_wrf32(vm_va + 0x00u, mx);
                rt_fast_wrf32(vm_va + 0x04u, my);
                rt_fast_wrf32(vm_va + 0x08u, mz);

                hle_58e5b0_call_surface(c, call_sp, fn_surf, vm_va + 0x08u, vm_va + 0x18u, vm_va + 0x0Cu,
                                        mx - pos_x, my - pos_y, neg_z, dm);
                cmid[k] = hle_58e380_inline(va_va, vm_va, vb_va, s_58e5b0_pos[m_idx],
                                            morph[k], scale, f_one, f_half,
                                            m00, m01, m02, m10, m11, m12, m20, m21, m22,
                                            z_near, fx_lim, fy_lim);
                s_58e5b0_clip[m_idx] = cmid[k];
            }

            if ((cmid[0] & cmid[1] & cmid[2]) == 0u) {
                uint16_t *t = &s_58e5b0_tri[sp_tri * 3u];
                t[0] = mid[0]; t[1] = mid[1]; t[2] = mid[2]; sp_tri++;
            }
            for (uint32_t k = 0u; k < 3u; k++) {
                uint32_t kp = (k == 0u) ? 2u : (k - 1u);
                if ((s_58e5b0_clip[tv[k]] & cmid[k] & cmid[kp]) == 0u) {
                    uint16_t *t = &s_58e5b0_tri[sp_tri * 3u];
                    t[0] = tv[k]; t[1] = mid[k]; t[2] = mid[kp]; sp_tri++;
                }
            }
        }
    }

    rt_fast_wr32(0x07AEFDACu, sp_tri);
    rt_fast_wr32(0x07AE9FD8u, vcount);
    rt_fast_wr32(0x07AEFDB0u, idx_cnt);

    ib_obj = rt_fast_rd32(0x07AEFDB4u);
    ib_vt  = rt_fast_rd32(ib_obj);
    rt_fast_wr32(call_sp + 0x00u, 0x0058F2E5u);
    rt_fast_wr32(call_sp + 0x04u, ib_obj);
    c->r[4] = call_sp;
    hle_call_guest(c, rt_fast_rd32(ib_vt + 0x30u));
    if (c->r[0] != 0u) goto done_58e5b0;

    uint32_t vb_obj    = rt_fast_rd32(0x07AE9FC4u);
    uint32_t vb_vt     = rt_fast_rd32(vb_obj);
    uint32_t vb_ptr_va = scratch + 0x24u;
    uint32_t vb_bytes  = vcount * 0x1Cu;
    rt_fast_wr32(call_sp + 0x00u, 0x0058F32Bu);
    rt_fast_wr32(call_sp + 0x04u, vb_obj);
    rt_fast_wr32(call_sp + 0x08u, 0u);
    rt_fast_wr32(call_sp + 0x0Cu, vb_bytes);
    rt_fast_wr32(call_sp + 0x10u, vb_ptr_va);
    rt_fast_wr32(call_sp + 0x14u, 0x2000u);
    c->r[4] = call_sp;
    hle_call_guest(c, rt_fast_rd32(vb_vt + 0x2Cu));
    if (c->r[0] != 0u) goto done_58e5b0;

    uint32_t vb_ptr = rt_fast_rd32(vb_ptr_va);
    rt_fast_memcpy_guest(vb_ptr, 0x07B0D298u, vb_bytes);

    vb_obj = rt_fast_rd32(0x07AE9FC4u);
    vb_vt  = rt_fast_rd32(vb_obj);
    rt_fast_wr32(call_sp + 0x00u, 0x0058F35Eu);
    rt_fast_wr32(call_sp + 0x04u, vb_obj);
    c->r[4] = call_sp;
    hle_call_guest(c, rt_fast_rd32(vb_vt + 0x30u));
    if (c->r[0] != 0u) goto done_58e5b0;

    if (idx_cnt == 0u) goto done_58e5b0;

    rt_fast_wr32(rt_fast_rd32(0x084B8304u) + 4u, 0xFFFFFFFFu);
    rt_fast_wr32(rt_fast_rd32(0x084B87B4u) + 4u, 0xFFFFFFFFu);
    uint32_t dev = rt_fast_rd32(0x0834E07Cu);
    uint32_t dvt = rt_fast_rd32(dev);
    uint32_t rs99 = (rt_fast_rd32(0x084B8324u) == 0u) ? 1u : 0u;
    rt_fast_wr32(call_sp + 0x00u, 0x0058F3C6u);
    rt_fast_wr32(call_sp + 0x04u, dev);
    rt_fast_wr32(call_sp + 0x08u, 0x99u);
    rt_fast_wr32(call_sp + 0x0Cu, rs99);
    c->r[4] = call_sp;
    hle_call_guest(c, rt_fast_rd32(dvt + 0xC8u));
    if (c->r[0] != 0u) goto done_58e5b0;

    const uint32_t sb_ptrs[4] = { 0x084B8304u, 0x084B8334u, 0x084B87B4u, 0x084B8294u };
    const uint32_t sb_vals[4] = { 0x07AE9FE0u, 0x07AE9FD4u, 0x07B73B38u, 0x084B87ACu };
    for (uint32_t i = 0u; i < 4u; i++) {
        uint32_t obj = rt_fast_rd32(sb_ptrs[i]);
        uint32_t val = rt_fast_rd32(sb_vals[i]);
        if (rt_fast_rd32(obj + 4u) != val) {
            rt_fast_wr32(obj + 4u, val);
            rt_fast_wr32(call_sp + 0x00u, 0x0058F426u);
            rt_fast_wr32(call_sp + 0x04u, 0u);
            c->r[4] = call_sp;
            hle_call_guest(c, rt_fast_rd32(obj + val * 4u + 0x14u));
        }
    }

    uint32_t c4_va   = scratch + 0x40u;
    uint32_t c5_va   = scratch + 0x50u;
    uint32_t c6_va   = scratch + 0x60u;
    uint32_t c7_va   = scratch + 0x70u;
    uint32_t c8_va   = scratch + 0x80u;
    uint32_t c9_va   = scratch + 0x90u;
    uint32_t c10_va  = scratch + 0xA0u;
    uint32_t c11_va  = scratch + 0xB0u;
    uint32_t c12_va  = scratch + 0xC0u;
    uint32_t c13_va  = scratch + 0xD0u;
    uint32_t c14_va  = scratch + 0xE0u;
    uint32_t c20_va  = scratch + 0xF0u;
    uint32_t c21_va  = scratch + 0x100u;
    uint32_t mat_s   = scratch + 0x120u;
    uint32_t mat_v   = scratch + 0x160u;
    uint32_t mat_p   = scratch + 0x1A0u;
    uint32_t mat_mvp = scratch + 0x1E0u;

    rt_fast_wr32(c5_va + 0u, 0u);
    rt_fast_wr32(c5_va + 4u, 0x3F000000u);
    rt_fast_wr32(c5_va + 8u, 0x3F800000u);
    rt_fast_wr32(c5_va + 12u, 0x40000000u);

    float f38 = rt_fast_rdf32(arg0 + 0x38u);
    rt_fast_wrf32(c6_va + 0u, (mode > 0) ? (-f38) : (f38 + f_one));
    rt_fast_wr32(c6_va + 4u, 0u); rt_fast_wr32(c6_va + 8u, 0u); rt_fast_wr32(c6_va + 12u, 0u);

    rt_fast_wr32(c7_va + 0u, rt_fast_rd32(arg0 + 0x10u));
    rt_fast_wr32(c7_va + 4u, rt_fast_rd32(arg0 + 0x14u));
    rt_fast_wr32(c7_va + 8u, rt_fast_rd32(arg0 + 0x18u));
    rt_fast_wr32(c7_va + 12u, 0u);

    uint32_t u30 = rt_fast_rd32(arg0 + 0x30u);
    rt_fast_wr32(c11_va + 0u, u30); rt_fast_wr32(c11_va + 4u, u30);
    rt_fast_wr32(c11_va + 8u, 0u);  rt_fast_wr32(c11_va + 12u, 0u);

    rt_fast_wr32(c12_va + 0u, 0x3F000000u); rt_fast_wr32(c12_va + 4u, 0x3F000000u);
    rt_fast_wr32(c12_va + 8u, 0u);          rt_fast_wr32(c12_va + 12u, 0x3F800000u);

    uint32_t u2c = rt_fast_rd32(arg0 + 0x2Cu);
    rt_fast_wr32(c13_va + 0u, u2c); rt_fast_wr32(c13_va + 4u, u2c);
    rt_fast_wr32(c13_va + 8u, 0u);  rt_fast_wr32(c13_va + 12u, 0x3F800000u);

    rt_fast_wr32(c14_va + 0u, 0x3CA6D91Du);
    rt_fast_wr32(c14_va + 4u, 0x3F7AC937u);
    rt_fast_wr32(c14_va + 8u, rt_fast_rd32(arg0 + 0x3Cu));
    rt_fast_wr32(c14_va + 12u, 0x3F800000u);

    for (uint32_t i = 0u; i < 16u; i++) rt_fast_wr32(mat_s + i * 4u, 0u);
    uint32_t ws = rt_fast_rd32(0x084B8310u);
    rt_fast_wr32(mat_s + 0x00u, ws);
    rt_fast_wr32(mat_s + 0x14u, ws);
    rt_fast_wr32(mat_s + 0x28u, ws);
    rt_fast_wr32(mat_s + 0x3Cu, 0x3F800000u);

    dev = rt_fast_rd32(0x0834E07Cu); dvt = rt_fast_rd32(dev);
    rt_fast_wr32(call_sp + 0x00u, 0x0058F5FEu);
    rt_fast_wr32(call_sp + 0x04u, dev);
    rt_fast_wr32(call_sp + 0x08u, 2u);
    rt_fast_wr32(call_sp + 0x0Cu, mat_v);
    c->r[4] = call_sp;
    hle_call_guest(c, rt_fast_rd32(dvt + 0x98u));
    if (c->r[0] != 0u) goto done_58e5b0;

    dev = rt_fast_rd32(0x0834E07Cu); dvt = rt_fast_rd32(dev);
    rt_fast_wr32(call_sp + 0x00u, 0x0058F65Du);
    rt_fast_wr32(call_sp + 0x04u, dev);
    rt_fast_wr32(call_sp + 0x08u, 3u);
    rt_fast_wr32(call_sp + 0x0Cu, mat_p);
    c->r[4] = call_sp;
    hle_call_guest(c, rt_fast_rd32(dvt + 0x98u));
    if (c->r[0] != 0u) goto done_58e5b0;

    if (hle_58e5b0_set_vs_const(c, call_sp, 15u, mat_v, 4u) != 0u) goto done_58e5b0;

    float ms[16], mv[16], mp[16], tmp1[16], tmp2[16];
    for (uint32_t i = 0u; i < 16u; i++) {
        ms[i] = rt_fast_rdf32(mat_s + i * 4u);
        mv[i] = rt_fast_rdf32(mat_v + i * 4u);
        mp[i] = rt_fast_rdf32(mat_p + i * 4u);
    }
    for (int r = 0; r < 4; r++) {
        for (int col = 0; col < 4; col++) {
            tmp1[r*4+col] = ms[r*4+0]*mv[0*4+col] + ms[r*4+1]*mv[1*4+col]
                          + ms[r*4+2]*mv[2*4+col] + ms[r*4+3]*mv[3*4+col];
        }
    }
    for (int r = 0; r < 4; r++) {
        for (int col = 0; col < 4; col++) {
            tmp2[r*4+col] = tmp1[r*4+0]*mp[0*4+col] + tmp1[r*4+1]*mp[1*4+col]
                          + tmp1[r*4+2]*mp[2*4+col] + tmp1[r*4+3]*mp[3*4+col];
        }
    }
    for (int r = 0; r < 4; r++) {
        for (int col = 0; col < 4; col++) {
            rt_fast_wrf32(mat_mvp + (uint32_t)(r * 4 + col) * 4u, tmp2[col * 4 + r]);
        }
    }

    float fscale = rt_fast_rdf32(0x0834DCBCu);
    rt_fast_wrf32(c4_va + 0u,  tmp2[0*4+3] * fscale);
    rt_fast_wrf32(c4_va + 4u,  tmp2[1*4+3] * fscale);
    rt_fast_wrf32(c4_va + 8u,  tmp2[2*4+3] * fscale);
    rt_fast_wrf32(c4_va + 12u, tmp2[3*4+3] * fscale);

    if (hle_58e5b0_set_vs_const(c, call_sp, 0u, mat_mvp, 4u) != 0u) goto done_58e5b0;
    if (hle_58e5b0_set_vs_const(c, call_sp, 4u, c4_va, 1u) != 0u) goto done_58e5b0;
    if (hle_58e5b0_set_vs_const(c, call_sp, 5u, c5_va, 1u) != 0u) goto done_58e5b0;
    if (hle_58e5b0_set_vs_const(c, call_sp, 6u, c6_va, 1u) != 0u) goto done_58e5b0;
    if (hle_58e5b0_set_vs_const(c, call_sp, 7u, c7_va, 1u) != 0u) goto done_58e5b0;

    uint32_t light = rt_fast_rd32(0x07BDC254u);
    if (light != 0u) {
        rt_fast_wr32(c8_va + 0u, rt_fast_rd32(light + 0x00u));
        rt_fast_wr32(c8_va + 4u, rt_fast_rd32(light + 0x04u));
        rt_fast_wr32(c8_va + 8u, rt_fast_rd32(light + 0x08u));
        rt_fast_wr32(c8_va + 12u, 0u);
        rt_fast_wr32(c9_va + 0u, rt_fast_rd32(light + 0x0Cu));
        rt_fast_wr32(c9_va + 4u, rt_fast_rd32(light + 0x10u));
        rt_fast_wr32(c9_va + 8u, rt_fast_rd32(light + 0x14u));
        rt_fast_wr32(c9_va + 12u, 0u);
        uint32_t p8 = rt_fast_rd32(arg0 + 8u);
        rt_fast_wr32(c20_va + 0u, rt_fast_rd32(p8 + 0u));
        rt_fast_wr32(c20_va + 4u, rt_fast_rd32(p8 + 4u));
        rt_fast_wr32(c20_va + 8u, rt_fast_rd32(p8 + 8u));
        rt_fast_wr32(c20_va + 12u, 0u);
        uint32_t p12 = rt_fast_rd32(arg0 + 12u);
        rt_fast_wr32(c21_va + 0u, rt_fast_rd32(p12 + 0u));
        rt_fast_wr32(c21_va + 4u, rt_fast_rd32(p12 + 4u));
        rt_fast_wr32(c21_va + 8u, rt_fast_rd32(p12 + 8u));
        rt_fast_wr32(c21_va + 12u, 0u);
        if (hle_58e5b0_set_vs_const(c, call_sp, 8u, c8_va, 1u) != 0u) goto done_58e5b0;
        if (hle_58e5b0_set_vs_const(c, call_sp, 9u, c9_va, 1u) != 0u) goto done_58e5b0;
        if (hle_58e5b0_set_vs_const(c, call_sp, 0x14u, c20_va, 1u) != 0u) goto done_58e5b0;
        if (hle_58e5b0_set_vs_const(c, call_sp, 0x15u, c21_va, 1u) != 0u) goto done_58e5b0;
    } else {
        rt_fast_wr32(c8_va + 0u, 0u); rt_fast_wr32(c8_va + 4u, 0u);
        rt_fast_wr32(c8_va + 8u, 0u); rt_fast_wr32(c8_va + 12u, 0u);
        if (hle_58e5b0_set_vs_const(c, call_sp, 8u, c8_va, 1u) != 0u) goto done_58e5b0;
        if (hle_58e5b0_set_vs_const(c, call_sp, 9u, c8_va, 1u) != 0u) goto done_58e5b0;
    }

    rt_fast_wr32(c10_va + 0u, rt_fast_rd32(0x085EA3ACu));
    rt_fast_wr32(c10_va + 4u, rt_fast_rd32(0x085EA3B0u));
    rt_fast_wr32(c10_va + 8u, rt_fast_rd32(0x085EA3B4u));
    rt_fast_wr32(c10_va + 12u, 0u);
    if (hle_58e5b0_set_vs_const(c, call_sp, 10u, c10_va, 1u) != 0u) goto done_58e5b0;
    if (hle_58e5b0_set_vs_const(c, call_sp, 11u, c11_va, 1u) != 0u) goto done_58e5b0;
    if (hle_58e5b0_set_vs_const(c, call_sp, 12u, c12_va, 1u) != 0u) goto done_58e5b0;
    if (hle_58e5b0_set_vs_const(c, call_sp, 13u, c13_va, 1u) != 0u) goto done_58e5b0;
    if (hle_58e5b0_set_vs_const(c, call_sp, 14u, c14_va, 1u) != 0u) goto done_58e5b0;

    if (rt_fast_rd32(0x07AE9FCCu) == 0u) {
        for (uint32_t s = 0u; s < 2u; s++) {
            uint32_t tx = rt_fast_rd32(arg0 + 0x44u + s * 4u);
            c->r[0] = tx ? rt_fast_rd32(tx + 0x24u) : 0u;
            c->r[1] = s;
            rt_fast_wr32(call_sp + 0x00u, 0x0058FDD5u);
            c->r[4] = call_sp;
            hle_call_guest(c, 0x00450500u);
        }
    } else {
        uint32_t p4 = rt_fast_rd32(arg0 + 4u);
        c->r[0] = rt_fast_rd32(p4);
        c->r[1] = 0u;
        rt_fast_wr32(call_sp + 0x00u, 0x0058FDECu);
        c->r[4] = call_sp;
        hle_call_guest(c, 0x00450500u);
    }

    c->r[0] = 0u; c->r[1] = 0x1Cu; c->r[2] = rt_fast_rd32(0x07AE9FC4u);
    rt_fast_wr32(call_sp + 0x00u, 0x0058FDFEu);
    c->r[4] = call_sp;
    hle_call_guest(c, 0x00450490u);

    c->r[0] = 0u; c->r[1] = rt_fast_rd32(0x07AEFDB4u);
    rt_fast_wr32(call_sp + 0x00u, 0x0058FE0Bu);
    c->r[4] = call_sp;
    hle_call_guest(c, 0x004504C0u);

    c->r[0] = rt_fast_rd32(0x07AEFDC0u + vs_idx * 4u);
    rt_fast_wr32(call_sp + 0x00u, 0x0058FE1Eu);
    c->r[4] = call_sp;
    hle_call_guest(c, 0x004504E0u);

    c->r[2] = (uint32_t)((int32_t)idx_cnt / 3);
    rt_fast_wr32(call_sp + 0x00u, 0x0058FE43u);
    rt_fast_wr32(call_sp + 0x04u, 4u);
    rt_fast_wr32(call_sp + 0x08u, 0u);
    rt_fast_wr32(call_sp + 0x0Cu, vcount);
    rt_fast_wr32(call_sp + 0x10u, 0u);
    c->r[4] = call_sp;
    hle_call_guest(c, 0x00450530u);

    dev = rt_fast_rd32(0x0834E07Cu); dvt = rt_fast_rd32(dev);
    rt_fast_wr32(call_sp + 0x00u, 0x0058FE5Bu);
    rt_fast_wr32(call_sp + 0x04u, dev);
    rt_fast_wr32(call_sp + 0x08u, 0x99u);
    rt_fast_wr32(call_sp + 0x0Cu, 0u);
    c->r[4] = call_sp;
    hle_call_guest(c, rt_fast_rd32(dvt + 0xC8u));

done_58e5b0:
    if (g_hle_58E5B0_hits == 0u)
        igi2_logf("HLE", "0x0058E5B0 native C quadtree tessellator+render active! (v38, v=%u i=%u)",
                  (unsigned)rt_fast_rd32(0x07AE9FD8u), (unsigned)rt_fast_rd32(0x07AEFDB0u));
    g_hle_58E5B0_hits++;
    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}



/* v38: Native C HLE for 0x004C3EE0 (#6, 3.2ms self / 7.7ms incl) */
static uint32_t g_hle_4C3EE0_hits = 0u;
static void hle_004C3EE0(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];
    uint32_t obj       = rt_fast_rd32(orig_esp + 4u);

    if (rt_fast_rd8(obj + 0x3F8u) == 0u) {
        uint32_t dst0 = obj + 0x200u;
        uint32_t src0 = obj + 0x2FCu;
        for (uint32_t i = 0u; i < 0x3Fu; i++) {
            rt_fast_wr32(dst0 + i * 4u, rt_fast_rd32(src0 + i * 4u));
        }
        uint32_t p_arg1 = rt_fast_rd32(orig_esp + 8u);
        uint32_t src1   = rt_fast_rd32(p_arg1);
        for (uint32_t i = 0u; i < 0x3Fu; i++) {
            rt_fast_wr32(src0 + i * 4u, rt_fast_rd32(src1 + i * 4u));
        }
    }

    uint32_t sp = (orig_esp - 0x20u) & ~7u;
    rt_fast_wr32(sp + 0u, 0x004C3F1Bu);
    rt_fast_wr32(sp + 4u, obj);
    c->r[4] = sp;
    hle_call_guest(c, 0x004AC350u);

    if (g_hle_4C3EE0_hits == 0u)
        igi2_logf("HLE", "0x004C3EE0 native C state-copy+update active! (v38)");
    g_hle_4C3EE0_hits++;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

/* v38: Native C HLE for 0x0055A790 (#9, 2.6ms self / 4.0ms incl, calls=227) */
static uint32_t g_hle_55A790_hits = 0u;
static void hle_0055A790(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_esi = c->r[6];
    uint32_t arg0      = rt_fast_rd32(orig_esp + 4u);
    uint32_t node      = rt_fast_rd32(arg0 + 8u);

    if (node != 0u && rt_fast_rd32(node) != 0u) {
        uint32_t sp    = (orig_esp - 0x20u) & ~7u;
        uint32_t depth = rt_fast_rd32(0x0849C7C0u);
        while (node != 0u) {
            uint32_t nxt = rt_fast_rd32(node);
            uint32_t push_nxt = (nxt != 0u && rt_fast_rd32(nxt) != 0u) ? nxt : 0u;
            rt_fast_wr32(0x0849C7E0u + depth * 4u, push_nxt);
            int32_t  pass_idx = (int32_t)rt_fast_rd32(0x006B0850u);
            uint32_t type_id  = (uint32_t)rt_fast_rd16(node + 0x24u);
            uint32_t fn       = rt_fast_rd32(0x08396DC0u + (uint32_t)(pass_idx * 0x1FF + (int32_t)type_id) * 4u);
            depth++;
            rt_fast_wr32(0x0849C7C0u, depth);
            if (fn != 0u) {
                rt_fast_wr32(sp + 0u, 0x0055A7E7u);
                rt_fast_wr32(sp + 4u, node);
                c->r[4] = sp;
                hle_call_guest(c, fn);
                depth = rt_fast_rd32(0x0849C7C0u);
            }
            node = rt_fast_rd32(0x0849C7DCu + depth * 4u);
            depth--;
            rt_fast_wr32(0x0849C7C0u, depth);
        }
    }

    if (g_hle_55A790_hits == 0u)
        igi2_logf("HLE", "0x0055A790 native C child-list dispatcher active! (v38)");
    g_hle_55A790_hits++;
    c->r[6] = saved_esi;
    c->r[4] = orig_esp + 4u;
}

/* v38: Native C HLE for 0x0055A810 (companion 2-arg render-pass child-list dispatcher) */
static uint32_t g_hle_55A810_hits = 0u;
static void hle_0055A810(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];
    uint32_t arg0      = rt_fast_rd32(orig_esp + 4u);
    uint32_t arg1      = rt_fast_rd32(orig_esp + 8u);
    uint32_t node      = rt_fast_rd32(arg0 + 8u);

    if (node != 0u && rt_fast_rd32(node) != 0u) {
        uint32_t sp    = (orig_esp - 0x20u) & ~7u;
        uint32_t depth = rt_fast_rd32(0x0849C7C0u);
        while (node != 0u) {
            uint32_t nxt = rt_fast_rd32(node);
            uint32_t push_nxt = (nxt != 0u && rt_fast_rd32(nxt) != 0u) ? nxt : 0u;
            rt_fast_wr32(0x0849C7E0u + depth * 4u, push_nxt);
            int32_t  pass_idx = (int32_t)(int16_t)rt_fast_rd16(0x006B0914u);
            uint32_t type_id  = (uint32_t)rt_fast_rd16(node + 0x24u);
            uint32_t fn       = rt_fast_rd32(0x08396DC0u + (uint32_t)(pass_idx * 0x1FF + (int32_t)type_id) * 4u);
            depth++;
            rt_fast_wr32(0x0849C7C0u, depth);
            if (fn != 0u) {
                rt_fast_wr32(sp + 0u, 0x0055A872u);
                rt_fast_wr32(sp + 4u, node);
                rt_fast_wr32(sp + 8u, arg1);
                c->r[4] = sp;
                hle_call_guest(c, fn);
                depth = rt_fast_rd32(0x0849C7C0u);
            }
            node = rt_fast_rd32(0x0849C7DCu + depth * 4u);
            depth--;
            rt_fast_wr32(0x0849C7C0u, depth);
        }
    }

    if (g_hle_55A810_hits == 0u)
        igi2_logf("HLE", "0x0055A810 native C render child-list dispatcher active! (v38)");
    g_hle_55A810_hits++;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

/* v42: Native C HLE for 0x00564B30 (#2, 11.4ms self / 12.9ms incl, skinned/LOD mesh renderer) */
static uint32_t g_hle_564B30_hits = 0u;
static inline void hle_564b30_apply_sb(Ctx *c, uint32_t sp, uint32_t sb_ptr_va, uint32_t sv) {
    uint32_t sb = rt_fast_rd32(sb_ptr_va);
    if (rt_fast_rd32(sb + 4u) != sv) {
        rt_fast_wr32(sb + 4u, sv);
        rt_fast_wr32(sp + 0x00u, 0x00564F49u);
        rt_fast_wr32(sp + 0x04u, 0u);
        c->r[4] = sp;
        hle_call_guest(c, rt_fast_rd32(sb + sv * 4u + 0x14u));
    }
}
static inline void hle_564b30_set_rs(Ctx *c, uint32_t sp, uint32_t state, uint32_t val) {
    uint32_t dev = rt_fast_rd32(0x0834E07Cu);
    uint32_t vt  = rt_fast_rd32(dev);
    rt_fast_wr32(sp + 0x00u, 0x00565107u);
    rt_fast_wr32(sp + 0x04u, dev);
    rt_fast_wr32(sp + 0x08u, state);
    rt_fast_wr32(sp + 0x0Cu, val);
    c->r[4] = sp;
    hle_call_guest(c, rt_fast_rd32(vt + 0xC8u));
}
static void hle_00564B30(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_ebx = c->r[3];
    uint32_t saved_ebp = c->r[5];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    uint32_t arg0     = rt_fast_rd32(orig_esp + 4u);
    uint32_t obj      = rt_fast_rd32(arg0);
    uint32_t mesh_hdr = rt_fast_rd32(obj + 0x74u);

    uint32_t scratch = (orig_esp - 0x300u) & ~0xFu;
    uint32_t call_sp = scratch - 0x60u;

    if (mesh_hdr == 0u) {
        rt_fast_wr32(call_sp + 0x00u, 0x00564B55u);
        rt_fast_wr32(call_sp + 0x04u, arg0);
        c->r[0] = arg0;
        c->r[3] = 0u;
        c->r[5] = obj;
        c->r[6] = 0u;
        c->r[4] = call_sp;
        hle_call_guest(c, 0x00563B90u);
        goto done_564b30;
    }

    uint32_t vis_flag_va = scratch + 0x00u;
    uint32_t vis_flag = 0u;
    if (rt_fast_rd32(arg0 + 0x14u) == 0u && rt_fast_rd32(obj + 0x11Cu) != 0u) {
        rt_fast_wr32(call_sp + 0x00u, 0x00564B7Bu);
        rt_fast_wr32(call_sp + 0x04u, vis_flag_va);
        c->r[1] = obj;
        c->r[5] = obj;
        c->r[4] = call_sp;
        hle_00580AA0(c);
        if (c->r[0] != 0u) {
            goto done_564b30;
        }
        vis_flag = rt_fast_rd32(vis_flag_va);
    }

    /* LOD selection: 0x0059DAF0(ecx = obj) */
    rt_fast_wr32(call_sp + 0x00u, 0x00564B93u);
    c->r[1] = obj;
    c->r[5] = obj;
    c->r[4] = call_sp;
    hle_call_guest(c, 0x0059DAF0u);
    int32_t lod_idx = (int32_t)c->r[0];

    float f_lod_bias = rt_fast_rdf32(0x07AE9C6Cu);
    float f_zero     = rt_fast_rdf32(0x006A6AB0u);
    if (f_lod_bias != f_zero && rt_fast_rd32(0x0072957Cu) == 0u) {
        float f_half = rt_fast_rdf32(0x006A6AB8u);
        int32_t max_lod = (int32_t)(int16_t)rt_fast_rd16(mesh_hdr + 0x3Cu) - 1;
        int32_t cap = (f_lod_bias < f_half) ? 1 : 2;
        int32_t lim = (max_lod > cap) ? cap : max_lod;
        if (lod_idx <= lim) {
            lod_idx = lim;
        }
    }

    uint32_t obj_11c = rt_fast_rd32(obj + 0x11Cu);
    if (obj_11c == 0u) {
        lod_idx = 0;
    } else if (lod_idx == -1) {
        goto done_564b30;
    }

    uint32_t saved_cam_va = scratch + 0x1C0u; /* 0xA8 bytes */
    uint32_t new_cam_va   = scratch + 0x110u; /* 0xA8 bytes */
    if (obj_11c == 0u) {
        rt_fast_memcpy_guest(saved_cam_va, 0x08624EC0u, 0xA8u);
        rt_fast_memcpy_guest(new_cam_va, saved_cam_va, 0xA8u);
        float num   = (float)(int32_t)rt_fast_rd32(0x0834F7A8u) * rt_fast_rdf32(0x006A6AE8u);
        float den   = (float)(int32_t)rt_fast_rd32(0x0834F7A4u) * rt_fast_rdf32(0x006A6B08u);
        float ratio = num / den;
        float v40   = rt_fast_rdf32(0x085EA330u);
        float v44   = (v40 * rt_fast_rdf32(0x084B9E84u)) / (ratio * rt_fast_rdf32(0x084B9E80u));
        float v48   = rt_fast_rdf32(0x084B9E88u) / v40;
        float v4c   = ratio * v48;
        rt_fast_wrf32(new_cam_va + 0x40u, v40);
        rt_fast_wrf32(new_cam_va + 0x44u, v44);
        rt_fast_wrf32(new_cam_va + 0x48u, v48);
        rt_fast_wrf32(new_cam_va + 0x4Cu, v4c);
        rt_fast_wr32(new_cam_va + 0x60u, 0u);
        rt_fast_wr32(call_sp + 0x00u, 0x00564CD6u);
        c->r[0] = new_cam_va;
        c->r[4] = call_sp;
        hle_call_guest(c, 0x005A0D40u);
    }

    uint32_t lod_ptr = rt_fast_rd32(mesh_hdr + (uint32_t)lod_idx * 4u);
    uint32_t lod_c   = rt_fast_rd32(lod_ptr + 0x0Cu);
    uint32_t submesh = rt_fast_rd32(lod_c + 0x0Cu);

    double dx = rt_fast_rdf64(obj + 0x28u) - rt_fast_rdf64(0x08624EE8u);
    double dy = rt_fast_rdf64(obj + 0x30u) - rt_fast_rdf64(0x08624EF0u);
    double dz = rt_fast_rdf64(obj + 0x38u) - rt_fast_rdf64(0x08624EF8u);
    float fdx = (float)dx, fdy = (float)dy, fdz = (float)dz;
    float wscale = rt_fast_rdf32(0x084B8310u);

    uint32_t pos_va = scratch + 0x10u; /* 12 bytes */
    uint32_t rot_va = scratch + 0x20u; /* 40 bytes */
    uint32_t mat_va = scratch + 0x60u; /* 64 bytes */
    uint32_t d3d_mat_va = scratch + 0xA0u; /* 68 bytes */

    float pos0 = wscale * fdx;
    float pos1 = wscale * fdy;
    float pos2 = wscale * fdz;
    rt_fast_wrf32(pos_va + 0x00u, pos0);
    rt_fast_wrf32(pos_va + 0x04u, pos1);
    rt_fast_wrf32(pos_va + 0x08u, pos2);

    float rot[9];
    for (uint32_t i = 0u; i < 9u; i++) {
        rot[i] = rt_fast_rdf32(obj + 0x7Cu + i * 4u);
        rt_fast_wrf32(rot_va + i * 4u, rot[i] * wscale);
    }
    rt_fast_wr32(rot_va + 0x24u, rt_fast_rd32(obj + 0xA0u));

    float c0 = rt_fast_rdf32(0x08624ED8u);
    float c1 = rt_fast_rdf32(0x08624EDCu);
    float c2 = rt_fast_rdf32(0x08624EE0u);
    float fwd0 = c2 * rot[6] + c1 * rot[3] + c0 * rot[0];
    float fwd1 = c2 * rot[7] + c1 * rot[4] + c0 * rot[1];
    float fwd2 = c2 * rot[8] + c1 * rot[5] + c0 * rot[2];
    float base_depth = fdz * c2 + fdy * c1 + fdx * c0;

    /* Build 4x4 matrix via 0x0044FC50(eax=mat_va, ecx=rot_va, edx=pos_va) */
    rt_fast_wr32(call_sp + 0x00u, 0x00564E8Bu);
    c->r[0] = mat_va;
    c->r[1] = rot_va;
    c->r[2] = pos_va;
    c->r[4] = call_sp;
    hle_call_guest(c, 0x0044FC50u);

    /* IDirect3DDevice8::SetTransform(D3DTS_WORLD=0x100, mat_va) */
    {
        uint32_t dev = rt_fast_rd32(0x0834E07Cu);
        uint32_t vt  = rt_fast_rd32(dev);
        rt_fast_wr32(call_sp + 0x00u, 0x00564EA6u);
        rt_fast_wr32(call_sp + 0x04u, dev);
        rt_fast_wr32(call_sp + 0x08u, 0x100u);
        rt_fast_wr32(call_sp + 0x0Cu, mat_va);
        c->r[4] = call_sp;
        hle_call_guest(c, rt_fast_rd32(vt + 0x94u));
    }

    /* Lighting setup: 0x0055EAF0(ecx = obj + 0x28, stack0 = [submesh + 0x3C]) */
    rt_fast_wr32(call_sp + 0x00u, 0x00564EB2u);
    rt_fast_wr32(call_sp + 0x04u, rt_fast_rd32(submesh + 0x3Cu));
    c->r[1] = obj + 0x28u;
    c->r[4] = call_sp;
    hle_call_guest(c, 0x0055EAF0u);

    if (rt_fast_rd32(submesh + 0x20u) != 1u) {
        goto restore_cam_564b30;
    }

    uint32_t geom    = rt_fast_rd32(submesh + 0x24u);
    uint32_t mat_cnt = rt_fast_rd32(geom + 0x08u);
    uint32_t mat_ptr = rt_fast_rd32(geom + 0x20u);
    uint32_t mat_end = mat_ptr + (mat_cnt << 5);
    if (mat_cnt == 0u) {
        goto done_564b30;
    }

    uint32_t vb_handle;
    if (lod_idx > 0 && rt_fast_rd32(0x0073D238u) != 0u) {
        rt_fast_wr32(call_sp + 0x00u, 0x00564F05u);
        rt_fast_wr32(call_sp + 0x04u, mesh_hdr);
        rt_fast_wr32(call_sp + 0x08u, obj);
        rt_fast_wr32(call_sp + 0x0Cu, (uint32_t)lod_idx);
        c->r[1] = geom;
        c->r[4] = call_sp;
        hle_call_guest(c, 0x00560490u);
        vb_handle = c->r[0];
    } else {
        uint32_t sm_ac = rt_fast_rd32(submesh + 0xACu);
        rt_fast_wr32(call_sp + 0x00u, 0x00564F20u);
        rt_fast_wr32(call_sp + 0x04u, sm_ac);
        rt_fast_wr32(call_sp + 0x08u, obj);
        c->r[0] = geom;
        c->r[1] = sm_ac;
        c->r[4] = call_sp;
        hle_call_guest(c, 0x0055F8B0u);
        uint32_t r_f8b0 = c->r[0];

        rt_fast_wr32(call_sp + 0x00u, 0x00564F29u);
        rt_fast_wr32(call_sp + 0x04u, r_f8b0);
        rt_fast_wr32(call_sp + 0x08u, mesh_hdr);
        rt_fast_wr32(call_sp + 0x0Cu, obj);
        rt_fast_wr32(call_sp + 0x10u, (uint32_t)lod_idx);
        c->r[4] = call_sp;
        hle_0055FB50(c);
        vb_handle = c->r[0];
    }

    /* State blocks */
    hle_564b30_apply_sb(c, call_sp, 0x084B8334u, rt_fast_rd32(0x084D5A20u));
    hle_564b30_apply_sb(c, call_sp, 0x084B8294u,
                        vis_flag ? rt_fast_rd32(0x084B832Cu) : rt_fast_rd32(0x084B87ACu));
    hle_564b30_apply_sb(c, call_sp, 0x084B87B4u,
                        lod_idx ? rt_fast_rd32(0x084D5A34u) : rt_fast_rd32(0x084D5A40u));

    /* SetMaterial (Diffuse RGB=1.0, Ambient RGB=1.0, rest 0) */
    for (uint32_t i = 0u; i < 17u; i++) {
        rt_fast_wr32(d3d_mat_va + i * 4u, 0u);
    }
    rt_fast_wr32(d3d_mat_va + 0x00u, 0x3F800000u);
    rt_fast_wr32(d3d_mat_va + 0x04u, 0x3F800000u);
    rt_fast_wr32(d3d_mat_va + 0x08u, 0x3F800000u);
    rt_fast_wr32(d3d_mat_va + 0x10u, 0x3F800000u);
    rt_fast_wr32(d3d_mat_va + 0x14u, 0x3F800000u);
    rt_fast_wr32(d3d_mat_va + 0x18u, 0x3F800000u);
    {
        uint32_t dev = rt_fast_rd32(0x0834E07Cu);
        uint32_t vt  = rt_fast_rd32(dev);
        rt_fast_wr32(call_sp + 0x00u, 0x00565033u);
        rt_fast_wr32(call_sp + 0x04u, dev);
        rt_fast_wr32(call_sp + 0x08u, d3d_mat_va);
        c->r[4] = call_sp;
        hle_call_guest(c, rt_fast_rd32(vt + 0xA8u));
    }

    /* Stream/shader wrappers: 0x450490, 0x4504E0, 0x4504C0 */
    {
        uint32_t a4e0;
        rt_fast_wr32(call_sp + 0x00u, 0x0056504Au);
        c->r[0] = 0u;
        if (lod_idx == 0) {
            c->r[1] = rt_fast_rd32(0x084B82FCu);
            c->r[2] = rt_fast_rd32(0x084B82F0u);
            a4e0    = rt_fast_rd32(0x084B8300u);
        } else {
            c->r[1] = rt_fast_rd32(0x084B82ACu);
            c->r[2] = rt_fast_rd32(0x084B82A0u);
            a4e0    = rt_fast_rd32(0x084B82B0u);
        }
        c->r[4] = call_sp;
        hle_call_guest(c, 0x00450490u);

        rt_fast_wr32(call_sp + 0x00u, 0x0056506Cu);
        c->r[0] = a4e0;
        c->r[4] = call_sp;
        hle_call_guest(c, 0x004504E0u);

        uint32_t g24 = rt_fast_rd32(geom + 0x24u);
        rt_fast_wr32(call_sp + 0x00u, 0x0056507Eu);
        c->r[0] = vb_handle;
        c->r[1] = rt_fast_rd32(g24);
        c->r[2] = geom;
        c->r[4] = call_sp;
        hle_call_guest(c, 0x004504C0u);
    }

    if (rt_fast_rd32(0x0834DCD4u) != 0u && rt_fast_rd32(0x006B12E8u) != 0u) {
        /* Special thermal/overlay pass */
        float ws = rt_fast_rdf32(0x084B8310u);
        float f1 = ws * rt_fast_rdf32(0x006A7044u);
        float f2 = ws * rt_fast_rdf32(0x006A6CECu);
        hle_564b30_set_rs(c, call_sp, 0x1Cu, 0u);

        rt_fast_wr32(call_sp + 0x00u, 0x005650D6u);
        c->r[0] = rt_fast_rd32(0x006B1310u);
        c->r[1] = 0u;
        c->r[4] = call_sp;
        hle_call_guest(c, 0x00450500u);

        hle_564b30_apply_sb(c, call_sp, 0x084B8304u, rt_fast_rd32(0x084D5A38u));
        hle_564b30_set_rs(c, call_sp, 0x3Cu, 0x80FFFFFFu);
        hle_564b30_set_rs(c, call_sp, 0x8Fu, 1u);

        uint32_t sm64 = rt_fast_rd32(submesh + 0x64u);
        uint32_t sm60 = rt_fast_rd32(submesh + 0x60u);
        rt_fast_wr32(call_sp + 0x00u, 0x0056512Eu);
        rt_fast_wr32(call_sp + 0x04u, 4u);
        rt_fast_wr32(call_sp + 0x08u, 0u);
        rt_fast_wr32(call_sp + 0x0Cu, sm64);
        rt_fast_wr32(call_sp + 0x10u, 0u);
        c->r[0] = sm64;
        c->r[2] = sm60;
        c->r[4] = call_sp;
        hle_call_guest(c, 0x00450530u);

        float len = sqrtf(pos0 * pos0 + pos1 * pos1 + pos2 * pos2);
        float k;
        if (len < f2) {
            k = rt_fast_rdf32(0x006A6AA8u);
        } else {
            if (len < f2 + f1) {
                f1 = len - f2;
            }
            k = (len - f1) / len;
        }
        rt_fast_wrf32(pos_va + 0x00u, pos0 * k);
        rt_fast_wrf32(pos_va + 0x04u, pos1 * k);
        rt_fast_wrf32(pos_va + 0x08u, pos2 * k);
        for (uint32_t i = 0u; i < 9u; i++) {
            rt_fast_wrf32(rot_va + i * 4u, rt_fast_rdf32(rot_va + i * 4u) * k);
        }
        rt_fast_wr32(call_sp + 0x00u, 0x00565219u);
        c->r[0] = mat_va;
        c->r[1] = rot_va;
        c->r[2] = pos_va;
        c->r[4] = call_sp;
        hle_call_guest(c, 0x0044FC50u);

        {
            uint32_t dev = rt_fast_rd32(0x0834E07Cu);
            uint32_t vt  = rt_fast_rd32(dev);
            rt_fast_wr32(call_sp + 0x00u, 0x00565234u);
            rt_fast_wr32(call_sp + 0x04u, dev);
            rt_fast_wr32(call_sp + 0x08u, 0x100u);
            rt_fast_wr32(call_sp + 0x0Cu, mat_va);
            c->r[4] = call_sp;
            hle_call_guest(c, rt_fast_rd32(vt + 0x94u));
        }

        hle_564b30_set_rs(c, call_sp, 0x3Cu, 0x80FFFFFFu);
        hle_564b30_set_rs(c, call_sp, 0x1Bu, 1u);
        hle_564b30_set_rs(c, call_sp, 0x13u, 5u);
        hle_564b30_set_rs(c, call_sp, 0x14u, 6u);

        sm64 = rt_fast_rd32(submesh + 0x64u);
        sm60 = rt_fast_rd32(submesh + 0x60u);
        rt_fast_wr32(call_sp + 0x00u, 0x00565291u);
        rt_fast_wr32(call_sp + 0x04u, 4u);
        rt_fast_wr32(call_sp + 0x08u, 0u);
        rt_fast_wr32(call_sp + 0x0Cu, sm64);
        rt_fast_wr32(call_sp + 0x10u, 0u);
        c->r[0] = sm64;
        c->r[2] = sm60;
        c->r[4] = call_sp;
        hle_call_guest(c, 0x00450530u);

        hle_564b30_set_rs(c, call_sp, 0x1Bu, 0u);
        hle_564b30_set_rs(c, call_sp, 0x8Fu, 0u);
        hle_564b30_set_rs(c, call_sp, 0x1Cu, rt_fast_rd32(0x006B08B0u));
        goto restore_cam_564b30;
    }

    /* Normal opaque + transparent material pass loop */
    uint32_t cur_ebx = submesh;
    for (uint32_t mp = mat_ptr; mp < mat_end; mp += 0x20u) {
        if ((rt_fast_rd8(mp) & 4u) == 0u) {
            hle_564b30_apply_sb(c, call_sp, 0x084B8304u, rt_fast_rd32(0x084D5A28u));
            rt_fast_wr32(call_sp + 0x00u, 0x00565316u);
            rt_fast_wr32(call_sp + 0x04u, 1u);
            rt_fast_wr32(call_sp + 0x08u, 0u);
            c->r[0] = lod_ptr;
            c->r[3] = cur_ebx;
            c->r[5] = obj;
            c->r[6] = mp;
            c->r[4] = call_sp;
            hle_call_guest(c, 0x00560820u);
        } else {
            float mx = rt_fast_rdf32(mp + 0x04u);
            float my = rt_fast_rdf32(mp + 0x08u);
            float mz = rt_fast_rdf32(mp + 0x0Cu);
            float sort_z = mz * fwd2 + my * fwd1 + mx * fwd0 + base_depth;

            uint32_t q_hdr = rt_fast_rd32(0x0834DB18u);
            uint32_t q_idx = rt_fast_rd32(q_hdr);
            rt_fast_wr32(q_hdr, q_idx + 1u);
            uint32_t q_ent = q_hdr + q_idx * 12u + 8u;

            uint32_t pool_off = rt_fast_rd32(0x0834DB1Cu);
            uint32_t item     = pool_off + 0x07BDD3F8u;
            uint32_t extra    = rt_fast_rd32(rt_fast_rd32(lod_ptr + 0x0Cu) + 0x10u) << 2;
            rt_fast_wr32(0x0834DB1Cu, pool_off + extra + 0x68u);

            rt_fast_wr32(q_ent + 0x00u, 0x00562D10u);
            rt_fast_wr32(q_ent + 0x04u, item);
            rt_fast_wrf32(q_ent + 0x08u, sort_z);

            uint32_t edi_val = (extra != 0u) ? (item + 0x20u) : 0u;
            rt_fast_wr32(item + 0x1Cu, edi_val);

            cur_ebx = item;
            rt_fast_wr32(call_sp + 0x00u, 0x005653B9u);
            c->r[3] = item;
            c->r[5] = obj;
            c->r[6] = lod_ptr;
            c->r[7] = edi_val;
            c->r[4] = call_sp;
            hle_call_guest(c, 0x0059EC30u);

            rt_fast_wr32(item + 0x00u, (uint32_t)lod_idx);
            rt_fast_wr32(item + 0x04u, rt_fast_rd32(obj + 0x114u));
            rt_fast_wr32(item + 0x08u, lod_ptr);
            rt_fast_wr32(item + 0x0Cu, geom);
            rt_fast_wr32(item + 0x10u, mp);
            rt_fast_wr32(item + 0x14u, obj);
            rt_fast_wr32(item + 0x18u, rt_fast_rd32(obj + 0x11Cu));
        }
    }

restore_cam_564b30:
    if (rt_fast_rd32(obj + 0x11Cu) == 0u) {
        rt_fast_wr32(call_sp + 0x00u, 0x0056541Fu);
        c->r[0] = saved_cam_va;
        c->r[4] = call_sp;
        hle_call_guest(c, 0x005A0D40u);
    }

done_564b30:
    if (g_hle_564B30_hits == 0u)
        igi2_logf("HLE", "0x00564B30 native C skinned/LOD mesh renderer active! (v42)");
    g_hle_564B30_hits++;
    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

static inline uint32_t hle_5e6fe0_call_5830d0(Ctx *c, uint32_t sp, uint32_t obj, uint32_t out_va) {
    return hle_sphere_cull_core(c, sp, obj, out_va, 0);
}

static inline void hle_5e6fe0_dispatch_list(Ctx *c, uint32_t sp, uint32_t head, uint32_t arg_blk) {
    if (head == 0u || rt_fast_rd32(head) == 0u) return;
    uint32_t node = head;
    uint32_t depth = rt_fast_rd32(0x0849C7C0u);
    while (node != 0u) {
        uint32_t nxt = rt_fast_rd32(node);
        uint32_t push_nxt = (nxt != 0u && rt_fast_rd32(nxt) != 0u) ? nxt : 0u;
        rt_fast_wr32(0x0849C7E0u + depth * 4u, push_nxt);
        int32_t pass_idx = (int32_t)(int16_t)rt_fast_rd16(0x006B0914u);
        uint32_t type_id = (uint32_t)rt_fast_rd16(node + 0x24u);
        uint32_t fn = rt_fast_rd32(0x08396DC0u + (uint32_t)(pass_idx * 0x1FF + (int32_t)type_id) * 4u);
        depth++;
        rt_fast_wr32(0x0849C7C0u, depth);
        if (fn != 0u) {
            uint32_t csp = sp - 12u;
            rt_fast_wr32(csp + 0u, 0x005E7315u);
            rt_fast_wr32(csp + 4u, node);
            rt_fast_wr32(csp + 8u, arg_blk);
            c->r[4] = csp;
            hle_call_guest(c, fn);
            depth = rt_fast_rd32(0x0849C7C0u);
        }
        node = rt_fast_rd32(0x0849C7DCu + depth * 4u);
        depth--;
        rt_fast_wr32(0x0849C7C0u, depth);
    }
}

static void hle_005E6FE0(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_ebx = c->r[3];
    uint32_t saved_ebp = c->r[5];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    uint32_t obj  = rt_fast_rd32(orig_esp + 4u);
    uint32_t arg1 = rt_fast_rd32(orig_esp + 8u);

    uint32_t p0 = rt_fast_rd32(0x084B9E90u);
    uint32_t p1 = rt_fast_rd32(0x084B9E94u);
    uint32_t p2 = rt_fast_rd32(0x084B9E98u);
    uint32_t p3 = rt_fast_rd32(0x084B9E9Cu);

    uint32_t scratch = (orig_esp - 0x90u) & ~7u;
    uint32_t out_va  = scratch + 0x00u;
    uint32_t ctx_va  = scratch + 0x10u; /* 32 bytes */
    uint32_t arg_blk = scratch + 0x30u; /* 0x48 bytes */
    uint32_t call_sp = scratch - 0x10u;

    rt_fast_wr32(out_va, 0u);
    uint32_t culled = 1u;

    if (rt_fast_rd32(obj + 0x128u) != 0u) {
        culled = hle_5e6fe0_call_5830d0(c, call_sp, obj, out_va);
        if (culled != 0u) goto done_5e6fe0;
    } else {
        uint32_t zone = rt_fast_rd32(obj + 0x68u);
        if (arg1 != 0u && rt_fast_rd32(arg1) != 0u) {
            /* skip cull */
        } else {
            uint16_t tid = rt_fast_rd16(obj + 0x24u);
            int do_simple = (tid == rt_fast_rd16(0x006B6668u) || tid == rt_fast_rd16(0x00750EC0u));
            if (!do_simple) {
                uint32_t csp = call_sp - 4u;
                rt_fast_wr32(csp, 0x005E7083u);
                c->r[1] = rt_fast_rd32(0x006B0848u);
                c->r[4] = csp;
                hle_call_guest(c, 0x0040B3D0u);
                if (c->r[0] == 0u) do_simple = 1;
            }
            if (do_simple) {
                culled = hle_5e6fe0_call_5830d0(c, call_sp, obj, out_va);
            } else if (zone != 0u) {
                if (rt_fast_rd32(zone + 0x188u) == 0u) goto done_5e6fe0;
                uint32_t plist = rt_fast_rd32(zone + 0x144u);
                int32_t pcnt = (int32_t)rt_fast_rd32(plist + 0x24u);
                for (int32_t i = 0; i < pcnt; i++) {
                    uint32_t parr = rt_fast_rd32(plist + 0x30u);
                    uint32_t pent = rt_fast_rd32(parr + (uint32_t)i * 4u);
                    rt_fast_wr32(0x084B9E90u, rt_fast_rd32(pent +  0u));
                    rt_fast_wr32(0x084B9E94u, rt_fast_rd32(pent +  4u));
                    rt_fast_wr32(0x084B9E98u, rt_fast_rd32(pent +  8u));
                    rt_fast_wr32(0x084B9E9Cu, rt_fast_rd32(pent + 12u));
                    rt_fast_wr32(0x0834E05Cu, rt_fast_rd32(0x0834E05Cu) + 1u);
                    culled &= hle_5e6fe0_call_5830d0(c, call_sp, obj, out_va);
                    plist = rt_fast_rd32(zone + 0x144u);
                    pcnt = (int32_t)rt_fast_rd32(plist + 0x24u);
                }
                rt_fast_wr32(0x084B9E90u, p0);
                rt_fast_wr32(0x084B9E94u, p1);
                rt_fast_wr32(0x084B9E98u, p2);
                rt_fast_wr32(0x084B9E9Cu, p3);
                rt_fast_wr32(0x0834E05Cu, rt_fast_rd32(0x0834E05Cu) + 1u);
            } else {
                uint32_t plist = rt_fast_rd32(0x07BDB9F8u);
                if (plist != 0u) {
                    int32_t pcnt = (int32_t)rt_fast_rd32(plist + 0x24u);
                    for (int32_t i = 0; i < pcnt; i++) {
                        uint32_t parr = rt_fast_rd32(plist + 0x30u);
                        uint32_t pent = rt_fast_rd32(parr + (uint32_t)i * 4u);
                        rt_fast_wr32(0x084B9E90u, rt_fast_rd32(pent +  0u));
                        rt_fast_wr32(0x084B9E94u, rt_fast_rd32(pent +  4u));
                        rt_fast_wr32(0x084B9E98u, rt_fast_rd32(pent +  8u));
                        rt_fast_wr32(0x084B9E9Cu, rt_fast_rd32(pent + 12u));
                        rt_fast_wr32(0x0834E05Cu, rt_fast_rd32(0x0834E05Cu) + 1u);
                        culled &= hle_5e6fe0_call_5830d0(c, call_sp, obj, out_va);
                        pcnt = (int32_t)rt_fast_rd32(plist + 0x24u);
                    }
                    rt_fast_wr32(0x084B9E90u, p0);
                    rt_fast_wr32(0x084B9E94u, p1);
                    rt_fast_wr32(0x084B9E98u, p2);
                    rt_fast_wr32(0x084B9E9Cu, p3);
                    rt_fast_wr32(0x0834E05Cu, rt_fast_rd32(0x0834E05Cu) + 1u);
                } else {
                    if (rt_fast_rd32(0x0834DC58u) != 0u) goto done_5e6fe0;
                    culled = hle_5e6fe0_call_5830d0(c, call_sp, obj, out_va);
                }
            }
            if (culled != 0u) goto done_5e6fe0;
        }
    }

    {
        uint32_t idx1 = rt_fast_rd32(0x08628DBCu);
        uint32_t n1   = rt_fast_rd32(0x08628BB4u);
        uint32_t dst1 = 0x086267C0u + idx1 * 4u;
        for (uint32_t i = 0u; i < n1; i++)
            rt_fast_wr32(dst1 + i * 4u, rt_fast_rd32(0x08628D60u + i * 4u));
        rt_fast_wr32(0x08628DBCu, idx1 + n1);

        uint32_t idx2 = rt_fast_rd32(0x07BDB8C8u);
        uint32_t n2   = rt_fast_rd32(0x07BDB8C0u);
        uint32_t dst2 = 0x07BD1C58u + idx2 * 4u;
        for (uint32_t i = 0u; i < n2; i++)
            rt_fast_wr32(dst2 + i * 4u, rt_fast_rd32(0x07BDB898u + i * 4u));
        rt_fast_wr32(0x07BDB8C8u, idx2 + n2);

        rt_fast_wr32(ctx_va + 0x00u, obj);
        rt_fast_wr32(ctx_va + 0x04u, dst1);
        rt_fast_wr32(ctx_va + 0x08u, n1);
        rt_fast_wr32(ctx_va + 0x0Cu, dst2);
        rt_fast_wr32(ctx_va + 0x10u, n2);
        rt_fast_wr32(ctx_va + 0x18u, 1u);
        rt_fast_wr32(ctx_va + 0x1Cu, 1u);

        uint32_t cb_idx = rt_fast_rd32(0x085EA274u);
        uint32_t cb_fn  = rt_fast_rd32(0x084B9C24u + cb_idx * 4u);
        if (cb_fn != 0u) {
            uint32_t csp = call_sp - 8u;
            rt_fast_wr32(csp + 0u, 0x005E7287u);
            rt_fast_wr32(csp + 4u, ctx_va);
            c->r[4] = csp;
            hle_call_guest(c, cb_fn);
        }
    }

    for (uint32_t i = 0u; i < 6u; i++)
        rt_fast_wr32(arg_blk + 0x04u + i * 4u, rt_fast_rd32(obj + 0x28u + i * 4u));
    for (uint32_t i = 0u; i < 10u; i++)
        rt_fast_wr32(arg_blk + 0x1Cu + i * 4u, rt_fast_rd32(obj + 0x7Cu + i * 4u));
    rt_fast_wr32(arg_blk + 0x40u, 1u);

    {
        uint32_t f78 = rt_fast_rd32(obj + 0x78u);
        if (f78 != 0u) {
            hle_5e6fe0_dispatch_list(c, call_sp, rt_fast_rd32(f78 + 8u), arg_blk);
        }
        hle_5e6fe0_dispatch_list(c, call_sp, rt_fast_rd32(obj + 8u), arg_blk);
    }

done_5e6fe0:
    if (g_hle_5E6FE0_hits == 0u)
        igi2_logf("HLE", "0x005E6FE0 native C scene object cull+dispatch active! (v32)");
    g_hle_5E6FE0_hits++;

    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

static inline void hle_5921f0_call_591780(Ctx *c, uint32_t sp,
                                          uint32_t mesh, uint32_t m, uint32_t mat_va,
                                          uint32_t scale_va, uint32_t pos_va, uint32_t rad_bits,
                                          uint32_t color, uint32_t mat_info_va) {
    hle_591780_core(c, sp, mat_info_va, 0u, pos_va,
                    mesh, m, 0x07B778BCu, mat_va, scale_va, rad_bits, color);
}

static inline void hle_5921f0_call_591310(Ctx *c, uint32_t sp,
                                          uint32_t mesh, uint32_t m, uint32_t mat_va,
                                          uint32_t scale_va, uint32_t pos_va, uint32_t rad_bits,
                                          uint32_t gray_rgb, uint32_t mat_info_va) {
    uint32_t csp = sp - 28u;
    rt_fast_wr32(csp +  0u, 0x005927B4u);
    rt_fast_wr32(csp +  4u, mesh);
    rt_fast_wr32(csp +  8u, m);
    rt_fast_wr32(csp + 12u, pos_va);
    rt_fast_wr32(csp + 16u, scale_va);
    rt_fast_wr32(csp + 20u, rad_bits);
    rt_fast_wr32(csp + 24u, gray_rgb);
    c->r[0] = mat_info_va; /* eax */
    c->r[1] = 0x07B778BCu; /* ecx */
    c->r[2] = 0u;          /* edx */
    c->r[6] = mat_va;      /* esi */
    c->r[4] = csp;
    hle_call_guest(c, 0x00591310u);
}

static void hle_005921F0(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_ebx = c->r[3];
    uint32_t saved_ebp = c->r[5];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    uint32_t cmd   = rt_fast_rd32(orig_esp + 4u);
    uint32_t obj   = rt_fast_rd32(cmd + 0u);
    uint32_t cam   = rt_fast_rd32(cmd + 4u);
    uint32_t model = rt_fast_rd32(obj + 0x74u);

    uint32_t scratch  = (orig_esp - 0x80u) & ~7u;
    uint32_t scale_va = scratch + 0x00u; /* 12B: scaled_obj_scale[3] */
    uint32_t pos_va   = scratch + 0x10u; /* 12B: scaled_pos[3] */
    uint32_t mat_va   = scratch + 0x20u; /* 40B: scaled_mat[10] */
    uint32_t lod_va   = scratch + 0x50u; /* 12B: lod_idx, lod_idx2, lod_blend */
    uint32_t call_sp  = scratch - 0x10u;

    rt_fast_wr32(0x07B73B5Cu, cam);
    if (model == 0u) {
        model = rt_fast_rd32(0x084BB7A8u);
    } else {
        uint32_t csp = call_sp - 16u;
        rt_fast_wr32(csp +  0u, 0x0059223Bu);
        rt_fast_wr32(csp +  4u, cmd);
        rt_fast_wr32(csp +  8u, model);
        rt_fast_wr32(csp + 12u, 0x07B778D4u);
        c->r[4] = csp;
        hle_call_guest(c, 0x00590090u);
        cam = rt_fast_rd32(0x07B73B5Cu);
    }

    int32_t num_lods = (int32_t)(int16_t)rt_fast_rd16(model + 0x3Cu);
    if (num_lods == 0) {
        goto done_5921f0;
    }

    uint32_t mode = rt_fast_rd32(cmd + 0x14u);
    if (mode == 0u) {
        float v = hle_rd_f32(0x07AE9C6Cu) * hle_rd_f32(0x006A7090u) + 1.0f;
        rt_fast_wr32(0x07B778C0u, 0u);
        rt_fast_wr32(0x07B778C4u, rt_fast_rd32(cmd + 0x18u));
        rt_fast_wr32(0x07B778BCu, rt_fast_rd32(model));
        hle_wr_f32(0x07B778C8u, v * v);
        for (int32_t i = 0; i < num_lods; i++) {
            uint32_t p = rt_fast_rd32(model + (uint32_t)i * 4u);
            p = rt_fast_rd32(p + 0x0Cu);
            p = rt_fast_rd32(p + 0x0Cu);
            p = rt_fast_rd32(p + 0x24u);
            rt_fast_wr32(0x0834DC14u + (uint32_t)i * 4u, p);
        }
        goto done_5921f0;
    }
    if (mode == 2u) {
        uint32_t csp = call_sp - 8u;
        rt_fast_wr32(csp + 0u, 0x00592284u);
        rt_fast_wr32(csp + 4u, 0x07B778BCu);
        c->r[0] = 0x0834DC08u;
        c->r[4] = csp;
        hle_call_guest(c, 0x005E62D0u);

        rt_fast_wr32(csp + 0u, 0x00592293u);
        rt_fast_wr32(csp + 4u, 0x07B778BCu);
        c->r[0] = 0x0834DC04u;
        c->r[4] = csp;
        hle_call_guest(c, 0x005E62D0u);
        goto done_5921f0;
    }
    if (mode != 1u) {
        goto done_5921f0;
    }

    int32_t lod_idx  = -1;
    int32_t lod_idx2 = -1;
    uint32_t lod_blend = 0u;
    uint32_t cmd18 = rt_fast_rd32(cmd + 0x18u);

    if (cmd18 == 0u) {
        if (rt_fast_rd32(0x006B0934u) != 0u) {
            rt_fast_wr32(lod_va + 0u, 0xFFFFFFFFu);
            rt_fast_wr32(lod_va + 4u, 0xFFFFFFFFu);
            rt_fast_wr32(lod_va + 8u, 0u);
            uint32_t csp = call_sp - 20u;
            rt_fast_wr32(csp +  0u, 0x005922C9u);
            rt_fast_wr32(csp +  4u, 0x3F000000u);
            rt_fast_wr32(csp +  8u, lod_va + 0u);
            rt_fast_wr32(csp + 12u, lod_va + 4u);
            rt_fast_wr32(csp + 16u, lod_va + 8u);
            c->r[1] = obj; /* ecx */
            c->r[4] = csp;
            hle_call_guest(c, 0x00590620u);
            lod_idx   = (int32_t)rt_fast_rd32(lod_va + 0u);
            lod_idx2  = (int32_t)rt_fast_rd32(lod_va + 4u);
            lod_blend = rt_fast_rd32(lod_va + 8u);
        } else {
            uint32_t csp = call_sp - 4u;
            rt_fast_wr32(csp + 0u, 0x005922D5u);
            c->r[1] = obj; /* ecx */
            c->r[4] = csp;
            hle_call_guest(c, 0x005833F0u);
            lod_idx = (int32_t)c->r[0];
        }
        if (lod_idx == -1) {
            goto done_5921f0;
        }
    } else {
        lod_idx = 0;
    }

    float rx = (float)(hle_rd_f64(obj + 0x28u) - hle_rd_f64(cam + 0x28u));
    float ry = (float)(hle_rd_f64(obj + 0x30u) - hle_rd_f64(cam + 0x30u));
    float rz = (float)(hle_rd_f64(obj + 0x38u) - hle_rd_f64(cam + 0x38u));

    uint32_t b0 = rt_fast_rd8(cmd + 0x1Cu);
    uint32_t b1 = rt_fast_rd8(cmd + 0x1Du);
    uint32_t b2 = rt_fast_rd8(cmd + 0x1Eu);
    uint32_t g  = (((b0 + b1 + b2) * 0x5556u) >> 16) & 0xFFu;
    uint32_t gray_rgb = g | (g << 8) | (g << 16);

    float wscale = hle_rd_f32(0x084B8310u);
    hle_wr_f32(pos_va + 0u, rx * wscale);
    hle_wr_f32(pos_va + 4u, ry * wscale);
    hle_wr_f32(pos_va + 8u, rz * wscale);

    float sx = wscale * hle_rd_f32(obj + 0xF4u);
    float sy = wscale * hle_rd_f32(obj + 0xF8u);
    float sz = wscale * hle_rd_f32(obj + 0xFCu);
    hle_wr_f32(scale_va + 0u, sx);
    hle_wr_f32(scale_va + 4u, sy);
    hle_wr_f32(scale_va + 8u, sz);

    float om[9];
    const uint8_t *om_p = hle_try_page_ptr(obj + 0x7Cu, 36u);
    if (__builtin_expect(om_p != NULL, 1)) {
        for (int i = 0; i < 9; i++) om[i] = hle_le_rdf32(om_p + (uint32_t)i * 4u);
    } else {
        for (int i = 0; i < 9; i++) om[i] = hle_rd_f32(obj + 0x7Cu + (uint32_t)i * 4u);
    }
    uint32_t obj_a0 = rt_fast_rd32(obj + 0xA0u);
    hle_wr_f32(mat_va +  0u, om[0] * sx);
    hle_wr_f32(mat_va +  4u, om[1] * sy);
    hle_wr_f32(mat_va +  8u, om[2] * sz);
    hle_wr_f32(mat_va + 12u, om[3] * sx);
    hle_wr_f32(mat_va + 16u, om[4] * sy);
    hle_wr_f32(mat_va + 20u, om[5] * sz);
    hle_wr_f32(mat_va + 24u, om[6] * sx);
    hle_wr_f32(mat_va + 28u, om[7] * sy);
    hle_wr_f32(mat_va + 32u, om[8] * sz);
    rt_fast_wr32(mat_va + 36u, obj_a0);

    float cr[9];
    const uint8_t *cr_p = hle_try_page_ptr(cam, 36u);
    if (__builtin_expect(cr_p != NULL, 1)) {
        for (int i = 0; i < 9; i++) cr[i] = hle_le_rdf32(cr_p + (uint32_t)i * 4u);
    } else {
        for (int i = 0; i < 9; i++) cr[i] = hle_rd_f32(cam + (uint32_t)i * 4u);
    }
    uint32_t mv_flag = obj_a0 + rt_fast_rd32(cam + 0x24u) + 1u;

    float mv_rot[9];
    mv_rot[0] = cr[0]*om[0] + cr[1]*om[3] + cr[2]*om[6];
    mv_rot[1] = cr[0]*om[1] + cr[1]*om[4] + cr[2]*om[7];
    mv_rot[2] = cr[0]*om[2] + cr[1]*om[5] + cr[2]*om[8];
    mv_rot[3] = cr[3]*om[0] + cr[4]*om[3] + cr[5]*om[6];
    mv_rot[4] = cr[3]*om[1] + cr[4]*om[4] + cr[5]*om[7];
    mv_rot[5] = cr[3]*om[2] + cr[4]*om[5] + cr[5]*om[8];
    mv_rot[6] = cr[6]*om[0] + cr[7]*om[3] + cr[8]*om[6];
    mv_rot[7] = cr[6]*om[1] + cr[7]*om[4] + cr[8]*om[7];
    mv_rot[8] = cr[6]*om[2] + cr[7]*om[5] + cr[8]*om[8];

    float mv_px = cr[0]*rx + cr[1]*ry + cr[2]*rz;
    float mv_py = cr[3]*rx + cr[4]*ry + cr[5]*rz;
    float mv_pz = cr[6]*rx + cr[7]*ry + cr[8]*rz;

    uint32_t mesh = rt_fast_rd32(0x0834DC14u + (uint32_t)lod_idx * 4u);
    int32_t num_sub = (int32_t)rt_fast_rd32(mesh + 8u);
    uint32_t rad_bits = hle_f32_to_u32(hle_rd_f32(obj + 0x4Cu) * sx);
    uint32_t lod_off = (uint32_t)lod_idx * 0x9Cu;

    if (cmd18 == 0u) {
        for (int32_t m = 0; m < num_sub; m++) {
            uint32_t info_base = rt_fast_rd32(0x07B778D4u);
            uint32_t sub_ptr = rt_fast_rd32(mesh + 0x18u) + (uint32_t)m * 0x20u;
            if ((uint32_t)m == rt_fast_rd32(info_base + lod_off + 4u)) {
                if (rt_fast_rd32(0x006B0934u) != 0u) {
                    float depth = mv_rot[6]*hle_rd_f32(sub_ptr + 4u)
                                + mv_rot[7]*hle_rd_f32(sub_ptr + 8u)
                                + mv_rot[8]*hle_rd_f32(sub_ptr + 12u)
                                + mv_pz;
                    uint32_t csp = call_sp - 16u;
                    rt_fast_wr32(csp +  0u, 0x00592664u);
                    rt_fast_wr32(csp +  4u, 0x00592040u);
                    rt_fast_wr32(csp +  8u, 0x98u);
                    rt_fast_wr32(csp + 12u, hle_f32_to_u32(depth));
                    c->r[4] = csp;
                    hle_call_guest(c, 0x005E3260u);
                    uint32_t ent = c->r[0];

                    rt_fast_wr32(ent + 0x00u, model);
                    rt_fast_wr32(ent + 0x04u, rt_fast_rd32(0x07B778D4u));
                    hle_wr_f32(ent + 0x08u, sx);
                    hle_wr_f32(ent + 0x0Cu, sy);
                    hle_wr_f32(ent + 0x10u, sz);
                    rt_fast_wr32(ent + 0x14u, rt_fast_rd32(pos_va + 0u));
                    rt_fast_wr32(ent + 0x18u, rt_fast_rd32(pos_va + 4u));
                    rt_fast_wr32(ent + 0x1Cu, rt_fast_rd32(pos_va + 8u));
                    hle_wr_f32(ent + 0x20u, mv_px);
                    hle_wr_f32(ent + 0x24u, mv_py);
                    hle_wr_f32(ent + 0x28u, mv_pz);
                    for (uint32_t k = 0u; k < 10u; k++) {
                        rt_fast_wr32(ent + 0x2Cu + k * 4u, rt_fast_rd32(mat_va + k * 4u));
                    }
                    for (int k = 0; k < 9; k++) {
                        hle_wr_f32(ent + 0x54u + (uint32_t)k * 4u, mv_rot[k]);
                    }
                    rt_fast_wr32(ent + 0x78u, mv_flag);
                    rt_fast_wr32(ent + 0x7Cu, (uint32_t)m);
                    rt_fast_wr32(ent + 0x84u, (uint32_t)lod_idx);
                    rt_fast_wr32(ent + 0x88u, (uint32_t)lod_idx2);
                    rt_fast_wr32(ent + 0x8Cu, rt_fast_rd32(cmd + 0x1Cu));
                    rt_fast_wr32(ent + 0x90u, rad_bits);
                    rt_fast_wr32(ent + 0x94u, lod_blend);
                    if (lod_idx2 >= 0) {
                        uint32_t ib2 = rt_fast_rd32(0x07B778D4u);
                        rt_fast_wr32(ent + 0x80u, rt_fast_rd32(ib2 + (uint32_t)lod_idx2 * 0x9Cu + 4u));
                    }
                } else {
                    hle_5921f0_call_591780(c, call_sp, mesh, (uint32_t)m, mat_va,
                                           scale_va, pos_va, rad_bits,
                                           rt_fast_rd32(cmd + 0x1Cu), info_base + lod_off + 0x14u);
                }
            } else {
                hle_5921f0_call_591310(c, call_sp, mesh, (uint32_t)m, mat_va,
                                       scale_va, pos_va, rad_bits,
                                       gray_rgb, info_base + lod_off + 0x14u);
            }
            mesh = rt_fast_rd32(0x0834DC14u + (uint32_t)lod_idx * 4u);
            num_sub = (int32_t)rt_fast_rd32(mesh + 8u);
        }
    } else {
        for (int32_t m = 0; m < num_sub; m++) {
            uint32_t info_base = rt_fast_rd32(0x07B778D4u);
            if ((uint32_t)m == rt_fast_rd32(info_base + lod_off + 4u)) {
                uint32_t col = (cmd18 == 1u) ? 0xFF000000u : (rt_fast_rd32(cmd + 0x1Cu) | 0xFF000000u);
                hle_5921f0_call_591780(c, call_sp, mesh, (uint32_t)m, mat_va,
                                       scale_va, pos_va, rad_bits,
                                       col, info_base + lod_off + 0x14u);
            } else {
                uint32_t col = (cmd18 == 1u) ? 0u : gray_rgb;
                hle_5921f0_call_591310(c, call_sp, mesh, (uint32_t)m, mat_va,
                                       scale_va, pos_va, rad_bits,
                                       col, info_base + lod_off + 0x14u);
            }
            mesh = rt_fast_rd32(0x0834DC14u + (uint32_t)lod_idx * 4u);
            num_sub = (int32_t)rt_fast_rd32(mesh + 8u);
        }
    }

    if (g_hle_5921F0_hits == 0u) {
        igi2_logf("HLE", "0x005921F0 native C model LOD/transform dispatch active! (v28)");
    }
    g_hle_5921F0_hits++;

done_5921f0:
    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

__attribute__((used, noinline))
void igi2_hle_fn_005921F0(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005921F0u, NULL) : -1;
    hle_005921F0(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_005921F0(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005921F0u, NULL) : -1;
    hle_005921F0(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

/* Keep all 20 HLE trampolines strongly referenced so linker never strips them */
__attribute__((used, noinline))
void igi2_hle_fn_005F9860(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005F9860u, NULL) : -1;
    hle_005F9860(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_005F9860(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005F9860u, NULL) : -1;
    hle_005F9860(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

__attribute__((used, noinline))
void igi2_hle_fn_005F95F0(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005F95F0u, NULL) : -1;
    hle_005F95F0(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_005F95F0(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005F95F0u, NULL) : -1;
    hle_005F95F0(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

__attribute__((used, noinline))
void igi2_hle_fn_005F61D0(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005F61D0u, NULL) : -1;
    hle_005F61D0(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_005F61D0(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005F61D0u, NULL) : -1;
    hle_005F61D0(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

__attribute__((used, noinline))
void igi2_hle_fn_005FC1A0(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005FC1A0u, NULL) : -1;
    hle_005FC1A0(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_005FC1A0(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005FC1A0u, NULL) : -1;
    hle_005FC1A0(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

__attribute__((used, noinline))
void igi2_hle_fn_005F71E0(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005F71E0u, NULL) : -1;
    hle_005F71E0(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_005F71E0(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005F71E0u, NULL) : -1;
    hle_005F71E0(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

__attribute__((used, noinline))
void igi2_hle_fn_005F8790(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005F8790u, NULL) : -1;
    hle_005F8790(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_005F8790(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005F8790u, NULL) : -1;
    hle_005F8790(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

__attribute__((used, noinline))
void igi2_hle_fn_00591780(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x00591780u, NULL) : -1;
    hle_00591780(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_00591780(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x00591780u, NULL) : -1;
    hle_00591780(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

__attribute__((used, noinline))
void igi2_hle_fn_005E6FE0(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005E6FE0u, NULL) : -1;
    hle_005E6FE0(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_005E6FE0(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005E6FE0u, NULL) : -1;
    hle_005E6FE0(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

__attribute__((used, noinline))
void igi2_hle_fn_005830D0(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005830D0u, NULL) : -1;
    hle_005830D0(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_005830D0(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005830D0u, NULL) : -1;
    hle_005830D0(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

__attribute__((used, noinline))
void igi2_hle_fn_00580AA0(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x00580AA0u, NULL) : -1;
    hle_00580AA0(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_00580AA0(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x00580AA0u, NULL) : -1;
    hle_00580AA0(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

__attribute__((used, noinline))
void igi2_hle_fn_00509850(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x00509850u, NULL) : -1;
    hle_00509850(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_00509850(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x00509850u, NULL) : -1;
    hle_00509850(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

void igi2_hle_fn_0059E0B0(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x0059E0B0u, NULL) : -1;
    hle_0059E0B0(c);
    if (psp >= 0) prof_pop(psp);
}
uint64_t igi2_hle_fast_0059E0B0(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x0059E0B0u, NULL) : -1;
    hle_0059E0B0(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}
void igi2_hle_fn_00468D90(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x00468D90u, NULL) : -1;
    hle_00468D90(c);
    if (psp >= 0) prof_pop(psp);
}
uint64_t igi2_hle_fast_00468D90(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x00468D90u, NULL) : -1;
    hle_00468D90(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}
__attribute__((used, noinline))
void igi2_hle_fn_004E0A60(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x004E0A60u, NULL) : -1;
    hle_004E0A60(c);
    if (psp >= 0) prof_pop(psp);
}
__attribute__((used, noinline))
uint64_t igi2_hle_fast_004E0A60(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x004E0A60u, NULL) : -1;
    hle_004E0A60(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}
__attribute__((used, noinline))
void igi2_hle_fn_005351B0(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005351B0u, NULL) : -1;
    hle_005351B0(c);
    if (psp >= 0) prof_pop(psp);
}
__attribute__((used, noinline))
uint64_t igi2_hle_fast_005351B0(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005351B0u, NULL) : -1;
    hle_005351B0(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

__attribute__((used, noinline))
void igi2_hle_fn_0058E380(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x0058E380u, NULL) : -1;
    hle_0058E380(c);
    if (psp >= 0) prof_pop(psp);
}
__attribute__((used, noinline))
uint64_t igi2_hle_fast_0058E380(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x0058E380u, NULL) : -1;
    hle_0058E380(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}
__attribute__((used, noinline))
void igi2_hle_fn_005FDF50(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005FDF50u, NULL) : -1;
    hle_005FDF50(c);
    if (psp >= 0) prof_pop(psp);
}
__attribute__((used, noinline))
uint64_t igi2_hle_fast_005FDF50(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005FDF50u, NULL) : -1;
    hle_005FDF50(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}
__attribute__((used, noinline))
void igi2_hle_fn_005CD2D0(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005CD2D0u, NULL) : -1;
    hle_005CD2D0(c);
    if (psp >= 0) prof_pop(psp);
}
__attribute__((used, noinline))
uint64_t igi2_hle_fast_005CD2D0(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005CD2D0u, NULL) : -1;
    hle_005CD2D0(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}
__attribute__((used, noinline))
void igi2_hle_fn_004F6280(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x004F6280u, NULL) : -1;
    hle_004F6280(c);
    if (psp >= 0) prof_pop(psp);
}
__attribute__((used, noinline))
uint64_t igi2_hle_fast_004F6280(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x004F6280u, NULL) : -1;
    hle_004F6280(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}


__attribute__((used, noinline))
void igi2_hle_fn_0058E5B0(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x0058E5B0u, NULL) : -1;
    hle_0058E5B0(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_0058E5B0(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x0058E5B0u, NULL) : -1;
    hle_0058E5B0(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

__attribute__((used, noinline))
void igi2_hle_fn_004EEF00(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x004EEF00u, NULL) : -1;
    hle_004EEF00(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_004EEF00(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x004EEF00u, NULL) : -1;
    hle_004EEF00(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

__attribute__((used, noinline))
void igi2_hle_fn_004C3EE0(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x004C3EE0u, NULL) : -1;
    hle_004C3EE0(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_004C3EE0(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x004C3EE0u, NULL) : -1;
    hle_004C3EE0(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

__attribute__((used, noinline))
void igi2_hle_fn_0055A790(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x0055A790u, NULL) : -1;
    hle_0055A790(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_0055A790(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x0055A790u, NULL) : -1;
    hle_0055A790(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

__attribute__((used, noinline))
void igi2_hle_fn_0055A810(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x0055A810u, NULL) : -1;
    hle_0055A810(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_0055A810(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x0055A810u, NULL) : -1;
    hle_0055A810(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

__attribute__((used, noinline))
void igi2_hle_fn_00564B30(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x00564B30u, NULL) : -1;
    hle_00564B30(c);
    if (psp >= 0) prof_pop(psp);
}

__attribute__((used, noinline))
uint64_t igi2_hle_fast_00564B30(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x00564B30u, NULL) : -1;
    hle_00564B30(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

/* v52: Ultra-fast branchless sinf/cosf for water wave HLE (avoids slow PS3 libm sinf/cosf) */
static inline float hle_fast_sinf(float x) {
    const float INV_2PI = 0.15915494309f;
    const float TWO_PI  = 6.28318530718f;
    const float PI      = 3.14159265359f;
    const float B       = 1.27323954474f;   /* 4 / pi */
    const float C       = -0.40528473457f;  /* -4 / pi^2 */
    const float P       = 0.225f;
    /* Range-reduce to [-pi, pi] without libm fmodf */
    float k = (float)(int32_t)(x * INV_2PI + (x >= 0.0f ? 0.5f : -0.5f));
    x -= k * TWO_PI;
    if (x > PI) x -= TWO_PI;
    else if (x < -PI) x += TWO_PI;
    float y = B * x + C * x * (x < 0.0f ? -x : x);
    y = P * (y * (y < 0.0f ? -y : y) - y) + y;
    return y;
}
static inline float hle_fast_cosf(float x) {
    return hle_fast_sinf(x + 1.57079632679f);
}

/* v52: Native C HLE for 0x005A9520 (water wave height+foam+normal — fast trig + float norm) */
static uint32_t g_hle_5A9520_hits = 0u;
static void hle_005A9520(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    uint32_t out_height_ptr = rt_fast_rd32(orig_esp + 0x04u);
    uint32_t out_foam_ptr   = rt_fast_rd32(orig_esp + 0x08u);
    uint32_t out_norm_ptr   = rt_fast_rd32(orig_esp + 0x0Cu);
    float    px             = rt_fast_rdf32(orig_esp + 0x10u);
    float    py             = rt_fast_rdf32(orig_esp + 0x14u);
    float    base_z         = rt_fast_rdf32(orig_esp + 0x18u);
    float    dist_arg       = rt_fast_rdf32(orig_esp + 0x1Cu);

    uint32_t water = rt_fast_rd32(0x07B7A584u);
    float    c_one = rt_fast_rdf32(0x006A6AA8u);
    float    c_zer = rt_fast_rdf32(0x006A6AB0u);
    float    step_d = rt_fast_rdf32(0x07B7A5D0u);

    float d_lod = dist_arg * rt_fast_rdf32(water + 0xCCu);
    if (!(d_lod > c_one)) d_lod = c_one;
    float damp = c_one / d_lod;

    float h0 = c_zer, h1 = c_zer, h2 = c_zer;
    float px_d = px + step_d;
    float py_d = py + step_d;

    int32_t num_waves = (int32_t)rt_fast_rd32(0x07B7A578u);
    if (num_waves > 64) num_waves = 64;
    if (num_waves > 0) {
        float wtime = rt_fast_rdf32(0x07B7A57Cu);
        float base_ph = rt_fast_rdf32(water + 0xC8u);
        for (int32_t i = 0; i < num_waves; i++) {
            uint32_t wp   = rt_fast_rd32(0x07B7A588u + (uint32_t)i * 4u);
            float dir_x   = rt_fast_rdf32(wp + 0x40u);
            float dir_y   = rt_fast_rdf32(wp + 0x44u);
            float freq    = rt_fast_rdf32(wp + 0x28u);
            float amp_d   = rt_fast_rdf32(wp + 0x2Cu) * damp;
            float t_ph    = wtime * rt_fast_rdf32(wp + 0x38u);
            float u0      = px * dir_x;
            float v0      = py * dir_y;
            h0 += hle_fast_sinf((u0 + v0 + base_ph) * freq + t_ph) * amp_d;
            h1 += hle_fast_sinf((px_d * dir_x + v0 + base_ph) * freq + t_ph) * amp_d;
            h2 += hle_fast_sinf((u0 + py_d * dir_y + base_ph) * freq + t_ph) * amp_d;
        }
    }

    uint32_t rlist = rt_fast_rd32(water + 0x5B0u);
    int32_t  rcnt  = (rlist != 0u) ? (int32_t)rt_fast_rd32(rlist + 0x24u) : 0;
    if (rcnt > 256) rcnt = 256;
    if (rcnt > 0 &&
        !(px < rt_fast_rdf32(water + 0x7B8u)) &&
        !(px_d > rt_fast_rdf32(water + 0x7C0u)) &&
        !(py < rt_fast_rdf32(water + 0x7BCu)) &&
        !(py_d > rt_fast_rdf32(water + 0x7C4u))) {
        uint32_t rarr  = rt_fast_rd32(rlist + 0x30u);
        float    c_2pi = rt_fast_rdf32(0x006A6AF8u);
        for (int32_t i = 0; i < rcnt; i++) {
            uint32_t rp   = rt_fast_rd32(rarr + (uint32_t)i * 4u);
            float    rmax = rt_fast_rdf32(rp + 0x34u);
            float    rcx  = rt_fast_rdf32(rp + 0x18u);
            float    rcy  = rt_fast_rdf32(rp + 0x1Cu);
            if ((rcx - rmax) > px) continue;
            if ((rcx + rmax) < px_d) continue;
            if ((rcy - rmax) > py) continue;
            if ((rcy + rmax) < py_d) continue;

            float rmin = rt_fast_rdf32(rp + 0x38u);
            float rcut = rt_fast_rdf32(rp + 0x24u);
            float rinv = c_2pi / (2.0f * rt_fast_rdf32(rp + 0x3Cu));
            float ramp = rt_fast_rdf32(rp + 0x30u);

            float dx0 = px - rcx, dy0 = py - rcy;
            float d0 = sqrtf(dx0 * dx0 + dy0 * dy0);
            if (d0 < rmax && d0 > rmin && d0 > rcut) {
                h0 += (c_one - hle_fast_cosf((d0 - rmin) * rinv)) * ramp;
            }
            float dx1 = px_d - rcx;
            float d1 = sqrtf(dx1 * dx1 + dy0 * dy0);
            if (d1 < rmax && d1 > rmin && d1 > rcut) {
                h1 += (c_one - hle_fast_cosf((d1 - rmin) * rinv)) * ramp;
            }
            float dy2 = py_d - rcy;
            float d2 = sqrtf(dx0 * dx0 + dy2 * dy2);
            if (d2 < rmax && d2 > rmin && d2 > rcut) {
                h2 += (c_one - hle_fast_cosf((d2 - rmin) * rinv)) * ramp;
            }
        }
    }

    float dh_x = h1 - h0;
    float dh_y = h2 - h0;
    rt_fast_wrf32(out_height_ptr, h0 - base_z);

    int32_t foam_flag = (int32_t)rt_fast_rd32(0x07AE9FCCu);
    if (foam_flag > 0) {
        uint32_t call_sp  = (orig_esp - 0x40u) & ~0xFu;
        uint32_t out_th_p = call_sp + 0x20u;
        union { double d; uint64_t u; } uwx, uwy;
        uwx.d = (double)px + rt_fast_rdf64(water + 0x78u);
        uwy.d = (double)py + rt_fast_rdf64(water + 0x80u);
        rt_fast_wr32(call_sp + 0x00u, 0x005A98C7u);
        rt_fast_wr32(call_sp + 0x04u, out_th_p);
        rt_fast_wr32(call_sp + 0x08u, (uint32_t)uwx.u);
        rt_fast_wr32(call_sp + 0x0Cu, (uint32_t)(uwx.u >> 32));
        rt_fast_wr32(call_sp + 0x10u, (uint32_t)uwy.u);
        rt_fast_wr32(call_sp + 0x14u, (uint32_t)(uwy.u >> 32));
        c->r[0] = (uint32_t)foam_flag;
        c->r[1] = out_height_ptr;
        c->r[2] = out_th_p;
        c->r[6] = water;
        c->r[4] = call_sp;
        hle_call_guest(c, 0x0058C0B0u);

        double th    = rt_fast_rdf64(out_th_p);
        double diff  = fabs(((double)h0 + rt_fast_rdf64(water + 0x88u)) - th);
        double limit = (double)(rt_fast_rdf32(water + 0xC0u) * rt_fast_rdf32(0x006A6B38u));
        if (diff > limit) {
            rt_fast_wr32(out_foam_ptr, 0u);
        } else {
            double c_one_d = rt_fast_rdf64(0x006A6AD0u);
            rt_fast_wrf32(out_foam_ptr, (float)(c_one_d - diff / limit));
        }
    } else {
        rt_fast_wr32(out_foam_ptr, 0u);
    }

    float nx = -(step_d * dh_x);
    float ny = -(step_d * dh_y);
    float nz = step_d * step_d;
    float len2 = nx * nx + ny * ny + nz * nz;
    if (len2 > 0.0f) {
        float inv_len = 1.0f / sqrtf(len2);
        nx *= inv_len;
        ny *= inv_len;
        nz *= inv_len;
    }
    rt_fast_wrf32(out_norm_ptr + 0x00u, nx);
    rt_fast_wrf32(out_norm_ptr + 0x04u, ny);
    rt_fast_wrf32(out_norm_ptr + 0x08u, nz);

    if (g_hle_5A9520_hits == 0u)
        igi2_logf("HLE", "0x005A9520 fast-trig water wave evaluator active! (v52)");
    g_hle_5A9520_hits++;

    c->r[0] = out_norm_ptr;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

/* v46: Native C HLE for 0x0055FB50 (#2, 5.6ms self, character skeletal mesh skinning) */
static uint32_t g_hle_55FB50_hits = 0u;
/* v53: Lazy per-mesh bone matrix cache (pre-bakes bind_orig into translation) */
static float    g_55fb50_bmat[256][12];
static uint32_t g_55fb50_bgen[256];
static uint32_t g_55fb50_cur_gen = 0u;

static inline const float *hle_55fb50_get_bone(uint32_t bid, uint32_t bind_orig, uint32_t bones) {
    float *m = g_55fb50_bmat[bid];
    if (__builtin_expect(g_55fb50_bgen[bid] != g_55fb50_cur_gen, 0)) {
        uint32_t bp = bind_orig + bid * 12u;
        uint32_t bm = bones + bid * 0x50u;
        uint8_t *bp_p = hle_try_page_ptr(bp, 12u);
        uint8_t *bm_p = hle_try_page_ptr(bm, 0x34u);
        float bx, by, bz, tx, ty, tz, m00, m01, m02, m10, m11, m12, m20, m21, m22;
        if (__builtin_expect(bp_p != NULL, 1)) {
            bx = hle_le_rdf32(bp_p + 0x00u); by = hle_le_rdf32(bp_p + 0x04u); bz = hle_le_rdf32(bp_p + 0x08u);
        } else {
            bx = rt_fast_rdf32(bp + 0x00u); by = rt_fast_rdf32(bp + 0x04u); bz = rt_fast_rdf32(bp + 0x08u);
        }
        if (__builtin_expect(bm_p != NULL, 1)) {
            tx  = hle_le_rdf32(bm_p + 0x00u); ty  = hle_le_rdf32(bm_p + 0x04u); tz  = hle_le_rdf32(bm_p + 0x08u);
            m00 = hle_le_rdf32(bm_p + 0x10u); m01 = hle_le_rdf32(bm_p + 0x14u); m02 = hle_le_rdf32(bm_p + 0x18u);
            m10 = hle_le_rdf32(bm_p + 0x1Cu); m11 = hle_le_rdf32(bm_p + 0x20u); m12 = hle_le_rdf32(bm_p + 0x24u);
            m20 = hle_le_rdf32(bm_p + 0x28u); m21 = hle_le_rdf32(bm_p + 0x2Cu); m22 = hle_le_rdf32(bm_p + 0x30u);
        } else {
            tx  = rt_fast_rdf32(bm + 0x00u); ty  = rt_fast_rdf32(bm + 0x04u); tz  = rt_fast_rdf32(bm + 0x08u);
            m00 = rt_fast_rdf32(bm + 0x10u); m01 = rt_fast_rdf32(bm + 0x14u); m02 = rt_fast_rdf32(bm + 0x18u);
            m10 = rt_fast_rdf32(bm + 0x1Cu); m11 = rt_fast_rdf32(bm + 0x20u); m12 = rt_fast_rdf32(bm + 0x24u);
            m20 = rt_fast_rdf32(bm + 0x28u); m21 = rt_fast_rdf32(bm + 0x2Cu); m22 = rt_fast_rdf32(bm + 0x30u);
        }
        m[0]  = m00; m[1]  = m01; m[2]  = m02;
        m[3]  = m10; m[4]  = m11; m[5]  = m12;
        m[6]  = m20; m[7]  = m21; m[8]  = m22;
        m[9]  = tx - (bx * m00 + by * m01 + bz * m02);
        m[10] = ty - (bx * m10 + by * m11 + bz * m12);
        m[11] = tz - (bx * m20 + by * m21 + bz * m22);
        g_55fb50_bgen[bid] = g_55fb50_cur_gen;
    }
    return m;
}

/* v62: 2-frame staggered skinning cache (16 slots x 32 KB = 512 KB static BSS).
 * Outdoor actors <= 32 KB reuse previous frame's skinned VB via memcpy every 2nd frame;
 * high-poly first-person weapon/hands (> 32 KB) and indoor scenes stay 100% full-rate. */
/* v84: 8 slots x 32 KB = 256 KB (fits inside Cell PPU 512 KB L2 cache, frees 768 KB LV2 RAM) */
#define SKIN_CACHE_SLOTS 16u /* v86: 8 sets x 2 ways (stops enemy skin cache thrashing) */
#define SKIN_CACHE_MAX_B 32768u
typedef struct {
    uint32_t mesh_ptr;
    uint32_t skel_ptr;
    uint32_t use_rigid;
    int32_t  nverts;
    uint32_t frame;
} SkinCacheSlot;
static SkinCacheSlot g_skin_slots[SKIN_CACHE_SLOTS];
static uint8_t       g_skin_buf[SKIN_CACHE_SLOTS][SKIN_CACHE_MAX_B];
static uint32_t      g_skin_cache_hits = 0u;

static void hle_0055FB50(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_ebx = c->r[3];
    uint32_t saved_ebp = c->r[5];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    uint32_t mesh_ptr  = rt_fast_rd32(orig_esp + 0x04u);
    uint32_t skel_ptr  = rt_fast_rd32(orig_esp + 0x0Cu);
    uint32_t use_rigid = rt_fast_rd32(orig_esp + 0x10u);
    int32_t  nverts    = (int32_t)rt_fast_rd32(mesh_ptr + 0x10u);
    if (nverts < 0 || nverts > 0xFA0) nverts = 0;

    static uint32_t g_hle_55FB50_rigid_hits = 0u;
    if (use_rigid && g_hle_55FB50_rigid_hits == 0u) {
        g_hle_55FB50_rigid_hits = 1u;
        igi2_logf("HLE", "0x0055FB50 rigid=1 enter (v53, nv=%d mesh=0x%08X)", (int)nverts, mesh_ptr);
    }

    uint32_t call_sp     = (orig_esp - 0x40u) & ~0xFu;
    uint32_t slot_vb_ptr = call_sp + 0x20u;
    uint32_t slot_handle = call_sp + 0x24u;
    uint32_t pool_va     = use_rigid ? 0x084B82A0u : 0x084B82F0u;

    rt_fast_wr32(slot_vb_ptr, 0u);
    rt_fast_wr32(slot_handle, 0u);
    rt_fast_wr32(call_sp + 0x00u, use_rigid ? 0x0055FBA2u : 0x0055FD44u);
    rt_fast_wr32(call_sp + 0x04u, slot_handle);
    rt_fast_wr32(call_sp + 0x08u, (uint32_t)nverts);
    c->r[0] = (uint32_t)nverts;
    c->r[1] = use_rigid ? slot_handle : 0u;
    c->r[2] = use_rigid ? c->r[2] : slot_handle;
    c->r[3] = mesh_ptr;
    c->r[5] = 0u;
    c->r[6] = pool_va;
    c->r[7] = slot_vb_ptr;
    c->r[4] = call_sp;
    hle_call_guest(c, 0x00450420u);

    uint32_t out_vb     = rt_fast_rd32(slot_vb_ptr);
    uint32_t out_handle = rt_fast_rd32(slot_handle);
    uint32_t used_fast  = 0u;

    if (nverts > 0 && out_vb != 0u) {
        uint32_t nv_u      = (uint32_t)nverts;
        uint32_t vtx_stride = use_rigid ? 0x20u : 0x24u;
        uint32_t byte_len  = nv_u * vtx_stride;
        uint32_t cur_frame = g_present_frame_count; /* v73: always-on counter (fixes indoor pose freeze!) */
        uint8_t *cache_dst = (cur_frame != 0u && byte_len <= SKIN_CACHE_MAX_B)
                             ? hle_try_page_ptr(out_vb, byte_len) : NULL;
        uint32_t set_base  = (((mesh_ptr >> 4) ^ (skel_ptr >> 4)) & 7u) * 2u;
        uint32_t slot_idx  = set_base;
        SkinCacheSlot *s0  = &g_skin_slots[set_base];
        SkinCacheSlot *s1  = &g_skin_slots[set_base + 1u];
        SkinCacheSlot *sc  = s0;
        if (s1->mesh_ptr == mesh_ptr && s1->skel_ptr == skel_ptr &&
            s1->use_rigid == use_rigid && s1->nverts == nverts) {
            slot_idx = set_base + 1u;
            sc = s1;
        } else if (!(s0->mesh_ptr == mesh_ptr && s0->skel_ptr == skel_ptr &&
                     s0->use_rigid == use_rigid && s0->nverts == nverts)) {
            if (s1->frame < s0->frame) { slot_idx = set_base + 1u; sc = s1; }
        }
        if (cache_dst != NULL &&
            sc->mesh_ptr == mesh_ptr && sc->skel_ptr == skel_ptr &&
            sc->use_rigid == use_rigid && sc->nverts == nverts &&
            (cur_frame - sc->frame) >= 1u && (cur_frame - sc->frame) <= 2u) {
            memcpy(cache_dst, g_skin_buf[slot_idx], byte_len);
            used_fast = 2u;
            if (g_skin_cache_hits == 0u) {
                igi2_logf("HLE", "0x0055FB50 v62 staggered skinning cache HIT (nv=%d bytes=%u)",
                          (int)nverts, (unsigned)byte_len);
            }
            g_skin_cache_hits++;
            goto skin_done_55fb50;
        }

        uint32_t geom      = rt_fast_rd32(mesh_ptr + 0x18u);
        uint32_t src_verts = rt_fast_rd32(geom + 0x00u);
        uint32_t bind_orig = rt_fast_rd32(geom + 0x08u);
        uint32_t bones     = rt_fast_rd32(skel_ptr + 0x13Cu);

        if (++g_55fb50_cur_gen == 0u) {
            memset(g_55fb50_bgen, 0, sizeof(g_55fb50_bgen));
            g_55fb50_cur_gen = 1u;
        }

        if (use_rigid) {
            const uint8_t *sv_p  = hle_try_page_ptr(src_verts, nv_u * 0x28u);
            uint8_t       *dst_p = hle_try_page_ptr(out_vb,    nv_u * 0x20u);
            if (__builtin_expect(sv_p != NULL && dst_p != NULL, 1)) {
                used_fast = 1u;
                uint32_t last_bid = 0xFFFFFFFFu;
                const float *m = NULL;
                for (int32_t i = 0; i < nverts; i++, sv_p += 0x28u, dst_p += 0x20u) {
                    uint32_t bid = hle_le_rd32(sv_p + 0x20u) & 0xFFu;
                    if (bid != last_bid) {
                        last_bid = bid;
                        m = hle_55fb50_get_bone(bid, bind_orig, bones);
                    }
                    float vx = hle_le_rdf32(sv_p + 0x00u);
                    float vy = hle_le_rdf32(sv_p + 0x04u);
                    float vz = hle_le_rdf32(sv_p + 0x08u);
                    hle_le_wrf32(dst_p + 0x00u, vx * m[0] + vy * m[1] + vz * m[2] + m[9]);
                    hle_le_wrf32(dst_p + 0x04u, vx * m[3] + vy * m[4] + vz * m[5] + m[10]);
                    hle_le_wrf32(dst_p + 0x08u, vx * m[6] + vy * m[7] + vz * m[8] + m[11]);

                    float nx = hle_le_rdf32(sv_p + 0x0Cu);
                    float ny = hle_le_rdf32(sv_p + 0x10u);
                    float nz = hle_le_rdf32(sv_p + 0x14u);
                    hle_le_wrf32(dst_p + 0x0Cu, nx * m[0] + ny * m[1] + nz * m[2]);
                    hle_le_wrf32(dst_p + 0x10u, nx * m[3] + ny * m[4] + nz * m[5]);
                    hle_le_wrf32(dst_p + 0x14u, nx * m[6] + ny * m[7] + nz * m[8]);

                    hle_le_wr32(dst_p + 0x18u, hle_le_rd32(sv_p + 0x18u));
                    hle_le_wr32(dst_p + 0x1Cu, hle_le_rd32(sv_p + 0x1Cu));
                }
            } else {
                uint32_t dst = out_vb;
                uint32_t sv  = src_verts;
                for (int32_t i = 0; i < nverts; i++, sv += 0x28u, dst += 0x20u) {
                    uint32_t bid = rt_fast_rd32(sv + 0x20u) & 0xFFu;
                    const float *m = hle_55fb50_get_bone(bid, bind_orig, bones);
                    float vx = rt_fast_rdf32(sv + 0x00u);
                    float vy = rt_fast_rdf32(sv + 0x04u);
                    float vz = rt_fast_rdf32(sv + 0x08u);
                    rt_fast_wrf32(dst + 0x00u, vx * m[0] + vy * m[1] + vz * m[2] + m[9]);
                    rt_fast_wrf32(dst + 0x04u, vx * m[3] + vy * m[4] + vz * m[5] + m[10]);
                    rt_fast_wrf32(dst + 0x08u, vx * m[6] + vy * m[7] + vz * m[8] + m[11]);

                    float nx = rt_fast_rdf32(sv + 0x0Cu);
                    float ny = rt_fast_rdf32(sv + 0x10u);
                    float nz = rt_fast_rdf32(sv + 0x14u);
                    rt_fast_wrf32(dst + 0x0Cu, nx * m[0] + ny * m[1] + nz * m[2]);
                    rt_fast_wrf32(dst + 0x10u, nx * m[3] + ny * m[4] + nz * m[5]);
                    rt_fast_wrf32(dst + 0x14u, nx * m[6] + ny * m[7] + nz * m[8]);

                    rt_fast_wr32(dst + 0x18u, rt_fast_rd32(sv + 0x18u));
                    rt_fast_wr32(dst + 0x1Cu, rt_fast_rd32(sv + 0x1Cu));
                }
            }
        } else {
            uint32_t counts_arr = rt_fast_rd32(geom + 0x0Cu);
            uint32_t colors_arr = rt_fast_rd32(skel_ptr + 0x188u);
            float    w_scale    = rt_fast_rdf32(0x006A6ABCu);
            float    c_one      = rt_fast_rdf32(0x006A6AA8u);
            uint32_t cnt_bytes  = ((nv_u + 15u) >> 4) * 4u;
            const uint8_t *sv_p  = hle_try_page_ptr(src_verts,  nv_u * 0x28u);
            uint8_t       *dst_p = hle_try_page_ptr(out_vb,     nv_u * 0x24u);
            const uint8_t *cnt_p = hle_try_page_ptr(counts_arr, cnt_bytes);
            const uint8_t *col_p = hle_try_page_ptr(colors_arr, nv_u * 4u);
            if (__builtin_expect(sv_p != NULL && dst_p != NULL && cnt_p != NULL && col_p != NULL, 1)) {
                used_fast = 1u;
                uint32_t cword = 0u;
                uint32_t last_bid0 = 0xFFFFFFFFu;
                const float *m0 = NULL;
                for (int32_t i = 0; i < nverts; i++, sv_p += 0x28u, dst_p += 0x24u, col_p += 4u) {
                    if (((uint32_t)i & 15u) == 0u) {
                        cword = hle_le_rd32(cnt_p + ((uint32_t)i >> 4) * 4u);
                    }
                    uint32_t last_bone = (cword >> (((uint32_t)i & 15u) * 2u)) & 3u;
                    uint32_t bids      = hle_le_rd32(sv_p + 0x20u);
                    float    vx        = hle_le_rdf32(sv_p + 0x00u);
                    float    vy        = hle_le_rdf32(sv_p + 0x04u);
                    float    vz        = hle_le_rdf32(sv_p + 0x08u);
                    uint32_t b0        = bids & 0xFFu;
                    if (b0 != last_bid0) {
                        last_bid0 = b0;
                        m0 = hle_55fb50_get_bone(b0, bind_orig, bones);
                    }

                    if (__builtin_expect(last_bone == 0u, 1)) {
                        hle_le_wrf32(dst_p + 0x00u, vx * m0[0] + vy * m0[1] + vz * m0[2] + m0[9]);
                        hle_le_wrf32(dst_p + 0x04u, vx * m0[3] + vy * m0[4] + vz * m0[5] + m0[10]);
                        hle_le_wrf32(dst_p + 0x08u, vx * m0[6] + vy * m0[7] + vz * m0[8] + m0[11]);
                    } else {
                        uint32_t wts = hle_le_rd32(sv_p + 0x24u);
                        float w0 = (float)(wts & 0xFFu) * w_scale;
                        float ox = (vx * m0[0] + vy * m0[1] + vz * m0[2] + m0[9])  * w0;
                        float oy = (vx * m0[3] + vy * m0[4] + vz * m0[5] + m0[10]) * w0;
                        float oz = (vx * m0[6] + vy * m0[7] + vz * m0[8] + m0[11]) * w0;
                        float w_sum = w0;
                        for (uint32_t b = 1u; b <= last_bone; b++) {
                            uint32_t sh  = b * 8u;
                            uint32_t bid = (bids >> sh) & 0xFFu;
                            float    w   = (b == last_bone) ? (c_one - w_sum) : ((float)((wts >> sh) & 0xFFu) * w_scale);
                            w_sum += w;
                            const float *mb = hle_55fb50_get_bone(bid, bind_orig, bones);
                            ox += (vx * mb[0] + vy * mb[1] + vz * mb[2] + mb[9])  * w;
                            oy += (vx * mb[3] + vy * mb[4] + vz * mb[5] + mb[10]) * w;
                            oz += (vx * mb[6] + vy * mb[7] + vz * mb[8] + mb[11]) * w;
                        }
                        hle_le_wrf32(dst_p + 0x00u, ox);
                        hle_le_wrf32(dst_p + 0x04u, oy);
                        hle_le_wrf32(dst_p + 0x08u, oz);
                    }

                    float nx = hle_le_rdf32(sv_p + 0x0Cu);
                    float ny = hle_le_rdf32(sv_p + 0x10u);
                    float nz = hle_le_rdf32(sv_p + 0x14u);
                    hle_le_wrf32(dst_p + 0x0Cu, nx * m0[0] + ny * m0[1] + nz * m0[2]);
                    hle_le_wrf32(dst_p + 0x10u, nx * m0[3] + ny * m0[4] + nz * m0[5]);
                    hle_le_wrf32(dst_p + 0x14u, nx * m0[6] + ny * m0[7] + nz * m0[8]);

                    hle_le_wr32(dst_p + 0x18u, hle_le_rd32(col_p));
                    hle_le_wr32(dst_p + 0x1Cu, hle_le_rd32(sv_p + 0x18u));
                    hle_le_wr32(dst_p + 0x20u, hle_le_rd32(sv_p + 0x1Cu));
                }
            } else {
                uint32_t dst = out_vb;
                uint32_t sv  = src_verts;
                for (int32_t i = 0; i < nverts; i++, sv += 0x28u, dst += 0x24u) {
                    uint32_t cword     = rt_fast_rd32(counts_arr + ((uint32_t)i >> 4) * 4u);
                    uint32_t last_bone = (cword >> (((uint32_t)i & 15u) * 2u)) & 3u;
                    uint32_t bids      = rt_fast_rd32(sv + 0x20u);
                    uint32_t wts       = rt_fast_rd32(sv + 0x24u);
                    float    vx        = rt_fast_rdf32(sv + 0x00u);
                    float    vy        = rt_fast_rdf32(sv + 0x04u);
                    float    vz        = rt_fast_rdf32(sv + 0x08u);
                    const float *m0    = hle_55fb50_get_bone(bids & 0xFFu, bind_orig, bones);

                    float ox = 0.0f, oy = 0.0f, oz = 0.0f;
                    float w_sum = 0.0f;
                    for (uint32_t b = 0u; b <= last_bone; b++) {
                        uint32_t sh  = b * 8u;
                        uint32_t bid = (bids >> sh) & 0xFFu;
                        float    w   = (b == last_bone) ? (c_one - w_sum) : ((float)((wts >> sh) & 0xFFu) * w_scale);
                        w_sum += w;
                        const float *mb = hle_55fb50_get_bone(bid, bind_orig, bones);
                        ox += (vx * mb[0] + vy * mb[1] + vz * mb[2] + mb[9])  * w;
                        oy += (vx * mb[3] + vy * mb[4] + vz * mb[5] + mb[10]) * w;
                        oz += (vx * mb[6] + vy * mb[7] + vz * mb[8] + mb[11]) * w;
                    }
                    rt_fast_wrf32(dst + 0x00u, ox);
                    rt_fast_wrf32(dst + 0x04u, oy);
                    rt_fast_wrf32(dst + 0x08u, oz);

                    float nx = rt_fast_rdf32(sv + 0x0Cu);
                    float ny = rt_fast_rdf32(sv + 0x10u);
                    float nz = rt_fast_rdf32(sv + 0x14u);
                    rt_fast_wrf32(dst + 0x0Cu, nx * m0[0] + ny * m0[1] + nz * m0[2]);
                    rt_fast_wrf32(dst + 0x10u, nx * m0[3] + ny * m0[4] + nz * m0[5]);
                    rt_fast_wrf32(dst + 0x14u, nx * m0[6] + ny * m0[7] + nz * m0[8]);

                    rt_fast_wr32(dst + 0x18u, rt_fast_rd32(colors_arr + (uint32_t)i * 4u));
                    rt_fast_wr32(dst + 0x1Cu, rt_fast_rd32(sv + 0x18u));
                    rt_fast_wr32(dst + 0x20u, rt_fast_rd32(sv + 0x1Cu));
                }
            }
        }
        if (cache_dst != NULL) {
            int was_same = (sc->mesh_ptr == mesh_ptr && sc->skel_ptr == skel_ptr &&
                            sc->use_rigid == use_rigid && sc->nverts == nverts);
            memcpy(g_skin_buf[slot_idx], cache_dst, byte_len);
            sc->mesh_ptr  = mesh_ptr;
            sc->skel_ptr  = skel_ptr;
            sc->use_rigid = use_rigid;
            sc->nverts    = nverts;
            /* Stagger initial phase 50/50 across actors to smooth frame-to-frame load */
            sc->frame     = was_same ? cur_frame : (cur_frame - (((mesh_ptr ^ skel_ptr) >> 4) & 1u));
        }
    }
skin_done_55fb50:;

    uint32_t vb_obj = rt_fast_rd32(pool_va);
    if (vb_obj != 0u) {
        uint32_t vtbl = rt_fast_rd32(vb_obj);
        rt_fast_wr32(call_sp + 0x00u, use_rigid ? 0x0055FD25u : 0x00560475u);
        rt_fast_wr32(call_sp + 0x04u, vb_obj);
        c->r[4] = call_sp;
        hle_call_guest(c, rt_fast_rd32(vtbl + 0x30u));
    }

    if (g_hle_55FB50_hits == 0u)
        igi2_logf("HLE", "0x0055FB50 native C character skinning active! (v53, nv=%d rigid=%u fast=%u vb=0x%08X)",
                  (int)nverts, use_rigid, used_fast, out_vb);
    g_hle_55FB50_hits++;

    c->r[0] = out_handle;
    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

__attribute__((used, noinline))
void igi2_hle_fn_005A9520(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005A9520u, NULL) : -1;
    hle_005A9520(c);
    if (psp >= 0) prof_pop(psp);
}
__attribute__((used, noinline))
uint64_t igi2_hle_fast_005A9520(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005A9520u, NULL) : -1;
    hle_005A9520(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}
__attribute__((used, noinline))
void igi2_hle_fn_0055FB50(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x0055FB50u, NULL) : -1;
    hle_0055FB50(c);
    if (psp >= 0) prof_pop(psp);
}
__attribute__((used, noinline))
uint64_t igi2_hle_fast_0055FB50(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x0055FB50u, NULL) : -1;
    hle_0055FB50(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

/* v72: Native C HLE for 0x0057D700 (Skeletal Bone Hierarchy Quat->Mat3x3 + QuatMul + World Pos) */
static void hle_57D700_dispatch_list(Ctx *c, uint32_t node, uint32_t tid_va, uint32_t call_sp, uint32_t ret_va) {
    if (!node || !rt_fast_rd32(node)) return;
    uint32_t sp_idx = rt_fast_rd32(0x0849C7C0u);
    for (;;) {
        uint32_t next_node = rt_fast_rd32(node);
        uint32_t push_val = 0u;
        if (next_node && rt_fast_rd32(next_node) != 0u) push_val = next_node;
        uint32_t tid = rt_fast_rd32(tid_va) * 0x1FFu;
        rt_fast_wr32(0x0849C7E0u + (sp_idx << 2), push_val);
        uint32_t slot = tid + (uint32_t)rt_fast_rd16(node + 0x24u);
        uint32_t fn = rt_fast_rd32(0x08396DC0u + (slot << 2));
        sp_idx++;
        rt_fast_wr32(0x0849C7C0u, sp_idx);
        if (fn) {
            rt_fast_wr32(call_sp + 0x00u, ret_va);
            rt_fast_wr32(call_sp + 0x04u, node);
            c->r[4] = call_sp;
            hle_call_guest(c, fn);
            sp_idx = rt_fast_rd32(0x0849C7C0u);
        }
        node = rt_fast_rd32(0x0849C7DCu + (sp_idx << 2));
        sp_idx--;
        rt_fast_wr32(0x0849C7C0u, sp_idx);
        if (!node) break;
    }
}

static void hle_0057D700(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_ebx = c->r[3];
    uint32_t saved_ebp = c->r[5];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    uint32_t obj = rt_fast_rd32(orig_esp + 0x04u);
    uint32_t dirty = rt_fast_rd32(obj + 0x120u);
    uint32_t ebp   = rt_fast_rd32(obj + 0x134u);
    if (!dirty || !ebp) {
        c->r[3] = saved_ebx; c->r[5] = saved_ebp; c->r[6] = saved_esi; c->r[7] = saved_edi;
        c->r[4] = orig_esp + 4u;
        return;
    }

    static uint32_t g_hle_57D700_hits = 0u;
    if (g_hle_57D700_hits == 0u) {
        igi2_logf("HLE", "0x0057D700 native C skeletal hierarchy HLE active! (v72, obj=0x%08X)", obj);
    }
    g_hle_57D700_hits++;

    uint32_t ebx = rt_fast_rd32(obj + 0x138u);
    uint32_t esi = rt_fast_rd32(obj + 0x13Cu);
    uint32_t edi = esi;
    uint32_t call_sp = (orig_esp - 0x40u) & ~0xFu;

    /* Pre-pass callback list */
    uint32_t pre_list = rt_fast_rd32(obj + 0x08u);
    hle_57D700_dispatch_list(c, pre_list, 0x006B0A0Cu, call_sp, 0x0057D790u);

    /* Root bone init */
    int32_t child_cnt = (int32_t)rt_fast_rd8(ebp++);
    rt_fast_wr32(esi + 0x00u, rt_fast_rd32(obj + 0x128u));
    rt_fast_wr32(esi + 0x04u, rt_fast_rd32(obj + 0x12Cu));
    rt_fast_wr32(esi + 0x08u, rt_fast_rd32(obj + 0x130u));

    for (;;) {
        uint32_t cb = rt_fast_rd32(esi + 0x4Cu);
        if (cb) {
            rt_fast_wr32(call_sp + 0x00u, 0x0057D7FAu);
            rt_fast_wr32(call_sp + 0x04u, obj);
            rt_fast_wr32(call_sp + 0x08u, edi);
            rt_fast_wr32(call_sp + 0x0Cu, esi);
            c->r[4] = call_sp;
            hle_call_guest(c, cb);
        }

        /* Quaternion at [esi+0x38..0x44] -> 3x3 rotation matrix at [esi+0x10..0x30] */
        uint8_t *esi_p = hle_try_page_ptr(esi, 0x50u);
        float qx, qy, qz, qw;
        if (__builtin_expect(esi_p != NULL, 1)) {
            qx = hle_le_rdf32(esi_p + 0x38u);
            qy = hle_le_rdf32(esi_p + 0x3Cu);
            qz = hle_le_rdf32(esi_p + 0x40u);
            qw = hle_le_rdf32(esi_p + 0x44u);
        } else {
            qx = hle_rd_f32(esi + 0x38u);
            qy = hle_rd_f32(esi + 0x3Cu);
            qz = hle_rd_f32(esi + 0x40u);
            qw = hle_rd_f32(esi + 0x44u);
        }

        float x2 = qx + qx;
        float y2 = qy + qy;
        float z2 = qz + qz;
        float xx = qx * x2;
        float yy = qy * y2;
        float zz = qz * z2;
        float xy = qx * y2;
        float xz = qx * z2;
        float yz = qy * z2;
        float xw = qw * x2;
        float yw = qw * y2;
        float zw = qw * z2;

        if (__builtin_expect(esi_p != NULL, 1)) {
            hle_le_wrf32(esi_p + 0x10u, 1.0f - yy - zz);
            hle_le_wrf32(esi_p + 0x14u, xy - zw);
            hle_le_wrf32(esi_p + 0x18u, yw + xz);
            hle_le_wrf32(esi_p + 0x1Cu, xy + zw);
            hle_le_wrf32(esi_p + 0x20u, 1.0f - xx - zz);
            hle_le_wrf32(esi_p + 0x24u, yz - xw);
            hle_le_wrf32(esi_p + 0x28u, xz - yw);
            hle_le_wrf32(esi_p + 0x2Cu, yz + xw);
            hle_le_wrf32(esi_p + 0x30u, 1.0f - xx - yy);
        } else {
            hle_wr_f32(esi + 0x10u, 1.0f - yy - zz);
            hle_wr_f32(esi + 0x14u, xy - zw);
            hle_wr_f32(esi + 0x18u, yw + xz);
            hle_wr_f32(esi + 0x1Cu, xy + zw);
            hle_wr_f32(esi + 0x20u, 1.0f - xx - zz);
            hle_wr_f32(esi + 0x24u, yz - xw);
            hle_wr_f32(esi + 0x28u, xz - yw);
            hle_wr_f32(esi + 0x2Cu, yz + xw);
            hle_wr_f32(esi + 0x30u, 1.0f - xx - yy);
        }

        esi += 0x50u;
        ebx += 0x0Cu;

        while (child_cnt <= 0) {
            edi += 0x50u;
            if (edi == esi) goto done_bones;
            child_cnt = (int32_t)rt_fast_rd8(ebp++);
        }
        child_cnt--;

        /* v84: Direct page pointers for bone child quaternion + world pos (kills 24 lookups/bone) */
        const uint8_t *ep = hle_try_page_ptr(edi, 0x48u);
        uint8_t       *sp = hle_try_page_ptr(esi, 0x48u);
        const uint8_t *bp = hle_try_page_ptr(ebx, 0x0Cu);
        if (__builtin_expect(ep && sp && bp, 1)) {
            float px = hle_le_rdf32(ep + 0x38u), py = hle_le_rdf32(ep + 0x3Cu);
            float pz = hle_le_rdf32(ep + 0x40u), pw = hle_le_rdf32(ep + 0x44u);
            float cx = hle_le_rdf32(sp + 0x38u), cy = hle_le_rdf32(sp + 0x3Cu);
            float cz = hle_le_rdf32(sp + 0x40u), cw = hle_le_rdf32(sp + 0x44u);
            hle_le_wrf32(sp + 0x38u, pw * cx + px * cw + py * cz - pz * cy);
            hle_le_wrf32(sp + 0x3Cu, pw * cy - px * cz + py * cw + pz * cx);
            hle_le_wrf32(sp + 0x40u, pw * cz + px * cy - py * cx + pz * cw);
            hle_le_wrf32(sp + 0x44u, pw * cw - px * cx - py * cy - pz * cz);
            float ox = hle_le_rdf32(bp + 0x00u), oy = hle_le_rdf32(bp + 0x04u), oz = hle_le_rdf32(bp + 0x08u);
            float m00 = hle_le_rdf32(ep + 0x10u), m01 = hle_le_rdf32(ep + 0x14u), m02 = hle_le_rdf32(ep + 0x18u);
            float m10 = hle_le_rdf32(ep + 0x1Cu), m11 = hle_le_rdf32(ep + 0x20u), m12 = hle_le_rdf32(ep + 0x24u);
            float m20 = hle_le_rdf32(ep + 0x28u), m21 = hle_le_rdf32(ep + 0x2Cu), m22 = hle_le_rdf32(ep + 0x30u);
            hle_le_wrf32(sp + 0x00u, hle_le_rdf32(ep + 0x00u) + m00 * ox + m01 * oy + m02 * oz);
            hle_le_wrf32(sp + 0x04u, hle_le_rdf32(ep + 0x04u) + m10 * ox + m11 * oy + m12 * oz);
            hle_le_wrf32(sp + 0x08u, hle_le_rdf32(ep + 0x08u) + m20 * ox + m21 * oy + m22 * oz);
        } else {
            float px = hle_rd_f32(edi + 0x38u), py = hle_rd_f32(edi + 0x3Cu);
            float pz = hle_rd_f32(edi + 0x40u), pw = hle_rd_f32(edi + 0x44u);
            float cx = hle_rd_f32(esi + 0x38u), cy = hle_rd_f32(esi + 0x3Cu);
            float cz = hle_rd_f32(esi + 0x40u), cw = hle_rd_f32(esi + 0x44u);
            hle_wr_f32(esi + 0x38u, pw * cx + px * cw + py * cz - pz * cy);
            hle_wr_f32(esi + 0x3Cu, pw * cy - px * cz + py * cw + pz * cx);
            hle_wr_f32(esi + 0x40u, pw * cz + px * cy - py * cx + pz * cw);
            hle_wr_f32(esi + 0x44u, pw * cw - px * cx - py * cy - pz * cz);
            float ox = hle_rd_f32(ebx + 0x00u), oy = hle_rd_f32(ebx + 0x04u), oz = hle_rd_f32(ebx + 0x08u);
            float m00 = hle_rd_f32(edi + 0x10u), m01 = hle_rd_f32(edi + 0x14u), m02 = hle_rd_f32(edi + 0x18u);
            float m10 = hle_rd_f32(edi + 0x1Cu), m11 = hle_rd_f32(edi + 0x20u), m12 = hle_rd_f32(edi + 0x24u);
            float m20 = hle_rd_f32(edi + 0x28u), m21 = hle_rd_f32(edi + 0x2Cu), m22 = hle_rd_f32(edi + 0x30u);
            hle_wr_f32(esi + 0x00u, hle_rd_f32(edi + 0x00u) + m00 * ox + m01 * oy + m02 * oz);
            hle_wr_f32(esi + 0x04u, hle_rd_f32(edi + 0x04u) + m10 * ox + m11 * oy + m12 * oz);
            hle_wr_f32(esi + 0x08u, hle_rd_f32(edi + 0x08u) + m20 * ox + m21 * oy + m22 * oz);
        }
    }

done_bones:
    rt_fast_wr32(obj + 0x120u, 0u);
    hle_57D700_dispatch_list(c, rt_fast_rd32(obj + 0x08u), 0x006B0850u, call_sp, 0x0057DA5Fu);
    uint32_t sub = rt_fast_rd32(obj + 0x78u);
    if (sub) {
        hle_57D700_dispatch_list(c, rt_fast_rd32(sub + 0x08u), 0x006B0850u, call_sp, 0x0057DACFu);
    }

    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

__attribute__((used, noinline))
void igi2_hle_fn_0057D700(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x0057D700u, NULL) : -1;
    hle_0057D700(c);
    if (psp >= 0) prof_pop(psp);
}
__attribute__((used, noinline))
uint64_t igi2_hle_fast_0057D700(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x0057D700u, NULL) : -1;
    hle_0057D700(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

/* v72: Native C HLE for 0x005E3390 (Render Command-Queue Push + Indirect Dispatch) */
static void hle_005E3390(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_esi = c->r[6];
    uint32_t arg0      = rt_fast_rd32(orig_esp + 0x04u);

    static uint32_t g_hle_5E3390_hits = 0u;
    if (g_hle_5E3390_hits == 0u) {
        igi2_logf("HLE", "0x005E3390 native C render cmd-queue HLE active! (v72)");
    }
    g_hle_5E3390_hits++;

    uint32_t cur  = rt_fast_rd32(0x0073D314u);
    uint32_t base = rt_fast_rd32(0x0073D318u);
    uint32_t peak = rt_fast_rd32(0x0834E064u);
    uint32_t slot = cur;
    uint32_t nxt  = cur + 0x10u;
    rt_fast_wr32(0x0073D314u, nxt);

    uint32_t used = nxt - base;
    if (used > peak) {
        rt_fast_wr32(0x0834E064u, used);
        if (used > rt_fast_rd32(0x006B9E3Cu)) {
            slot = 0u;
        }
    }

    uint32_t idx = rt_fast_rd32(0x07DDD3F8u);
    if (slot) {
        rt_fast_wr32(slot + 0x04u, idx);
        rt_fast_wr32(slot + 0x0Cu, arg0);
    }

    uint32_t fn = rt_fast_rd32(0x084B9C24u + (idx << 2));
    if (fn && slot) {
        uint32_t call_sp = orig_esp - 12u;
        rt_fast_wr32(call_sp + 0x00u, 0x005E33D8u);
        rt_fast_wr32(call_sp + 0x04u, slot);
        c->r[0] = idx;
        c->r[1] = arg0;
        c->r[2] = base;
        c->r[6] = slot;
        c->r[4] = call_sp;
        hle_call_guest(c, fn);
    }

    rt_fast_wr32(0x0834E068u, slot);
    rt_fast_wr32(0x0834DB18u, 0u);
    rt_fast_wr32(0x0866F560u, 0u);

    c->r[6] = saved_esi;
    c->r[4] = orig_esp + 4u;
}

__attribute__((used, noinline))
void igi2_hle_fn_005E3390(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005E3390u, NULL) : -1;
    hle_005E3390(c);
    if (psp >= 0) prof_pop(psp);
}
__attribute__((used, noinline))
uint64_t igi2_hle_fast_005E3390(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005E3390u, NULL) : -1;
    hle_005E3390(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}


/* v87: Native C HLE for 0x005E31F0 + 0x005E3070 (Render-Queue 4-Pass Radix Sort + Batch Dispatch)
 * Real PS3 v86 [PROF] showed 0x005E31F0 eating 40.8-46.4ms self/frame in recompiled radix sort! */
typedef struct RQItem {
    uint32_t fn;
    uint32_t arg;
    uint32_t key;
} RQItem;

static RQItem  *g_rq_buf_a = NULL;
static RQItem  *g_rq_buf_b = NULL;
static uint32_t g_rq_cap   = 0u;

static void hle_005E3070_native(uint32_t arr_va, int32_t cnt) {
    if (cnt <= 0) return;
    uint32_t n = (uint32_t)cnt;
    if (n > g_rq_cap) {
        uint32_t new_cap = g_rq_cap ? g_rq_cap : 4096u;
        while (new_cap < n) new_cap <<= 1;
        RQItem *na = (RQItem *)realloc(g_rq_buf_a, (size_t)new_cap * sizeof(RQItem));
        RQItem *nb = (RQItem *)realloc(g_rq_buf_b, (size_t)new_cap * sizeof(RQItem));
        if (!na || !nb) {
            if (na) g_rq_buf_a = na;
            if (nb) g_rq_buf_b = nb;
            return;
        }
        g_rq_buf_a = na;
        g_rq_buf_b = nb;
        g_rq_cap   = new_cap;
    }

    uint32_t hist[4][256];
    memset(hist, 0, sizeof(hist));

    RQItem *a = g_rq_buf_a;
    uint32_t p = arr_va;
    for (uint32_t i = 0; i < n; i++, p += 12u) {
        uint32_t fn  = rt_fast_rd32(p + 0u);
        uint32_t arg = rt_fast_rd32(p + 4u);
        uint32_t k   = rt_fast_rd32(p + 8u);
        if ((k & 0x80000000u) == 0u) k ^= 0x7FFFFFFFu;
        a[i].fn  = fn;
        a[i].arg = arg;
        a[i].key = k;
        hist[0][k & 0xFFu]++;
        hist[1][(k >> 8) & 0xFFu]++;
        hist[2][(k >> 16) & 0xFFu]++;
        hist[3][(k >> 24) & 0xFFu]++;
    }

    RQItem *src = g_rq_buf_a;
    RQItem *dst = g_rq_buf_b;
    if (n > 1u) {
        for (uint32_t pass = 0; pass < 4u; pass++) {
            uint32_t shift = pass << 3;
            uint32_t b0 = (src[0].key >> shift) & 0xFFu;
            if (hist[pass][b0] == n) continue; /* All keys identical in this byte: skip pass */

            uint32_t sum = 0u;
            for (uint32_t j = 0; j < 256u; j++) {
                uint32_t c = hist[pass][j];
                hist[pass][j] = sum;
                sum += c;
            }
            for (uint32_t i = 0; i < n; i++) {
                uint32_t b = (src[i].key >> shift) & 0xFFu;
                dst[hist[pass][b]++] = src[i];
            }
            RQItem *tmp = src;
            src = dst;
            dst = tmp;
        }
    }

    p = arr_va;
    for (uint32_t i = 0; i < n; i++, p += 12u) {
        rt_fast_wr32(p + 0u, src[i].fn);
        rt_fast_wr32(p + 4u, src[i].arg);
        rt_fast_wr32(p + 8u, src[i].key);
    }
}

static void hle_005E31F0(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t arg0      = rt_fast_rd32(orig_esp + 0x04u);
    if (!arg0) {
        c->r[0] = 0u;
        c->r[4] = orig_esp + 4u;
        return;
    }

    static uint32_t g_hle_5E31F0_hits = 0u;
    if (g_hle_5E31F0_hits == 0u) {
        igi2_logf("HLE", "0x005E31F0 native C radix-sort + render-queue HLE active! (v87)");
    }
    g_hle_5E31F0_hits++;

    uint32_t saved_ebx = c->r[3];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    uint32_t edi = rt_fast_rd32(arg0 + 0x0Cu);
    uint32_t cnt_u = rt_fast_rd32(edi);
    if (cnt_u != 0u) {
        uint32_t arr_va = edi + 0x08u;
        hle_005E3070_native(arr_va, (int32_t)cnt_u);

        int32_t  cnt    = (int32_t)rt_fast_rd32(edi);
        uint32_t cur_fn = rt_fast_rd32(arr_va);
        uint32_t call_sp = orig_esp - 24u;
        uint32_t esi = arr_va;

        for (int32_t i = 0; i < cnt; i++, esi += 0x0Cu) {
            uint32_t entry_fn = rt_fast_rd32(esi);
            if (entry_fn != cur_fn) {
                if (cur_fn) {
                    rt_fast_wr32(call_sp + 0x00u, 0x005E3228u);
                    rt_fast_wr32(call_sp + 0x04u, 0u);
                    c->r[4] = call_sp;
                    hle_call_guest(c, cur_fn);
                }
            }
            uint32_t entry_arg = rt_fast_rd32(esi + 0x04u);
            if (entry_fn) {
                rt_fast_wr32(call_sp + 0x00u, 0x005E3231u);
                rt_fast_wr32(call_sp + 0x04u, entry_arg);
                c->r[0] = entry_arg;
                c->r[4] = call_sp;
                hle_call_guest(c, entry_fn);
            }
            cur_fn = rt_fast_rd32(esi);
            cnt    = (int32_t)rt_fast_rd32(edi);
        }

        if (cur_fn) {
            rt_fast_wr32(call_sp + 0x00u, 0x005E3244u);
            rt_fast_wr32(call_sp + 0x04u, 0u);
            c->r[4] = call_sp;
            hle_call_guest(c, cur_fn);
        }
        rt_fast_wr32(edi, 0u);
    }

    rt_fast_wr32(0x0834DB1Cu, 0u);

    c->r[3] = saved_ebx;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

__attribute__((used, noinline))
void igi2_hle_fn_005E31F0(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005E31F0u, NULL) : -1;
    hle_005E31F0(c);
    if (psp >= 0) prof_pop(psp);
}
__attribute__((used, noinline))
uint64_t igi2_hle_fast_005E31F0(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005E31F0u, NULL) : -1;
    hle_005E31F0(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}


/* v89: Native C HLE for 0x005BA0A0 (2D KD-Tree Object/Prop Query Traversal)
 * Real PS3 v86 [PROF] #4 showed 0x005BA0A0 eating 15.9ms self/frame (35 calls/f)! */
typedef struct KDFrame5BA0A0 {
    uint32_t node;
    float    b[4];
    int32_t  depth;
} KDFrame5BA0A0;

static inline uint32_t f32_to_u32_5ba(float f) {
    uint32_t u;
    memcpy(&u, &f, 4);
    return u;
}

static inline int aabb_hit_5ba(float b0, float b1, float b2, float b3, double pad,
                               float qx1, float qy1, float qx2, float qy2) {
    return ((double)qx2 > (double)b1 - pad) &&
           ((double)qx1 < (double)b0 + pad) &&
           ((double)qy2 > (double)b3 - pad) &&
           ((double)qy1 < (double)b2 + pad);
}

static void hle_005BA0A0(Ctx *c) {
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_ebx = c->r[3];
    uint32_t saved_ebp = c->r[5];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    uint32_t ebx       = c->r[1]; /* ecx = root_node */
    uint32_t obj       = rt_fast_rd32(orig_esp + 0x04u);
    int32_t  depth     = (int32_t)rt_fast_rd32(orig_esp + 0x08u);
    float    b[4];
    b[1] = hle_rd_f32(orig_esp + 0x0Cu); /* [ebp+0x10] min_x */
    b[3] = hle_rd_f32(orig_esp + 0x10u); /* [ebp+0x14] min_y */
    b[0] = hle_rd_f32(orig_esp + 0x14u); /* [ebp+0x18] max_x */
    b[2] = hle_rd_f32(orig_esp + 0x18u); /* [ebp+0x1C] max_y */
    uint32_t query_ptr = rt_fast_rd32(orig_esp + 0x1Cu);

    static uint32_t g_hle_5BA0A0_hits = 0u;
    if (g_hle_5BA0A0_hits == 0u) {
        igi2_logf("HLE", "0x005BA0A0 native C KD-tree traversal HLE active! (v89)");
    }
    g_hle_5BA0A0_hits++;

    if (!ebx) {
        c->r[3] = saved_ebx;
        c->r[5] = saved_ebp;
        c->r[6] = saved_esi;
        c->r[7] = saved_edi;
        c->r[4] = orig_esp + 4u;
        return;
    }

    uint32_t q_inner  = rt_fast_rd32(query_ptr);
    uint32_t q_pos_va = rt_fast_rd32(q_inner);
    int32_t  q_cnt    = (int32_t)rt_fast_rd32(q_inner + 0x08u);
    uint32_t q_items  = rt_fast_rd32(q_inner + 0x24u);

    double ox_base = hle_rd_f64(obj + 0x290u);
    double oy_base = hle_rd_f64(obj + 0x298u);
    double oz_base = hle_rd_f64(obj + 0x2A0u);
    float  ref_x   = (float)(hle_rd_f64(q_pos_va + 0x00u) - ox_base);
    float  ref_y   = (float)(hle_rd_f64(q_pos_va + 0x08u) - oy_base);

    float  qx1 = hle_rd_f32(query_ptr + 0x04u);
    float  qy1 = hle_rd_f32(query_ptr + 0x08u);
    float  qx2 = hle_rd_f32(query_ptr + 0x0Cu);
    float  qy2 = hle_rd_f32(query_ptr + 0x10u);
    double pad = (double)hle_rd_f32(obj + 0x5E8u) * hle_rd_f64(0x006A6B48u);

    /* v92: Support up to 256 items (matches x86 0x7884 stack frame) */
    g_last_hle_va = 0x005BA0A0u;
    uint32_t clamped_cnt = (q_cnt > 0) ? ((q_cnt <= 256) ? (uint32_t)q_cnt : 256u) : 0u;
    uint32_t item_bytes = clamped_cnt * 0x78u;
    uint32_t frame_sz   = (0x100u + item_bytes + 15u) & ~15u;
    uint32_t frame_va   = (orig_esp - frame_sz) & ~7u;
    uint32_t lq_va      = frame_va + 0x40u;
    uint32_t lq_items   = frame_va + 0x80u;
    uint32_t call_sp    = frame_va + 0x10u;
    int      lq_inited  = 0;

    KDFrame5BA0A0 stk[256];
    int32_t sp = 0;
    int32_t hit_count = 0;
    uint32_t max_iter = 65536u;
    float d0 = 0.0f, d1 = 0.0f;

enter_node:
    if (max_iter-- == 0u) goto done_5ba;
    {
        uint32_t nd = rt_fast_rd32(ebx);
        d0 = hle_rd_f32(nd + 0x00u) - ref_x;
        d1 = hle_rd_f32(nd + 0x04u) - ref_y;
        uint32_t axis = (uint32_t)depth & 1u;
        float da = axis ? d1 : d0;
        uint32_t side = (f32_to_u32_5ba(da) >> 31) & 1u;
        uint32_t b_idx = side + (axis << 1);
        float saved_b = b[b_idx];
        uint32_t child = rt_fast_rd32(ebx + 0x10u + (side << 2));
        b[b_idx] = hle_rd_f32(nd + (axis << 2));

        while (child != 0u) {
            if (!aabb_hit_5ba(b[0], b[1], b[2], b[3], pad, qx1, qy1, qx2, qy2)) {
                break;
            }
            if (sp < 256) {
                stk[sp].node     = ebx;
                stk[sp].b[0]     = b[0];
                stk[sp].b[1]     = b[1];
                stk[sp].b[2]     = b[2];
                stk[sp].b[3]     = b[3];
                stk[sp].b[b_idx] = saved_b;
                stk[sp].depth    = depth;
                sp++;
            }
            depth++;
            ebx = child;

            nd = rt_fast_rd32(ebx);
            d0 = hle_rd_f32(nd + 0x00u) - ref_x;
            d1 = hle_rd_f32(nd + 0x04u) - ref_y;
            axis = (uint32_t)depth & 1u;
            da = axis ? d1 : d0;
            side = (f32_to_u32_5ba(da) >> 31) & 1u;
            b_idx = side + (axis << 1);
            saved_b = b[b_idx];
            b[b_idx] = hle_rd_f32(nd + (axis << 2));
            child = rt_fast_rd32(ebx + 0x10u + (side << 2));
        }
        b[b_idx] = saved_b;
    }

visit_node:
    if (max_iter-- == 0u) goto done_5ba;
    {
        uint32_t nd = rt_fast_rd32(ebx);
        float px = hle_rd_f32(nd + 0x00u);
        float py = hle_rd_f32(nd + 0x04u);
        if (aabb_hit_5ba(px, px, py, py, pad, qx1, qy1, qx2, qy2)) {
            if (!lq_inited) {
                for (uint32_t k = 0; k < 10u; k++) {
                    rt_fast_wr32(lq_va + k * 4u, rt_fast_rd32(q_inner + k * 4u));
                }
                rt_fast_wr32(lq_va + 0x1Cu, 0x20u);
                rt_fast_wr32(lq_va + 0x24u, lq_items);
                uint32_t n_dw = item_bytes >> 2;
                for (uint32_t k = 0; k < n_dw; k++) {
                    rt_fast_wr32(lq_items + k * 4u, rt_fast_rd32(q_items + k * 4u));
                }
                lq_inited = 1;
            }
            float pz = hle_rd_f32(nd + 0x08u);
            hle_wr_f64(obj + 0x168u, (double)px + ox_base);
            hle_wr_f64(obj + 0x170u, (double)py + oy_base);
            hle_wr_f64(obj + 0x178u, (double)pz + oz_base);
            for (uint32_t k = 0; k < 10u; k++) {
                rt_fast_wr32(obj + 0x1BCu + k * 4u, rt_fast_rd32(nd + 0x0Cu + k * 4u));
            }
            rt_fast_wr32(obj + 0x234u, rt_fast_rd32(nd + 0x34u));
            rt_fast_wr32(obj + 0x238u, rt_fast_rd32(nd + 0x38u));
            rt_fast_wr32(obj + 0x23Cu, rt_fast_rd32(nd + 0x3Cu));

            uint32_t type_id = (uint32_t)rt_fast_rd16(obj + 0x164u);
            uint32_t fn = rt_fast_rd32(0x0839BD98u + (type_id << 2));
            if (fn) {
                rt_fast_wr32(call_sp + 0x00u, 0x005BA3F9u);
                rt_fast_wr32(call_sp + 0x04u, obj + 0x140u);
                rt_fast_wr32(call_sp + 0x08u, lq_va);
                c->r[4] = call_sp;
                hle_call_guest(c, fn);
            }

            q_inner = rt_fast_rd32(query_ptr);
            q_cnt   = (int32_t)rt_fast_rd32(q_inner + 0x08u);
            q_items = rt_fast_rd32(q_inner + 0x24u);
            uint32_t cur_lq_items = rt_fast_rd32(lq_va + 0x24u);
            for (int32_t i = 0; i < q_cnt; i++) {
                uint32_t off = (uint32_t)i * 0x78u;
                uint32_t it  = cur_lq_items + off;
                if (rt_fast_rd32(it + 0x5Cu) != 0u && rt_fast_rd32(it) == (obj + 0x140u)) {
                    uint32_t nd2 = rt_fast_rd32(ebx);
                    hle_wr_f32(it + 0x20u, hle_rd_f32(it + 0x20u) + hle_rd_f32(nd2 + 0x00u));
                    hle_wr_f32(it + 0x24u, hle_rd_f32(it + 0x24u) + hle_rd_f32(nd2 + 0x04u));
                    hle_wr_f32(it + 0x28u, hle_rd_f32(it + 0x28u) + hle_rd_f32(nd2 + 0x08u));
                    rt_fast_wr32(it, obj);
                    uint32_t dst = q_items + off;
                    for (uint32_t k = 0; k < 30u; k++) {
                        rt_fast_wr32(dst + k * 4u, rt_fast_rd32(it + k * 4u));
                    }
                    hit_count++;
                }
            }
            if (hit_count == q_cnt) {
                goto done_5ba;
            }
            /* Refresh pad/q bounds in case callback updated them */
            pad = (double)hle_rd_f32(obj + 0x5E8u) * hle_rd_f64(0x006A6B48u);
        }

        nd = rt_fast_rd32(ebx);
        uint32_t axis = (uint32_t)depth & 1u;
        float da = axis ? d1 : d0;
        uint32_t other_side = (~(f32_to_u32_5ba(da) >> 31)) & 1u;
        uint32_t other_child = rt_fast_rd32(ebx + 0x10u + (other_side << 2));
        b[other_side + (axis << 1)] = hle_rd_f32(nd + (axis << 2));
        if (other_child != 0u && aabb_hit_5ba(b[0], b[1], b[2], b[3], pad, qx1, qy1, qx2, qy2)) {
            ebx = other_child;
            depth++;
            goto enter_node;
        }

        if (sp == 0) {
            goto done_5ba;
        }
        sp--;
        ebx   = stk[sp].node;
        b[0]  = stk[sp].b[0];
        b[1]  = stk[sp].b[1];
        b[2]  = stk[sp].b[2];
        b[3]  = stk[sp].b[3];
        depth = stk[sp].depth;
        nd    = rt_fast_rd32(ebx);
        d0    = hle_rd_f32(nd + 0x00u) - ref_x;
        d1    = hle_rd_f32(nd + 0x04u) - ref_y;
        goto visit_node;
    }

done_5ba:
    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

__attribute__((used, noinline))
void igi2_hle_fn_005BA0A0(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005BA0A0u, NULL) : -1;
    hle_005BA0A0(c);
    if (psp >= 0) prof_pop(psp);
}
__attribute__((used, noinline))
uint64_t igi2_hle_fast_005BA0A0(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005BA0A0u, NULL) : -1;
    hle_005BA0A0(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}


/* ---- v90: 0x005BA5A0 Native C Raycast KD-Tree Traversal HLE (-8.3 ms/f) ---- */
static inline int clip2d_5B9D80(float x0, float z0, float x1, float z1,
                                const float box[4], float pad) {
    float xmin = box[1] - pad;
    float zmin = box[3] - pad;
    float xmax = box[0] + pad;
    float zmax = box[2] + pad;

    uint32_t c0 = ((f32_to_u32_5ba(x0 - xmin) >> 31) & 1u)
                | (((f32_to_u32_5ba(z0 - zmin) >> 31) & 1u) << 1)
                | (((f32_to_u32_5ba(xmax - x0) >> 31) & 1u) << 2)
                | (((f32_to_u32_5ba(zmax - z0) >> 31) & 1u) << 3);
    uint32_t c1 = ((f32_to_u32_5ba(x1 - xmin) >> 31) & 1u)
                | (((f32_to_u32_5ba(z1 - zmin) >> 31) & 1u) << 1)
                | (((f32_to_u32_5ba(xmax - x1) >> 31) & 1u) << 2)
                | (((f32_to_u32_5ba(zmax - z1) >> 31) & 1u) << 3);

    if (c0 == 0u || c1 == 0u) return 0;
    if ((c0 & c1) != 0u) return 1;
    if (c0 == 5u || c1 == 10u) return 0;

    if (c0 & 1u) {
        z0 = ((z1 - z0) * (xmin - x0)) / (x1 - x0) + z0;
        if (z0 > zmin && z0 < zmax) return 0;
    }
    if (c0 & 2u) {
        x0 = ((zmin - z0) * (x1 - x0)) / (z1 - z0) + x0;
        if (x0 > xmin && x0 < xmax) return 0;
    }
    if (c0 & 4u) {
        z0 = ((xmax - x0) * (z1 - z0)) / (x1 - x0) + z0;
        if (z0 > zmin && z0 < zmax) return 0;
    }
    if (c0 & 8u) {
        float xc = ((zmax - z0) * (x1 - x0)) / (z1 - z0) + x0;
        if (xc > xmin && xc < xmax) return 0;
    }
    return 1;
}

static void hle_005BA5A0(Ctx *c) {
    static int s_logged_5ba5 = 0;
    if (!s_logged_5ba5) {
        s_logged_5ba5 = 1;
        igi2_logf("HLE", "0x005BA5A0 native C raycast KD-tree HLE active! (v90)");
    }

    uint32_t orig_esp  = c->r[4];
    uint32_t saved_ebx = c->r[3];
    uint32_t saved_ebp = c->r[5];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    uint32_t ebx   = c->r[0]; /* eax = root node */
    uint32_t obj   = rt_fast_rd32(orig_esp + 0x04u);
    int32_t  depth = (int32_t)rt_fast_rd32(orig_esp + 0x08u);
    float b[4];
    b[1] = hle_rd_f32(orig_esp + 0x0Cu);
    b[3] = hle_rd_f32(orig_esp + 0x10u);
    b[0] = hle_rd_f32(orig_esp + 0x14u);
    b[2] = hle_rd_f32(orig_esp + 0x18u);
    uint32_t query = rt_fast_rd32(orig_esp + 0x1Cu);

    if (ebx == 0u) {
        c->r[4] = orig_esp + 4u;
        return;
    }

    double ox_base = hle_rd_f64(obj + 0x290u);
    double oy_base = hle_rd_f64(obj + 0x298u);
    double oz_base = hle_rd_f64(obj + 0x2A0u);

    uint32_t p0_va = rt_fast_rd32(query + 0x00u);
    uint32_t p1_va = rt_fast_rd32(query + 0x04u);
    g_last_hle_va = 0x005BA5A0u;
    float orig_qx0 = (float)(hle_rd_f64(p0_va + 0x00u) - ox_base);
    float orig_qz0 = (float)(hle_rd_f64(p0_va + 0x08u) - oy_base);
    float qx0 = orig_qx0;
    float qz0 = orig_qz0;
    float qx1 = (float)(hle_rd_f64(p1_va + 0x00u) - ox_base);
    float qz1 = (float)(hle_rd_f64(p1_va + 0x08u) - oy_base);
    float pad = hle_rd_f32(obj + 0x5E8u) * hle_rd_f32(0x006A6CB0u);

    KDFrame5BA0A0 stk[256];
    int32_t sp = 0;
    uint32_t max_iter = 65536u;
    uint32_t call_sp = (orig_esp - 0x40u) & ~7u;

enter_node_5ba5:;
    if (max_iter-- == 0u) goto done_5ba5;
    uint32_t nd = rt_fast_rd32(ebx);
    float d0 = hle_rd_f32(nd + 0x00u) - orig_qx0;
    float d1 = hle_rd_f32(nd + 0x04u) - orig_qz0;

    for (;;) {
        uint32_t axis = (uint32_t)depth & 1u;
        float da = axis ? d1 : d0;
        uint32_t side = (f32_to_u32_5ba(da) >> 31) & 1u;
        uint32_t bidx = side + (axis << 1);
        float saved_b = b[bidx];
        b[bidx] = hle_rd_f32(nd + (axis << 2));
        uint32_t child = rt_fast_rd32(ebx + 0x10u + (side << 2));

        if (child != 0u && clip2d_5B9D80(qx0, qz0, qx1, qz1, b, pad) == 0) {
            if (sp < 256) {
                stk[sp].node  = ebx;
                stk[sp].b[0]  = b[0];
                stk[sp].b[1]  = b[1];
                stk[sp].b[2]  = b[2];
                stk[sp].b[3]  = b[3];
                stk[sp].b[bidx] = saved_b;
                stk[sp].depth = depth;
                sp++;
            }
            ebx = child;
            depth++;
            nd = rt_fast_rd32(ebx);
            d0 = hle_rd_f32(nd + 0x00u) - orig_qx0;
            d1 = hle_rd_f32(nd + 0x04u) - orig_qz0;
            continue;
        }
        b[bidx] = saved_b;
        break;
    }

visit_node_5ba5:;
    for (;;) {
        if (max_iter-- == 0u) goto done_5ba5;
        nd = rt_fast_rd32(ebx);
        float px = hle_rd_f32(nd + 0x00u);
        float py = hle_rd_f32(nd + 0x04u);
        float leaf_b[4] = { px, px, py, py };
        if (clip2d_5B9D80(qx0, qz0, qx1, qz1, leaf_b, pad) == 0) {
            float saved_best = hle_rd_f32(query + 0x1Cu);
            float pz = hle_rd_f32(nd + 0x08u);
            hle_wr_f64(obj + 0x168u, (double)px + ox_base);
            hle_wr_f64(obj + 0x170u, (double)py + oy_base);
            hle_wr_f64(obj + 0x178u, (double)pz + oz_base);
            for (uint32_t k = 0; k < 10u; k++) {
                rt_fast_wr32(obj + 0x1BCu + k * 4u, rt_fast_rd32(nd + 0x0Cu + k * 4u));
            }
            rt_fast_wr32(obj + 0x234u, rt_fast_rd32(nd + 0x34u));
            rt_fast_wr32(obj + 0x238u, rt_fast_rd32(nd + 0x38u));
            rt_fast_wr32(obj + 0x23Cu, rt_fast_rd32(nd + 0x3Cu));

            uint32_t type_id = (uint32_t)rt_fast_rd16(obj + 0x164u);
            uint32_t fn = rt_fast_rd32(0x0839B59Cu + (type_id << 2));
            if (fn) {
                rt_fast_wr32(call_sp + 0x00u, 0x005BA7FAu);
                rt_fast_wr32(call_sp + 0x04u, obj + 0x140u);
                rt_fast_wr32(call_sp + 0x08u, query);
                c->r[4] = call_sp;
                hle_call_guest(c, fn);
            }
            if (rt_fast_rd8(query + 0x14u) != 0u) {
                float cur_best = hle_rd_f32(query + 0x1Cu);
                if (cur_best < saved_best) {
                    rt_fast_wr32(query + 0x20u, 0u);
                    goto done_5ba5;
                }
            }
            /* Refresh ray endpoints / pad in case callback updated query */
            p0_va = rt_fast_rd32(query + 0x00u);
            p1_va = rt_fast_rd32(query + 0x04u);
            qx0 = (float)(hle_rd_f64(p0_va + 0x00u) - ox_base);
            qz0 = (float)(hle_rd_f64(p0_va + 0x08u) - oy_base);
            qx1 = (float)(hle_rd_f64(p1_va + 0x00u) - ox_base);
            qz1 = (float)(hle_rd_f64(p1_va + 0x08u) - oy_base);
            pad = hle_rd_f32(obj + 0x5E8u) * hle_rd_f32(0x006A6CB0u);
        }

        nd = rt_fast_rd32(ebx);
        uint32_t axis = (uint32_t)depth & 1u;
        float da = axis ? d1 : d0;
        uint32_t other_side = (~(f32_to_u32_5ba(da) >> 31)) & 1u;
        uint32_t other_child = rt_fast_rd32(ebx + 0x10u + (other_side << 2));
        b[other_side + (axis << 1)] = hle_rd_f32(nd + (axis << 2));
        if (other_child != 0u && clip2d_5B9D80(qx0, qz0, qx1, qz1, b, pad) == 0) {
            ebx = other_child;
            depth++;
            goto enter_node_5ba5;
        }

        if (sp == 0) {
            goto done_5ba5;
        }
        sp--;
        ebx   = stk[sp].node;
        b[0]  = stk[sp].b[0];
        b[1]  = stk[sp].b[1];
        b[2]  = stk[sp].b[2];
        b[3]  = stk[sp].b[3];
        depth = stk[sp].depth;
        nd    = rt_fast_rd32(ebx);
        d0    = hle_rd_f32(nd + 0x00u) - orig_qx0;
        d1    = hle_rd_f32(nd + 0x04u) - orig_qz0;
        goto visit_node_5ba5;
    }

done_5ba5:
    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

__attribute__((used, noinline))
void igi2_hle_fn_005BA5A0(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x005BA5A0u, NULL) : -1;
    hle_005BA5A0(c);
    if (psp >= 0) prof_pop(psp);
}
__attribute__((used, noinline))
uint64_t igi2_hle_fast_005BA5A0(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x005BA5A0u, NULL) : -1;
    hle_005BA5A0(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

/* ---- v90: 0x00581BA0 Native C Scene-Graph Node Visitor HLE (-4.9 ms/f) ---- */
static void hle_00581BA0(Ctx *c) {
    static int s_logged_581b = 0;
    if (!s_logged_581b) {
        s_logged_581b = 1;
        igi2_logf("HLE", "0x00581BA0 native C scene-graph visitor HLE active! (v90)");
    }

    g_last_hle_va = 0x00581BA0u;
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_ebx = c->r[3];
    uint32_t saved_ebp = c->r[5];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];
    uint32_t edi       = rt_fast_rd32(orig_esp + 0x04u);

    if (rt_fast_rd32(edi + 0x70u) == 0u) {
        c->r[4] = orig_esp + 4u;
        return;
    }

    uint32_t call_sp = (orig_esp - 0x20u) & ~7u;
    if (rt_fast_rd32(edi + 0xE0u) == 0u) {
        uint32_t ecx_val = rt_fast_rd32(0x006B084Cu);
        rt_fast_wr32(edi + 0xD8u, 0xFFFFFFFFu);
        rt_fast_wr32(edi + 0xDCu, 0u);
        rt_fast_wr32(call_sp + 0x00u, 0x00581BDEu);
        rt_fast_wr32(call_sp + 0x04u, edi + 0xD8u);
        c->r[0] = edi;
        c->r[1] = ecx_val;
        c->r[4] = call_sp;
        hle_call_guest(c, 0x0040ABF0u);

        rt_fast_wr32(call_sp + 0x00u, 0x00581BE8u);
        c->r[0] = edi;
        c->r[4] = call_sp;
        hle_call_guest(c, 0x00581FD0u);
    }

    rt_fast_wr32(call_sp + 0x00u, 0x00581BF0u);
    c->r[0] = edi;
    c->r[4] = call_sp;
    hle_call_guest(c, 0x00582350u);

    uint32_t sub = rt_fast_rd32(edi + 0x78u);
    if (sub != 0u) {
        uint32_t cur = rt_fast_rd32(sub + 0x08u);
        if (cur != 0u && rt_fast_rd32(cur) != 0u) {
            uint32_t st_idx = rt_fast_rd32(0x0849C7C0u);
            uint32_t guard1 = 32768u;
            for (; guard1-- > 0u;) {
                uint32_t nxt = rt_fast_rd32(cur);
                uint32_t push_val = (nxt != 0u && rt_fast_rd32(nxt) != 0u) ? nxt : 0u;
                uint32_t pass_base = rt_fast_rd32(0x006B0850u) * 0x1FFu;
                rt_fast_wr32(0x0849C7E0u + (st_idx << 2), push_val);
                uint32_t fn_idx = pass_base + (uint32_t)rt_fast_rd16(cur + 0x24u);
                uint32_t fn = rt_fast_rd32(0x08396DC0u + (fn_idx << 2));
                st_idx++;
                rt_fast_wr32(0x0849C7C0u, st_idx);
                if (fn != 0u) {
                    rt_fast_wr32(call_sp + 0x00u, 0x00581C47u);
                    rt_fast_wr32(call_sp + 0x04u, cur);
                    c->r[4] = call_sp;
                    hle_call_guest(c, fn);
                    st_idx = rt_fast_rd32(0x0849C7C0u);
                }
                cur = rt_fast_rd32(0x0849C7DCu + (st_idx << 2));
                st_idx--;
                rt_fast_wr32(0x0849C7C0u, st_idx);
                if (cur == 0u) break;
            }
        }
    }

    uint32_t cur2 = rt_fast_rd32(edi + 0x08u);
    if (cur2 != 0u && rt_fast_rd32(cur2) != 0u) {
        uint32_t st_idx = rt_fast_rd32(0x0849C7C0u);
        uint32_t guard2 = 32768u;
        for (; guard2-- > 0u;) {
            uint32_t nxt = rt_fast_rd32(cur2);
            uint32_t push_val = (nxt != 0u && rt_fast_rd32(nxt) != 0u) ? nxt : 0u;
            uint32_t pass_base = rt_fast_rd32(0x006B0850u) * 0x1FFu;
            rt_fast_wr32(0x0849C7E0u + (st_idx << 2), push_val);
            uint32_t fn_idx = pass_base + (uint32_t)rt_fast_rd16(cur2 + 0x24u);
            uint32_t fn = rt_fast_rd32(0x08396DC0u + (fn_idx << 2));
            st_idx++;
            rt_fast_wr32(0x0849C7C0u, st_idx);
            if (fn != 0u) {
                rt_fast_wr32(call_sp + 0x00u, 0x00581CB2u);
                rt_fast_wr32(call_sp + 0x04u, cur2);
                c->r[4] = call_sp;
                hle_call_guest(c, fn);
                st_idx = rt_fast_rd32(0x0849C7C0u);
            }
            cur2 = rt_fast_rd32(0x0849C7DCu + (st_idx << 2));
            st_idx--;
            rt_fast_wr32(0x0849C7C0u, st_idx);
            if (cur2 == 0u) break;
        }
    }

    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

__attribute__((used, noinline))
void igi2_hle_fn_00581BA0(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x00581BA0u, NULL) : -1;
    hle_00581BA0(c);
    if (psp >= 0) prof_pop(psp);
}
__attribute__((used, noinline))
uint64_t igi2_hle_fast_00581BA0(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x00581BA0u, NULL) : -1;
    hle_00581BA0(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}


/* ---- v91: 0x00550610 Native C World Render Pass Dispatcher HLE (-7.6 ms/f self) ---- */
static void hle_00550610(Ctx *c) {
    static int s_logged_5506 = 0;
    if (!s_logged_5506) {
        s_logged_5506 = 1;
        igi2_logf("HLE", "0x00550610 native C world render-pass HLE active! (v91)");
    }

    g_last_hle_va = 0x00550610u;
    uint32_t orig_esp  = c->r[4];
    uint32_t saved_ebx = c->r[3];
    uint32_t saved_ebp = c->r[5];
    uint32_t saved_esi = c->r[6];
    uint32_t saved_edi = c->r[7];

    if (rt_fast_rd8(0x0834DD21u) != 0u) {
        c->r[4] = orig_esp + 4u;
        return;
    }

    uint32_t obj = rt_fast_rd32(orig_esp + 0x04u);
    uint32_t cur = rt_fast_rd32(obj + 0x08u);
    uint32_t call_sp = (orig_esp - 0x20u) & ~7u;

    if (cur != 0u && rt_fast_rd32(cur) != 0u) {
        uint32_t st_idx = rt_fast_rd32(0x0849C7C0u);
        uint32_t guard2 = 32768u;
        for (; guard2-- > 0u;) {
            uint32_t nxt = rt_fast_rd32(cur);
            uint32_t push_val = (nxt != 0u && rt_fast_rd32(nxt) != 0u) ? nxt : 0u;
            rt_fast_wr32(0x0849C7E0u + (st_idx << 2), push_val);
            uint32_t fn = rt_fast_rd32(0x083975BCu + ((uint32_t)rt_fast_rd16(cur + 0x24u) << 2));
            st_idx++;
            rt_fast_wr32(0x0849C7C0u, st_idx);
            if (fn != 0u) {
                rt_fast_wr32(call_sp + 0x00u, 0x00550662u);
                rt_fast_wr32(call_sp + 0x04u, cur);
                c->r[4] = call_sp;
                hle_call_guest(c, fn);
                st_idx = rt_fast_rd32(0x0849C7C0u);
            }
            cur = rt_fast_rd32(0x0849C7DCu + (st_idx << 2));
            st_idx--;
            rt_fast_wr32(0x0849C7C0u, st_idx);
            if (cur == 0u) break;
        }
    }

    /* Tail-jump 0x0055067E: jmp 0x005A9280(obj) */
    rt_fast_wr32(call_sp + 0x00u, 0x00550683u);
    rt_fast_wr32(call_sp + 0x04u, obj);
    c->r[6] = saved_esi;
    c->r[4] = call_sp;
    hle_call_guest(c, 0x005A9280u);
    c->r[3] = saved_ebx;
    c->r[5] = saved_ebp;
    c->r[6] = saved_esi;
    c->r[7] = saved_edi;
    c->r[4] = orig_esp + 4u;
}

__attribute__((used, noinline))
void igi2_hle_fn_00550610(Ctx *c) {
    int psp = g_prof_active ? prof_push(0x00550610u, NULL) : -1;
    hle_00550610(c);
    if (psp >= 0) prof_pop(psp);
}
__attribute__((used, noinline))
uint64_t igi2_hle_fast_00550610(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax) {
    c->r[4] = esp; c->r[1] = ecx; c->r[0] = eax;
    int psp = g_prof_active ? prof_push(0x00550610u, NULL) : -1;
    hle_00550610(c);
    if (psp >= 0) prof_pop(psp);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

__attribute__((used)) void * const g_igi2_hle_trampolines[88] = {
    (void *)(uintptr_t)igi2_hle_fn_00579490,
    (void *)(uintptr_t)igi2_hle_fast_00579490,
    (void *)(uintptr_t)igi2_hle_fn_0057A660,
    (void *)(uintptr_t)igi2_hle_fast_0057A660,
    (void *)(uintptr_t)igi2_hle_fn_005AB030,
    (void *)(uintptr_t)igi2_hle_fast_005AB030,
    (void *)(uintptr_t)igi2_hle_fn_005BAD60,
    (void *)(uintptr_t)igi2_hle_fast_005BAD60,
    (void *)(uintptr_t)igi2_hle_fn_00588050,
    (void *)(uintptr_t)igi2_hle_fast_00588050,
    (void *)(uintptr_t)igi2_hle_fn_005BC940,
    (void *)(uintptr_t)igi2_hle_fast_005BC940,
    (void *)(uintptr_t)igi2_hle_fn_005BB910,
    (void *)(uintptr_t)igi2_hle_fast_005BB910,
    (void *)(uintptr_t)igi2_hle_fn_005BAFC0,
    (void *)(uintptr_t)igi2_hle_fast_005BAFC0,
    (void *)(uintptr_t)igi2_hle_fn_005F9950,
    (void *)(uintptr_t)igi2_hle_fast_005F9950,
    (void *)(uintptr_t)igi2_hle_fn_005921F0,
    (void *)(uintptr_t)igi2_hle_fast_005921F0,
    (void *)(uintptr_t)igi2_hle_fn_005F9860,
    (void *)(uintptr_t)igi2_hle_fast_005F9860,
    (void *)(uintptr_t)igi2_hle_fn_005F95F0,
    (void *)(uintptr_t)igi2_hle_fast_005F95F0,
    (void *)(uintptr_t)igi2_hle_fn_005F61D0,
    (void *)(uintptr_t)igi2_hle_fast_005F61D0,
    (void *)(uintptr_t)igi2_hle_fn_005FC1A0,
    (void *)(uintptr_t)igi2_hle_fast_005FC1A0,
    (void *)(uintptr_t)igi2_hle_fn_005F71E0,
    (void *)(uintptr_t)igi2_hle_fast_005F71E0,
    (void *)(uintptr_t)igi2_hle_fn_005F8790,
    (void *)(uintptr_t)igi2_hle_fast_005F8790,
    (void *)(uintptr_t)igi2_hle_fn_00591780,
    (void *)(uintptr_t)igi2_hle_fast_00591780,
    (void *)(uintptr_t)igi2_hle_fn_005E6FE0,
    (void *)(uintptr_t)igi2_hle_fast_005E6FE0,
    (void *)(uintptr_t)igi2_hle_fn_005830D0,
    (void *)(uintptr_t)igi2_hle_fast_005830D0,
    (void *)(uintptr_t)igi2_hle_fn_00580AA0,
    (void *)(uintptr_t)igi2_hle_fast_00580AA0,
    (void *)(uintptr_t)igi2_hle_fn_00509850,
    (void *)(uintptr_t)igi2_hle_fast_00509850,
    (void *)(uintptr_t)igi2_hle_fn_0059E0B0,
    (void *)(uintptr_t)igi2_hle_fast_0059E0B0,
    (void *)(uintptr_t)igi2_hle_fn_00468D90,
    (void *)(uintptr_t)igi2_hle_fast_00468D90,
    (void *)(uintptr_t)igi2_hle_fn_004E0A60,
    (void *)(uintptr_t)igi2_hle_fast_004E0A60,
    (void *)(uintptr_t)igi2_hle_fn_005351B0,
    (void *)(uintptr_t)igi2_hle_fast_005351B0,
    (void *)(uintptr_t)igi2_hle_fn_0058E380,
    (void *)(uintptr_t)igi2_hle_fast_0058E380,
    (void *)(uintptr_t)igi2_hle_fn_005FDF50,
    (void *)(uintptr_t)igi2_hle_fast_005FDF50,
    (void *)(uintptr_t)igi2_hle_fn_005CD2D0,
    (void *)(uintptr_t)igi2_hle_fast_005CD2D0,
    (void *)(uintptr_t)igi2_hle_fn_004F6280,
    (void *)(uintptr_t)igi2_hle_fast_004F6280,
    (void *)(uintptr_t)igi2_hle_fn_0058E5B0,
    (void *)(uintptr_t)igi2_hle_fast_0058E5B0,
    (void *)(uintptr_t)igi2_hle_fn_004EEF00,
    (void *)(uintptr_t)igi2_hle_fast_004EEF00,
    (void *)(uintptr_t)igi2_hle_fn_004C3EE0,
    (void *)(uintptr_t)igi2_hle_fast_004C3EE0,
    (void *)(uintptr_t)igi2_hle_fn_0055A790,
    (void *)(uintptr_t)igi2_hle_fast_0055A790,
    (void *)(uintptr_t)igi2_hle_fn_0055A810,
    (void *)(uintptr_t)igi2_hle_fast_0055A810,
    (void *)(uintptr_t)igi2_hle_fn_00564B30,
    (void *)(uintptr_t)igi2_hle_fast_00564B30,
    (void *)(uintptr_t)igi2_hle_fn_005A9520,
    (void *)(uintptr_t)igi2_hle_fast_005A9520,
    (void *)(uintptr_t)igi2_hle_fn_0055FB50,
    (void *)(uintptr_t)igi2_hle_fast_0055FB50,
    (void *)(uintptr_t)igi2_hle_fn_0057D700,
    (void *)(uintptr_t)igi2_hle_fast_0057D700,
    (void *)(uintptr_t)igi2_hle_fn_005E3390,
    (void *)(uintptr_t)igi2_hle_fast_005E3390,
    (void *)(uintptr_t)igi2_hle_fn_005E31F0,
    (void *)(uintptr_t)igi2_hle_fast_005E31F0,
    (void *)(uintptr_t)igi2_hle_fn_005BA0A0,
    (void *)(uintptr_t)igi2_hle_fast_005BA0A0,
    (void *)(uintptr_t)igi2_hle_fn_005BA5A0,
    (void *)(uintptr_t)igi2_hle_fast_005BA5A0,
    (void *)(uintptr_t)igi2_hle_fn_00581BA0,
    (void *)(uintptr_t)igi2_hle_fast_00581BA0,
    (void *)(uintptr_t)igi2_hle_fn_00550610,
    (void *)(uintptr_t)igi2_hle_fast_00550610
};


void rt_icall(Ctx *c, uint32_t target) {
    g_last_icall_va = target;
    if (__builtin_expect(g_seen_begin_scene && target < IAT_THUNK_BASE && target != 0x00659914u, 1)) {
        const GuestFunc *gf = icall_cache_get(target);
        if (__builtin_expect(!gf, 0)) {
            if (__builtin_expect(rt_try_hle_dispatch(c, target), 0)) return;
            gf = lookup_guest_func(target);
            if (gf && (gf->fn || gf->fast)) {
                icall_cache_put(target, gf);
            } else {
                goto slow_dispatch;
            }
        }
        int psp = g_prof_active ? prof_push(target, NULL) : -1;
        if (gf->fast) {
            uint64_t res = gf->fast(c, c->r[4], c->r[1], c->r[0]);
            c->r[0] = (uint32_t)(res & 0xFFFFFFFFu);
            c->r[4] = (uint32_t)(res >> 32);
        } else {
            gf->fn(c);
        }
        if (psp >= 0) prof_pop(psp);
        return;
    }
slow_dispatch:
    if (__builtin_expect(g_prof_active && ((target & 0xFFF0FFFCu) != 0x7F10203Cu), 0)) {
        int psp = prof_push(target, NULL);
        rt_dispatch(c, target);
        prof_pop(psp);
        return;
    }
    rt_dispatch(c, target);
}

uint64_t rt_icall_fast(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax, uint32_t target) {
    if (__builtin_expect(g_seen_begin_scene && !g_prof_active && target < IAT_THUNK_BASE && target != 0x00659914u, 1)) {
        const GuestFunc *gf = icall_cache_get(target);
        if (__builtin_expect(gf && gf->fast, 1)) {
            return gf->fast(c, esp, ecx, eax);
        }
    }
    return rt_call_indirect_ic(c, target, esp, ecx, eax, NULL);
}

/* ---- x86 String Ops (Sparse Guest RAM Safe) ---- */
RtStr rt_rep_movs_slow(uint8_t *gm, uint32_t df, uint32_t n, uint32_t si, uint32_t di, uint32_t size) {
    (void)gm;
    if (__builtin_expect(df == 0u && n > 0u, 1)) {
        uint32_t rem = n * size;
        while (rem > 0u) {
            uint32_t spg = (si >> RT_PAGE_SHIFT) & (RT_NUM_PAGES - 1u);
            uint32_t dpg = (di >> RT_PAGE_SHIFT) & (RT_NUM_PAGES - 1u);
            uint32_t soff = si & RT_PAGE_MASK;
            uint32_t doff = di & RT_PAGE_MASK;
            uint32_t chunk = rem;
            if (RT_PAGE_SIZE - soff < chunk) chunk = RT_PAGE_SIZE - soff;
            if (RT_PAGE_SIZE - doff < chunk) chunk = RT_PAGE_SIZE - doff;
            uint8_t *sp = g_guest_pages[spg];
            if (__builtin_expect(!sp, 0)) sp = guest_page_fault(spg);
            uint8_t *dp = g_guest_pages[dpg];
            if (__builtin_expect(!dp, 0)) {
                dp = guest_page_fault(dpg);
                sp = g_guest_pages[spg];
                if (__builtin_expect(!sp, 0)) {
                    for (uint32_t k = 0u; k < chunk; k++) {
                        igi2_wr8(di + k, igi2_rd8(si + k));
                    }
                    si += chunk; di += chunk; rem -= chunk;
                    continue;
                }
            }
            if (spg == dpg) {
                memmove(dp + doff, sp + soff, chunk);
            } else {
                memcpy(dp + doff, sp + soff, chunk);
            }
            si += chunk;
            di += chunk;
            rem -= chunk;
        }
        RtStr res = { 0u, si, di };
        return res;
    }
    int32_t step = df ? -(int32_t)size : (int32_t)size;
    while (n > 0u) {
        if (size == 4u) {
            igi2_wr32(di, igi2_rd32(si));
        } else if (size == 2u) {
            igi2_wr16(di, igi2_rd16(si));
        } else {
            igi2_wr8(di, igi2_rd8(si));
        }
        si = (uint32_t)((int32_t)si + step);
        di = (uint32_t)((int32_t)di + step);
        n--;
    }
    RtStr res = { 0u, si, di };
    return res;
}

RtStr rt_rep_stos_slow(uint8_t *gm, uint32_t df, uint32_t n, uint32_t di, uint32_t v, uint32_t size) {
    (void)gm;
    if (__builtin_expect(df == 0u && n > 0u && (size == 1u || v == 0u), 1)) {
        uint32_t rem = n * size;
        int fill_b = (size == 1u) ? (int)(v & 0xFFu) : 0;
        while (rem > 0u) {
            uint32_t dpg = (di >> RT_PAGE_SHIFT) & (RT_NUM_PAGES - 1u);
            uint32_t doff = di & RT_PAGE_MASK;
            uint32_t chunk = rem;
            if (RT_PAGE_SIZE - doff < chunk) chunk = RT_PAGE_SIZE - doff;
            uint8_t *dp = g_guest_pages[dpg];
            if (__builtin_expect(!dp, 0)) dp = guest_page_fault(dpg);
            memset(dp + doff, fill_b, chunk);
            di += chunk;
            rem -= chunk;
        }
        RtStr res = { 0u, 0u, di };
        return res;
    }
    int32_t step = df ? -(int32_t)size : (int32_t)size;
    while (n > 0u) {
        if (size == 4u) {
            igi2_wr32(di, v);
        } else if (size == 2u) {
            igi2_wr16(di, (uint16_t)(v & 0xFFFFu));
        } else {
            igi2_wr8(di, (uint8_t)(v & 0xFFu));
        }
        di = (uint32_t)((int32_t)di + step);
        n--;
    }
    RtStr res = { 0u, 0u, di };
    return res;
}

RtScas rt_scasb_fwd(const uint8_t *gm, uint32_t n, uint32_t di, uint32_t al) {
    (void)gm;
    uint8_t target = (uint8_t)(al & 0xFFu);
    uint8_t last = 0u;
    uint32_t ok = 0u;
    while (n > 0u) {
        last = igi2_rd8(di);
        di++;
        n--;
        if (last == target) {
            ok = 1u;
            break;
        }
    }
    RtScas res = { ok, n, di, (uint32_t)last };
    return res;
}

/* ---- x86 / x87 Support Helpers Expected by Generated Code ---- */
void rt_cpuid(Ctx *c) {
    uint32_t leaf = c->r[0];
    if (leaf == 0u) {
        c->r[0] = 1u;
        c->r[3] = 0x756E6547u; /* "Genu" */
        c->r[2] = 0x49656E69u; /* "ineI" */
        c->r[1] = 0x6C65746Eu; /* "ntel" */
    } else {
        /* Report FPU only - zero MMX/SSE/3DNow bits so IGI2 uses scalar x87 path */
        c->r[0] = 0x00000681u;
        c->r[3] = 0u;
        c->r[1] = 0u;
        c->r[2] = 0x00000001u;
    }
}

void rt_rdtsc(Ctx *c) {
    uint64_t t = ps3_get_qpc();
    c->r[0] = (uint32_t)(t & 0xFFFFFFFFu);
    c->r[2] = (uint32_t)(t >> 32);
}

double rt_ld80(uint32_t a) {
    uint32_t lo = igi2_rd32(a);
    uint32_t hi = igi2_rd32(a + 4u);
    uint16_t se = igi2_rd16(a + 8u);
    int sign = (se >> 15) & 1;
    int exp  = se & 0x7FFF;
    uint64_t mant = ((uint64_t)hi << 32) | (uint64_t)lo;
    if (exp == 0 && mant == 0) return sign ? -0.0 : 0.0;
    if (exp == 0x7FFF) {
        if ((mant & 0x7FFFFFFFFFFFFFFFULL) == 0) return sign ? -INFINITY : INFINITY;
        return NAN;
    }
    double val = ldexp((double)mant, exp - 16383 - 63);
    return sign ? -val : val;
}

void rt_st80(uint32_t a, double v) {
    uint16_t se = 0;
    uint64_t mant = 0;
    int sign = signbit(v) ? 1 : 0;
    double av = fabs(v);
    if (isnan(v)) {
        se = (uint16_t)((sign << 15) | 0x7FFF);
        mant = 0xC000000000000000ULL;
    } else if (isinf(v)) {
        se = (uint16_t)((sign << 15) | 0x7FFF);
        mant = 0x8000000000000000ULL;
    } else if (av == 0.0) {
        se = (uint16_t)(sign << 15);
        mant = 0;
    } else {
        int e = 0;
        double f = frexp(av, &e);
        int exp80 = e + 16382;
        if (exp80 < 0) exp80 = 0;
        if (exp80 > 0x7FFE) exp80 = 0x7FFE;
        se = (uint16_t)((sign << 15) | (exp80 & 0x7FFF));
        mant = (uint64_t)ldexp(f, 64);
    }
    igi2_wr32(a,      (uint32_t)(mant & 0xFFFFFFFFu));
    igi2_wr32(a + 4u, (uint32_t)(mant >> 32));
    igi2_wr16(a + 8u, se);
}

uint32_t rt_fxam(uint32_t sw, double v) {
    sw &= ~0x4700u;
    if (signbit(v)) sw |= 0x0200u; /* C1 */
    if (isnan(v))        sw |= 0x0100u; /* C0 */
    else if (isinf(v))   sw |= 0x0500u; /* C2|C0 */
    else if (v == 0.0)   sw |= 0x4000u; /* C3 */
    else                 sw |= 0x0400u; /* C2 (normal) */
    return sw;
}

void rt_fninit(Ctx *c) {
    c->fcw = 0x037Fu;
    c->fsw = 0u;
    c->ftop = 0u;
}

void rt_fnstenv(Ctx *c, uint32_t a) {
    igi2_wr32(a + 0u,  c->fcw);
    igi2_wr32(a + 4u,  c->fsw | ((c->ftop & 7u) << 11));
    igi2_wr32(a + 8u,  0xFFFFu);
    igi2_wr32(a + 12u, 0u);
    igi2_wr32(a + 16u, 0u);
    igi2_wr32(a + 20u, 0u);
    igi2_wr32(a + 24u, 0u);
}

void rt_fldenv(Ctx *c, uint32_t a) {
    c->fcw = igi2_rd32(a + 0u) & 0xFFFFu;
    uint32_t sw = igi2_rd32(a + 4u) & 0xFFFFu;
    c->fsw = sw;
    c->ftop = (sw >> 11) & 7u;
}

void rt_fnsave(Ctx *c, uint32_t a) {
    rt_fnstenv(c, a);
    for (uint32_t i = 0; i < 8u; i++) {
        rt_st80(a + 28u + i * 10u, c->st[(c->ftop + i) & 7u]);
    }
    rt_fninit(c);
}

void rt_frstor(Ctx *c, uint32_t a) {
    rt_fldenv(c, a);
    for (uint32_t i = 0; i < 8u; i++) {
        c->st[(c->ftop + i) & 7u] = rt_ld80(a + 28u + i * 10u);
    }
}

static double round_by_fcw(const Ctx *c, double v) {
    uint32_t rc = (c->fcw >> 10) & 3u;
    switch (rc) {
        case 0u: return nearbyint(v);
        case 1u: return floor(v);
        case 2u: return ceil(v);
        default: return trunc(v);
    }
}

int64_t rt_fist64_slow(const Ctx *c, double v) {
    if (isnan(v) || v >= 9223372036854775808.0 || v < -9223372036854775808.0) {
        return (int64_t)0x8000000000000000ULL;
    }
    return (int64_t)round_by_fcw(c, v);
}

int32_t rt_fist32_slow(const Ctx *c, double v) {
    if (isnan(v) || v >= 2147483648.0 || v < -2147483648.0) {
        return (int32_t)0x80000000u;
    }
    return (int32_t)round_by_fcw(c, v);
}

int16_t rt_fist16_slow(const Ctx *c, double v) {
    if (isnan(v) || v >= 32768.0 || v < -32768.0) {
        return (int16_t)0x8000u;
    }
    return (int16_t)round_by_fcw(c, v);
}

uint32_t rt_rcl(uint32_t d, uint32_t n, int bits, int *cf, int *of) {
    uint32_t mask = (bits == 32) ? 0xFFFFFFFFu : ((1u << bits) - 1u);
    uint32_t cnt = n % (uint32_t)(bits + 1);
    uint32_t val = d & mask;
    int carry = cf ? (*cf & 1) : 0;
    for (uint32_t i = 0; i < cnt; i++) {
        int msb = (int)((val >> (bits - 1)) & 1u);
        val = ((val << 1) | (uint32_t)carry) & mask;
        carry = msb;
    }
    if (cf) *cf = carry;
    if (of && cnt == 1u) *of = (int)(((val >> (bits - 1)) & 1u) ^ (uint32_t)carry);
    return val;
}

uint32_t rt_rcr(uint32_t d, uint32_t n, int bits, int *cf, int *of) {
    uint32_t mask = (bits == 32) ? 0xFFFFFFFFu : ((1u << bits) - 1u);
    uint32_t cnt = n % (uint32_t)(bits + 1);
    uint32_t val = d & mask;
    int carry = cf ? (*cf & 1) : 0;
    if (of && cnt == 1u) *of = (int)(((val >> (bits - 1)) & 1u) ^ (uint32_t)carry);
    for (uint32_t i = 0; i < cnt; i++) {
        int lsb = (int)(val & 1u);
        val = (val >> 1) | ((uint32_t)carry << (bits - 1));
        carry = lsb;
    }
    if (cf) *cf = carry;
    return val;
}

void rt_copy_fwd(uint8_t *d, const uint8_t *s, uint32_t b) {
    if (d && s && b) memmove(d, s, b);
}

void rt_fill_fwd(uint8_t *d, uint32_t v, uint32_t b) {
    if (d && b) memset(d, (int)(v & 0xFFu), b);
}

/* ---- Guest setjmp / longjmp Bridge ---- */
#define MAX_JMPBUFS 64
static uint32_t g_jmp_guest[MAX_JMPBUFS];
static jmp_buf  g_jmp_host[MAX_JMPBUFS];
static uint32_t g_jmp_count = 0;

jmp_buf *rt_jmpbuf(uint32_t guest_buf) {
    for (uint32_t i = 0; i < g_jmp_count; i++) {
        if (g_jmp_guest[i] == guest_buf) return &g_jmp_host[i];
    }
    uint32_t idx = (g_jmp_count < MAX_JMPBUFS) ? g_jmp_count++ : (MAX_JMPBUFS - 1u);
    g_jmp_guest[idx] = guest_buf;
    return &g_jmp_host[idx];
}

void rt_longjmp(Ctx *c, uint32_t guest_buf) {
    (void)c;
    for (uint32_t i = 0; i < g_jmp_count; i++) {
        if (g_jmp_guest[i] == guest_buf) {
            longjmp(g_jmp_host[i], 1);
        }
    }
    igi2_logf("FATAL", "rt_longjmp target 0x%08X not found", (unsigned)guest_buf);
    exit(1);
}

/* ---- Diagnostic & Fault Hooks ---- */
static void log_x86_bytes(const char *tag, uint32_t base, uint32_t count) {
    char hex[192];
    uint32_t pos = 0u;
    if (count > 48u) count = 48u;
    for (uint32_t i = 0u; i < count; i++) {
        static const char hd[] = "0123456789ABCDEF";
        uint8_t b = igi2_rd8(base + i);
        hex[pos++] = hd[(b >> 4) & 0xFu];
        hex[pos++] = hd[b & 0xFu];
        if ((i & 3u) == 3u && i + 1u < count) hex[pos++] = ' ';
    }
    hex[pos] = '\0';
    igi2_logf(tag, "va=0x%08X bytes=%s", (unsigned)base, hex);
}

void rt_unimplemented(Ctx *c, uint32_t eip, const char *insn) {
    if (!seen_before(g_seen_icall, &g_seen_icall_n, eip)) {
        igi2_logf("UNIMP_INSN", "eip=0x%08X insn=%s esp=0x%08X ebp=0x%08X eax=0x%08X ecx=0x%08X edx=0x%08X ebx=0x%08X",
                  (unsigned)eip, insn ? insn : "?",
                  (unsigned)c->r[4], (unsigned)c->r[5],
                  (unsigned)c->r[0], (unsigned)c->r[1], (unsigned)c->r[2], (unsigned)c->r[3]);
        if (eip >= 0x00400040u && eip < 0x00800000u) {
            log_x86_bytes("UNIMP_PRE", eip - 32u, 32u);
            log_x86_bytes("UNIMP_CUR", eip,       32u);
        }
    }
    /* Because the recompiler emits `rt_unimplemented(...); return RETC;` immediately,
     * any CPUID / pushal MMX/SSE/3DNow feature-check function would otherwise return
     * without unwinding its prologue pushes or return address, smashing caller ESP.
     * Unwind each known CPUID/MMX detector cleanly and report 0 (pure scalar x86). */
    if (eip == 0x0044D8B1u) {
        /* 0x0044D860: engine CPU feature probe (push ebp; mov ebp,esp; ...; push ebx,esi,edi) */
        igi2_wr32(0x0073D230u, 0u);
        igi2_wr32(0x0073D234u, 0u);
        igi2_wr32(0x0073D238u, 0u);
        igi2_wr32(0x0073D23Cu, 0u);
        c->r[7] = igi2_rd32(c->r[4] + 0u); /* edi */
        c->r[6] = igi2_rd32(c->r[4] + 4u); /* esi */
        c->r[3] = igi2_rd32(c->r[4] + 8u); /* ebx */
        c->r[4] = c->r[5];                 /* mov esp, ebp */
        c->r[5] = igi2_rd32(c->r[4]);      /* pop ebp */
        c->r[4] += 8u;                     /* pop ebp + ret */
        c->r[0] = 0u;
        return;
    }
    if (eip == 0x00635CECu) {
        /* 0x00635CE6: MMX check (push ecx, ebx, esi, edi; xor eax,eax; pusha; cpuid) */
        c->r[7] = igi2_rd32(c->r[4] + 0u);  /* edi */
        c->r[6] = igi2_rd32(c->r[4] + 4u);  /* esi */
        c->r[3] = igi2_rd32(c->r[4] + 8u);  /* ebx */
        c->r[1] = igi2_rd32(c->r[4] + 12u); /* ecx */
        c->r[4] += 20u;                     /* 4 pushes + ret */
        c->r[0] = 0u;
        return;
    }
    if (eip == 0x00635DAFu || eip == 0x00635E06u || eip == 0x006428D9u) {
        /* 0x00635DA4 (3DNow), 0x00635DDC (SSE/SSE2), 0x006428B0 (CPU vendor/MMX):
         * all have standard ebp frame + push ebx, esi, edi right before unimp insn. */
        c->r[7] = igi2_rd32(c->r[4] + 0u); /* edi */
        c->r[6] = igi2_rd32(c->r[4] + 4u); /* esi */
        c->r[3] = igi2_rd32(c->r[4] + 8u); /* ebx */
        c->r[4] = c->r[5];                 /* mov esp, ebp */
        c->r[5] = igi2_rd32(c->r[4]);      /* pop ebp */
        c->r[4] += 8u;                     /* pop ebp + ret */
        c->r[0] = 0u;
        return;
    }
    if (eip == 0x00644256u) {
        /* 0x00644239: libjpeg MMX check (push ebp; mov ebp,esp; push ecx; push ebx; push ebx) */
        c->r[3] = igi2_rd32(c->r[4]);      /* ebx */
        c->r[4] = c->r[5];                 /* mov esp, ebp */
        c->r[5] = igi2_rd32(c->r[4]);      /* pop ebp */
        c->r[4] += 8u;                     /* pop ebp + ret */
        c->r[0] = 0u;
        return;
    }
    if (eip == 0x0065B47Du) {
        /* Fallback if 0x0065B44F is called directly: run native IDCT + unwind ebp frame */
        uint32_t bp = c->r[5];
        igi2_jpeg_idct_ifast_native(igi2_rd32(bp + 0x08u), igi2_rd32(bp + 0x10u),
                                    igi2_rd32(bp + 0x14u), igi2_rd32(bp + 0x18u),
                                    igi2_rd32(bp + 0x1Cu));
        c->r[7] = igi2_rd32(c->r[4] + 0u); /* edi */
        c->r[6] = igi2_rd32(c->r[4] + 4u); /* esi */
        c->r[3] = igi2_rd32(c->r[4] + 8u); /* ebx */
        c->r[4] = bp;                      /* mov esp, ebp */
        c->r[5] = igi2_rd32(c->r[4]);      /* pop ebp */
        c->r[4] += 8u;                     /* pop ebp + ret */
        return;
    }
    if (eip == 0x0065F07Du || eip == 0x0065F0CDu || eip == 0x0065F11Du) {
        /* MSVC CRT strspn (0x0065F060), strcspn (0x0065F0B0), strpbrk (0x0065F100):
         * Prologue: push ebp; mov ebp,esp; push esi; xor eax,eax; 8x push eax (32B bitmap).
         * Args: [ebp+8] = str, [ebp+12] = ctrl. Callee-saved: [ebp-4] = esi. __cdecl (ret). */
        uint32_t bp      = c->r[5];
        uint32_t str_va  = igi2_rd32(bp + 8u);
        uint32_t ctrl_va = igi2_rd32(bp + 12u);
        uint8_t  map[256];
        memset(map, 0, sizeof(map));
        if (ctrl_va) {
            for (uint32_t i = 0; i < 65536u; i++) {
                uint8_t ch = igi2_rd8(ctrl_va + i);
                if (ch == 0u) break;
                map[ch] = 1u;
            }
        }
        uint32_t res = 0u;
        if (str_va) {
            if (eip == 0x0065F07Du) {
                /* strspn: count leading chars in str that ARE in ctrl */
                while (res < 0x1000000u) {
                    uint8_t ch = igi2_rd8(str_va + res);
                    if (ch == 0u || !map[ch]) break;
                    res++;
                }
            } else if (eip == 0x0065F0CDu) {
                /* strcspn: count leading chars in str that are NOT in ctrl */
                while (res < 0x1000000u) {
                    uint8_t ch = igi2_rd8(str_va + res);
                    if (ch == 0u || map[ch]) break;
                    res++;
                }
            } else {
                /* strpbrk: pointer to first char in str that IS in ctrl, or NULL */
                for (uint32_t i = 0; i < 0x1000000u; i++) {
                    uint8_t ch = igi2_rd8(str_va + i);
                    if (ch == 0u) break;
                    if (map[ch]) {
                        res = str_va + i;
                        break;
                    }
                }
            }
        }
        c->r[0] = res;                     /* eax = result */
        c->r[6] = igi2_rd32(bp - 4u);      /* pop esi */
        c->r[5] = igi2_rd32(bp);           /* pop ebp */
        c->r[4] = bp + 8u;                 /* unwind frame + pop return address */
        return;
    }
}

void rt_x87_mismatch(Ctx *c, uint32_t addr, uint32_t expect) {
    (void)c;
    if (!seen_before(g_seen_icall, &g_seen_icall_n, addr ^ 0x87000000u)) {
        igi2_logf("X87_MISMATCH", "addr=0x%08X expect=%u", (unsigned)addr, (unsigned)expect);
    }
}

void rt_probe(Ctx *c, uint32_t func) {
    (void)c;
    (void)func;
}

void rt_divide_error(Ctx *c, uint32_t addr) {
    (void)c;
    if (!seen_before(g_seen_icall, &g_seen_icall_n, addr ^ 0xD1000000u)) {
        igi2_logf("DIV_ZERO", "addr=0x%08X", (unsigned)addr);
    }
}

void rt_noreturn(Ctx *c, uint32_t addr) {
    (void)c;
    igi2_logf("NORETURN", "addr=0x%08X", (unsigned)addr);
}

/* ---- Tick-rate hooks (pass-through so IGI 2 runs native recompiled functions) ---- */
int rt_tick_gate(Ctx *c, uint32_t fn, uint32_t esp, uint32_t flags, uint64_t *ret) {
    (void)c; (void)fn; (void)esp; (void)flags; (void)ret;
    return 0;
}

int rt_tick_now(void) {
    return 1;
}

int rt_tick_step_count(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax, uint64_t *ret) {
    (void)c; (void)esp; (void)ecx; (void)eax; (void)ret;
    return 0;
}

int rt_tick_camera_shake(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax, uint64_t *ret) {
    (void)c; (void)esp; (void)ecx; (void)eax; (void)ret;
    return 0;
}

int rt_tick_cutscene_time(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax, uint64_t *ret) {
    (void)c; (void)esp; (void)ecx; (void)eax; (void)ret;
    return 0;
}

/* ---- Entrypoint Launcher ---- */
void igi2_run_entrypoint(uint32_t entry_va) {
    Ctx ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.fcw = 0x037Fu;

    /* Allocate 2 MB guest stack */
    uint32_t stack_base = guest_virt_alloc(0x200000u);
    ctx.r[4] = stack_base + 0x1FFF00u;

    /* Allocate 4 KB TEB/TIB at fs_base */
    ctx.fs_base = guest_virt_alloc(0x1000u);
    igi2_wr32(ctx.fs_base + 0x18u, ctx.fs_base);
    igi2_wr32(ctx.fs_base + 0x04u, stack_base + 0x200000u);
    igi2_wr32(ctx.fs_base + 0x08u, stack_base);

    /* Push dummy return address 0 */
    ctx.r[4] -= 4u;
    igi2_wr32(ctx.r[4], 0u);

    igi2_init_iat_thunks();
    igi2_logf("BOOT", "Jumping to entry 0x%08X (ESP=0x%08X)",
              (unsigned)entry_va, (unsigned)ctx.r[4]);
    rt_dispatch(&ctx, entry_va);
    igi2_logf("BOOT", "Entry returned (eax=0x%08X esp=0x%08X api_calls=%u)",
              (unsigned)ctx.r[0], (unsigned)ctx.r[4], (unsigned)g_api_trace_n);
}
