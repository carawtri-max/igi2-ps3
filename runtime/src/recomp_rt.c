/*
 * runtime/src/recomp_rt.c - Static Recompilation Runtime Bridge for I.G.I.-2 (PS3)
 * Connects libigi2_recomp.a -> sparse guest RAM + IAT Win32/D3D8/DInput8/MSS32 shims
 */

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <stdarg.h>

#define IGI2_BOOT_LOG_PATH "/dev_hdd0/game/IGI200000/USRDIR/igi2_boot.log"
static FILE *g_log_fp = NULL;

void igi2_logf(const char *tag, const char *fmt, ...) {
    if (!g_log_fp) {
        g_log_fp = fopen(IGI2_BOOT_LOG_PATH, "a");
    }
    va_list ap;
    if (g_log_fp) {
        fprintf(g_log_fp, "[%s] ", tag ? tag : "IGI2");
        va_start(ap, fmt);
        vfprintf(g_log_fp, fmt, ap);
        va_end(ap);
        fputc('\n', g_log_fp);
        fflush(g_log_fp);
    }
    printf("[%s] ", tag ? tag : "IGI2");
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
    putchar('\n');
}

#define MAX_SEEN_MISS 64
static uint32_t g_seen_icall[MAX_SEEN_MISS];
static uint32_t g_seen_icall_n = 0;
static uint32_t g_seen_imp[MAX_SEEN_MISS];
static uint32_t g_seen_imp_n = 0;

static int seen_before(uint32_t *arr, uint32_t *cnt, uint32_t key) {
    for (uint32_t i = 0; i < *cnt; i++) {
        if (arr[i] == key) return 1;
    }
    if (*cnt < MAX_SEEN_MISS) arr[(*cnt)++] = key;
    return 0;
}

/* Exact ABI from recomp_cache/include/recomp.h (self-contained to avoid Stage-1 header clash) */
typedef struct Ctx {
    uint32_t r[8];
    uint32_t df;
    uint32_t eflags_extra;
    uint32_t fs_base;
    double st[8];
    uint32_t ftop;
    uint32_t fcw;
    uint32_t fsw;
} Ctx;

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

/* Flat base pointer symbol expected by recomp.h (unused when sparse macros are active) */
uint8_t *g_mem = NULL;

/* ---- Weak Fallbacks in case recomp_cache symbols are queried ---- */
__attribute__((weak)) const GuestFunc   g_guest_funcs[]     = { {0, NULL, NULL} };
__attribute__((weak)) const uint32_t    g_guest_func_count  = 0;
__attribute__((weak)) const GuestFunc   g_guest_func_hash[] = { {0, NULL, NULL} };
__attribute__((weak)) const uint32_t    g_guest_func_hash_mask = 0;
__attribute__((weak)) const GuestImport g_guest_imports[]   = { {0, NULL, NULL, NULL} };
__attribute__((weak)) const uint32_t    g_guest_import_count = 0;

/* ---- Synthetic IAT Import Thunk Table (0x7F000000 .. 0x7F0FFFFF) ---- */
#define IAT_THUNK_BASE 0x7F000000u
#define IAT_THUNK_END  0x7F0FFFFFu

void igi2_init_iat_thunks(void) {
    for (uint32_t i = 0; i < g_guest_import_count; i++) {
        uint32_t slot = g_guest_imports[i].slot;
        if (slot) {
            igi2_wr32(slot, IAT_THUNK_BASE + i * 4u);
        }
    }
    printf("[IGI2-RT] Bound %u IAT import thunks\n", (unsigned)g_guest_import_count);
}

static int dispatch_iat_thunk(Ctx *c, uint32_t va) {
    if (va < IAT_THUNK_BASE || va >= IAT_THUNK_END) return 0;
    uint32_t idx = (va - IAT_THUNK_BASE) >> 2;
    if (idx >= g_guest_import_count) return 0;

    const GuestImport *imp = &g_guest_imports[idx];
    if (imp->fn) {
        imp->fn(c);
        return 1;
    }

    uint32_t eax_out = c->r[0];
    uint32_t esp_io  = c->r[4];
    int handled = 0;

    if (imp->dll && (strcmp(imp->dll, "mss32.dll") == 0 || strcmp(imp->dll, "MSS32.DLL") == 0)) {
        handled = mss32_dispatch(imp->name, &esp_io, &eax_out);
    }
    if (!handled && imp->dll && imp->name) {
        handled = win32_dispatch(imp->dll, imp->name, &esp_io, &eax_out);
    }

    if (!handled) {
        if (!seen_before(g_seen_imp, &g_seen_imp_n, idx)) {
            igi2_logf("IMPORT_MISS", "%s!%s (va=0x%08X)", imp->dll ? imp->dll : "?", imp->name ? imp->name : "?", (unsigned)va);
        }
        eax_out = 0;
        esp_io += 4u; /* pop return address safely */
    }
    c->r[0] = eax_out;
    c->r[4] = esp_io;
    return 1;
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

/* ---- Indirect Call / Jump Dispatchers ---- */
void rt_dispatch(Ctx *c, uint32_t target) {
    if (target == 0u) return;

    /* 1. D3D8 COM methods (0x7F100000..0x7F1FFFFF) */
    if (d3d8_com_dispatch(target, &c->r[4], &c->r[0])) return;

    /* 2. DirectInput8 COM methods (0x7F200000..0x7F2FFFFF) */
    if (dinput8_com_dispatch(target, &c->r[4], &c->r[0])) return;

    /* 3. Dynamic GetProcAddress thunks (Direct3DCreate8 / DirectInput8Create) */
    if (target == 0x7F0F0001u) {
        win32_dispatch("d3d8.dll", "Direct3DCreate8", &c->r[4], &c->r[0]);
        return;
    }
    if (target == 0x7F0F0002u) {
        win32_dispatch("dinput8.dll", "DirectInput8Create", &c->r[4], &c->r[0]);
        return;
    }

    /* 4. IAT import thunks (0x7F000000..0x7F0FFFFF) */
    if (dispatch_iat_thunk(c, target)) return;

    /* 5. Recompiled guest function */
    const GuestFunc *gf = lookup_guest_func(target);
    if (gf && gf->fn) {
        gf->fn(c);
        return;
    }
    if (gf && gf->fast) {
        uint64_t res = gf->fast(c, c->r[4], c->r[1], c->r[0]);
        c->r[0] = (uint32_t)(res & 0xFFFFFFFFu);
        c->r[4] = (uint32_t)(res >> 32);
        return;
    }

    if (!seen_before(g_seen_icall, &g_seen_icall_n, target)) {
        igi2_logf("ICALL_MISS", "target=0x%08X esp=0x%08X", (unsigned)target, (unsigned)c->r[4]);
    }
    c->r[4] += 4u; /* pop return address */
}

void rt_icall(Ctx *c, uint32_t target) {
    rt_dispatch(c, target);
}

uint64_t rt_icall_fast(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax, uint32_t target) {
    c->r[4] = esp;
    c->r[1] = ecx;
    c->r[0] = eax;
    rt_dispatch(c, target);
    return ((uint64_t)c->r[4] << 32) | (uint64_t)c->r[0];
}

void rt_cpuid(Ctx *c) {
    uint32_t leaf = c->r[0];
    if (leaf == 0u) {
        c->r[0] = 1u;
        c->r[3] = 0x756E6547u; /* "Genu" */
        c->r[2] = 0x49656E69u; /* "ineI" */
        c->r[1] = 0x6C65746Eu; /* "ntel" */
    } else {
        /* Report FPU only — zero MMX/SSE/3DNow bits so IGI2 uses scalar x87 path! */
        c->r[0] = 0x00000681u;
        c->r[3] = 0u;
        c->r[1] = 0u;
        c->r[2] = 0x00000001u; /* x87 FPU bit only */
    }
}

void rt_rdtsc(Ctx *c) {
    uint64_t t = ps3_get_qpc();
    c->r[0] = (uint32_t)(t & 0xFFFFFFFFu);
    c->r[2] = (uint32_t)(t >> 32);
}

void rt_unimplemented(Ctx *c, uint32_t eip, const char *insn) {
    (void)c;
    if (!seen_before(g_seen_icall, &g_seen_icall_n, eip)) {
        igi2_logf("UNIMP_INSN", "eip=0x%08X insn=%s", (unsigned)eip, insn ? insn : "?");
    }
}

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
    printf("[IGI2-RT] Jumping to entry point 0x%08X (ESP=0x%08X)\n",
           (unsigned)entry_va, (unsigned)ctx.r[4]);
    rt_dispatch(&ctx, entry_va);
}
