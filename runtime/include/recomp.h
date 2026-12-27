#ifndef IGI2_RECOMP_H
#define IGI2_RECOMP_H

#include <stdint.h>
#include <stddef.h>

/* ---- Sparse Demand-Paged Guest RAM Config (PS3 256 MB XDR safe) ---- */
#ifndef GUEST_PAGE_SHIFT
#define GUEST_PAGE_SHIFT   20u
#endif
#ifndef GUEST_PAGE_SIZE
#define GUEST_PAGE_SIZE    (1u << GUEST_PAGE_SHIFT)
#endif
#ifndef GUEST_PAGE_MASK
#define GUEST_PAGE_MASK    (GUEST_PAGE_SIZE - 1u)
#endif
#ifndef GUEST_NUM_PAGES
#define GUEST_NUM_PAGES    4096u
#endif
#ifndef GUEST_MAX_PHYS_MB
#define GUEST_MAX_PHYS_MB  128u
#endif
#ifndef IGI2_HEAP_BASE
#define IGI2_HEAP_BASE     0x10000000u
#endif

/* ---- Sparse Guest RAM API (runtime/src/guest_mem.c) ---- */
int      guest_mem_init(void);
void     guest_mem_log_stats(const char *tag);
uint32_t guest_virt_alloc(uint32_t size);
void     guest_virt_free(uint32_t addr);

extern uint8_t *g_guest_pages[512];

uint8_t  igi2_rd8(uint32_t addr);
uint16_t igi2_rd16(uint32_t addr);
uint32_t igi2_rd32(uint32_t addr);
void     igi2_wr8(uint32_t addr, uint8_t val);
void     igi2_wr16(uint32_t addr, uint16_t val);
void     igi2_wr32(uint32_t addr, uint32_t val);

static inline uint8_t igi2_rd8_inl(uint32_t addr) {
    uint8_t *p = g_guest_pages[(addr >> GUEST_PAGE_SHIFT) & 511u];
    if (__builtin_expect(p != NULL, 1)) return p[addr & GUEST_PAGE_MASK];
    return igi2_rd8(addr);
}
static inline uint16_t igi2_rd16_inl(uint32_t addr) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    uint8_t *p = g_guest_pages[(addr >> GUEST_PAGE_SHIFT) & 511u];
    if (__builtin_expect(p != NULL && off <= GUEST_PAGE_SIZE - 2u, 1)) {
        const uint8_t *q = p + off;
        return (uint16_t)((uint16_t)q[0] | ((uint16_t)q[1] << 8));
    }
    return igi2_rd16(addr);
}
static inline uint32_t igi2_rd32_inl(uint32_t addr) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    uint8_t *p = g_guest_pages[(addr >> GUEST_PAGE_SHIFT) & 511u];
    if (__builtin_expect(p != NULL && off <= GUEST_PAGE_SIZE - 4u, 1)) {
        const uint8_t *q = p + off;
        return (uint32_t)q[0] | ((uint32_t)q[1] << 8) | ((uint32_t)q[2] << 16) | ((uint32_t)q[3] << 24);
    }
    return igi2_rd32(addr);
}
static inline void igi2_wr8_inl(uint32_t addr, uint8_t val) {
    uint8_t *p = g_guest_pages[(addr >> GUEST_PAGE_SHIFT) & 511u];
    if (__builtin_expect(p != NULL, 1)) { p[addr & GUEST_PAGE_MASK] = val; return; }
    igi2_wr8(addr, val);
}
static inline void igi2_wr16_inl(uint32_t addr, uint16_t val) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    uint8_t *p = g_guest_pages[(addr >> GUEST_PAGE_SHIFT) & 511u];
    if (__builtin_expect(p != NULL && off <= GUEST_PAGE_SIZE - 2u, 1)) {
        uint8_t *q = p + off;
        q[0] = (uint8_t)(val & 0xFFu); q[1] = (uint8_t)(val >> 8);
        return;
    }
    igi2_wr16(addr, val);
}
static inline void igi2_wr32_inl(uint32_t addr, uint32_t val) {
    uint32_t off = addr & GUEST_PAGE_MASK;
    uint8_t *p = g_guest_pages[(addr >> GUEST_PAGE_SHIFT) & 511u];
    if (__builtin_expect(p != NULL && off <= GUEST_PAGE_SIZE - 4u, 1)) {
        uint8_t *q = p + off;
        q[0] = (uint8_t)(val & 0xFFu);        q[1] = (uint8_t)((val >> 8) & 0xFFu);
        q[2] = (uint8_t)((val >> 16) & 0xFFu); q[3] = (uint8_t)((val >> 24) & 0xFFu);
        return;
    }
    igi2_wr32(addr, val);
}

/* v76: revert to guest_mem.c lwbrx/stwbrx functions (kills 32KB L1 I-cache bloat from v75) */
#define RD8(a)     igi2_rd8((uint32_t)(a))
#define RD16(a)    igi2_rd16((uint32_t)(a))
#define RD32(a)    igi2_rd32((uint32_t)(a))
#define WR8(a,v)   igi2_wr8((uint32_t)(a), (uint8_t)(v))
#define WR16(a,v)  igi2_wr16((uint32_t)(a), (uint16_t)(v))
#define WR32(a,v)  igi2_wr32((uint32_t)(a), (uint32_t)(v))
#define GRD8(a)    igi2_rd8((uint32_t)(a))
#define GRD16(a)   igi2_rd16((uint32_t)(a))
#define GRD32(a)   igi2_rd32((uint32_t)(a))
#define GWR8(a,v)  igi2_wr8((uint32_t)(a), (uint8_t)(v))
#define GWR16(a,v) igi2_wr16((uint32_t)(a), (uint16_t)(v))
#define GWR32(a,v) igi2_wr32((uint32_t)(a), (uint32_t)(v))

/* ---- Recompiler CPU Context ABI (matches libigi2_recomp.a) ---- */
typedef struct Ctx {
    uint32_t r[8];
    uint32_t df;
    uint32_t eflags_extra;
    uint32_t fs_base;
    double   st[8];
    uint32_t ftop;
    uint32_t fcw;
    uint32_t fsw;
} Ctx;

typedef void     (*GuestFn)(Ctx *c);
typedef uint64_t (*GuestFastFn)(Ctx *c, uint32_t esp, uint32_t ecx, uint32_t eax);

typedef struct GuestFunc {
    uint32_t    addr;
    GuestFn     fn;
    GuestFastFn fast;
} GuestFunc;

typedef struct GuestImport {
    uint32_t    slot;
    const char *dll;
    const char *name;
    GuestFn     fn;
} GuestImport;

extern uint8_t          *g_mem;
extern const GuestFunc   g_guest_funcs[];
extern const uint32_t    g_guest_func_count;
extern const GuestFunc   g_guest_func_hash[];
extern const uint32_t    g_guest_func_hash_mask;
#define GUEST_FUNC_HASH(a) (((a) * 0x9E3779B1u) >> 16)
extern const GuestImport g_guest_imports[];
extern const uint32_t    g_guest_import_count;

void igi2_init_iat_thunks(void);
void igi2_run_entrypoint(uint32_t entry_va);

#endif /* IGI2_RECOMP_H */
