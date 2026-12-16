#ifndef IGI2_RECOMP_H
#define IGI2_RECOMP_H

#include <stdint.h>
#include <stddef.h>

/* 256 MB Guest Virtual Space (0x00000000 - 0x0FFFFFFF) in 1 MB pages */
#define GUEST_PAGE_SHIFT   20u
#define GUEST_PAGE_SIZE    (1u << GUEST_PAGE_SHIFT)
#define GUEST_PAGE_MASK    (GUEST_PAGE_SIZE - 1u)
#define GUEST_NUM_PAGES    256u

/* IGI 2 PE layout (Retail v1.0) */
#define IGI2_IMAGE_BASE    0x00400000u
#define IGI2_IMAGE_SIZE    0x082761D6u
#define IGI2_ENTRY_VA      0x0065DDEDu
#define IGI2_HEAP_BASE     0x09000000u
#define GUEST_MAX_PHYS_MB  152u

extern uint8_t *g_guest_pages[GUEST_NUM_PAGES];
extern uint32_t g_guest_committed_pages;

uint8_t *guest_page_fault(uint32_t page_idx);
int      guest_mem_init(void);
int      guest_mem_load_pe(const char *exe_path);
uint32_t guest_virt_alloc(uint32_t size);
void     guest_virt_free(uint32_t va);
void     guest_mem_log_stats(const char *tag);

static inline uint8_t *guest_ptr(uint32_t addr) {
    uint32_t page = addr >> GUEST_PAGE_SHIFT;
    uint8_t *base = g_guest_pages[page & (GUEST_NUM_PAGES - 1u)];
    if (__builtin_expect(!base, 0)) {
        base = guest_page_fault(page & (GUEST_NUM_PAGES - 1u));
    }
    return base + (addr & GUEST_PAGE_MASK);
}

static inline uint16_t ppu_ld16_le(const uint8_t *p) {
#if defined(__lv2ppu__) || defined(__powerpc__)
    uint16_t v;
    __asm__ volatile ("lhbrx %0, 0, %1" : "=r"(v) : "r"(p) : "memory");
    return v;
#else
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
#endif
}

static inline uint32_t ppu_ld32_le(const uint8_t *p) {
#if defined(__lv2ppu__) || defined(__powerpc__)
    uint32_t v;
    __asm__ volatile ("lwbrx %0, 0, %1" : "=r"(v) : "r"(p) : "memory");
    return v;
#else
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
#endif
}

static inline void ppu_st16_le(uint8_t *p, uint16_t v) {
#if defined(__lv2ppu__) || defined(__powerpc__)
    __asm__ volatile ("sthbrx %0, 0, %1" : : "r"(v), "r"(p) : "memory");
#else
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
#endif
}

static inline void ppu_st32_le(uint8_t *p, uint32_t v) {
#if defined(__lv2ppu__) || defined(__powerpc__)
    __asm__ volatile ("stwbrx %0, 0, %1" : : "r"(v), "r"(p) : "memory");
#else
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)(v >> 24);
#endif
}

static inline uint8_t RD8(uint32_t addr) { return *guest_ptr(addr); }
static inline void WR8(uint32_t addr, uint8_t v) { *guest_ptr(addr) = v; }

static inline uint16_t RD16(uint32_t addr) {
    if (__builtin_expect((addr & GUEST_PAGE_MASK) <= (GUEST_PAGE_SIZE - 2u), 1))
        return ppu_ld16_le(guest_ptr(addr));
    return (uint16_t)RD8(addr) | ((uint16_t)RD8(addr + 1u) << 8);
}

static inline void WR16(uint32_t addr, uint16_t v) {
    if (__builtin_expect((addr & GUEST_PAGE_MASK) <= (GUEST_PAGE_SIZE - 2u), 1)) {
        ppu_st16_le(guest_ptr(addr), v);
        return;
    }
    WR8(addr, (uint8_t)(v & 0xFFu));
    WR8(addr + 1u, (uint8_t)(v >> 8));
}

static inline uint32_t RD32(uint32_t addr) {
    if (__builtin_expect((addr & GUEST_PAGE_MASK) <= (GUEST_PAGE_SIZE - 4u), 1))
        return ppu_ld32_le(guest_ptr(addr));
    return (uint32_t)RD8(addr) | ((uint32_t)RD8(addr + 1u) << 8) |
           ((uint32_t)RD8(addr + 2u) << 16) | ((uint32_t)RD8(addr + 3u) << 24);
}

static inline void WR32(uint32_t addr, uint32_t v) {
    if (__builtin_expect((addr & GUEST_PAGE_MASK) <= (GUEST_PAGE_SIZE - 4u), 1)) {
        ppu_st32_le(guest_ptr(addr), v);
        return;
    }
    WR8(addr, (uint8_t)(v & 0xFFu));
    WR8(addr + 1u, (uint8_t)((v >> 8) & 0xFFu));
    WR8(addr + 2u, (uint8_t)((v >> 16) & 0xFFu));
    WR8(addr + 3u, (uint8_t)(v >> 24));
}

static inline uint64_t rt_ld64(uint32_t addr) {
    return (uint64_t)RD32(addr) | ((uint64_t)RD32(addr + 4u) << 32);
}

static inline void rt_st64(uint32_t addr, uint64_t v) {
    WR32(addr, (uint32_t)(v & 0xFFFFFFFFu));
    WR32(addr + 4u, (uint32_t)(v >> 32));
}

#endif
