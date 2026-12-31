/*
 * shim/src/dinput8.c - DirectInput 8 COM Shim for I.G.I.-2: Covert Strike (PS3)
 *
 * Supports:
 *   - DirectInput8Create -> IDirectInput8A -> IDirectInputDevice8A
 *   - Keyboard (GUID_SysKeyboard): immediate 256-byte DIK state + buffered GetDeviceData
 *   - Mouse    (GUID_SysMouse):    DIMOUSESTATE (16B) & DIMOUSESTATE2 (20B) + buffered events
 *   - Full DualShock 3 -> WASD + Mouse Aim + Weapon/Action fallback alongside USB KBM
 *   - v58: Clean release build with real ps3_get_ticks_ms() dwTimeStamp
 */

#include "recomp.h"
#include <stdint.h>
#include <string.h>

extern uint32_t guest_virt_alloc(uint32_t size);
extern uint32_t win32_peek_vclk_ms(void);
extern void     igi2_logf(const char *tag, const char *fmt, ...);

/* ---- Synthetic COM Thunk VA Range (0x7F200000 .. 0x7F2FFFFF) ---- */
#define DI8_THUNK_BASE  0x7F200000u
#define DI8_THUNK_END   0x7F2FFFFFu
#define DI8_MAKE_THUNK(iface, slot) \
    (DI8_THUNK_BASE | (((uint32_t)(iface) & 0xFu) << 12) | (((uint32_t)(slot) & 0xFFu) << 2))

enum {
    DI8_IFACE_DI     = 1,
    DI8_IFACE_DEVICE = 2
};

enum {
    DI8_DEV_KEYBOARD = 1,
    DI8_DEV_MOUSE    = 2,
    DI8_DEV_GAMEPAD  = 3
};

#define DI_OK           0x00000000u
#define DIERR_INVALID   0x80070057u
#define DIGDD_PEEK      0x00000001u

/* DirectInput DIK_* scancodes used by DS3 fallback */
#define DIK_ESCAPE      0x01
#define DIK_1           0x02
#define DIK_2           0x03
#define DIK_3           0x04
#define DIK_4           0x05
#define DIK_W           0x11
#define DIK_E           0x12
#define DIK_R           0x13
#define DIK_A           0x1E
#define DIK_S           0x1F
#define DIK_D           0x20
#define DIK_G           0x22
#define DIK_LSHIFT      0x2A
#define DIK_RSHIFT      0x36
#define DIK_C           0x2E
#define DIK_M           0x32
#define DIK_SPACE       0x39

/* DS3 button bitmask (matches platform_sdl.c v74) */
#define DS3_CROSS       (1u << 0)
#define DS3_CIRCLE      (1u << 1)
#define DS3_SQUARE      (1u << 2)
#define DS3_TRIANGLE    (1u << 3)
#define DS3_L1          (1u << 4)
#define DS3_R1          (1u << 5)
#define DS3_L2          (1u << 6)
#define DS3_R2          (1u << 7)
#define DS3_SELECT      (1u << 8)
#define DS3_START       (1u << 9)
#define DS3_L3          (1u << 10)
#define DS3_R3          (1u << 11)
#define DS3_UP          (1u << 12)
#define DS3_DOWN        (1u << 13)
#define DS3_LEFT        (1u << 14)
#define DS3_RIGHT       (1u << 15)

/* Buffered input ring */
#define DI8_RING_CAP    512

typedef struct {
    uint32_t dwOfs;
    uint32_t dwData;
    uint32_t dwTimeStamp;
    uint32_t dwSequence;
} DI8Event;

typedef struct {
    int      used;
    int      kind;
    uint32_t guest_obj;
    int      acquired;
    int      refcount;
} DI8Device;

static DI8Device g_devs[8];
static uint32_t  g_vtbl_di   = 0;
static uint32_t  g_vtbl_dev  = 0;
static uint32_t  g_di_obj    = 0;
static int       g_inited    = 0;

/* Live input state */
static uint8_t   g_keys_kb[256];
static uint8_t   g_keys_ds3[256];
static uint8_t   g_keys_eff[256];      /* v74: unified USB KB | DS3 key state */
static int32_t   g_mouse_dx = 0;
static int32_t   g_mouse_dy = 0;
static int32_t   g_mouse_dz = 0;
static uint8_t   g_mouse_btn_hw[8];
static uint8_t   g_mouse_btn_ds3[8];
static uint8_t   g_mouse_btn_eff[8];   /* v73: unified effective button state */
static uint8_t   g_mouse_btn_latch[8]; /* v69: 1-frame click latch for 15 FPS responsiveness */
static uint32_t  g_seq = 1;

static DI8Event  g_kb_ring[DI8_RING_CAP];
static uint32_t  g_kb_head = 0, g_kb_tail = 0;
static DI8Event  g_ms_ring[DI8_RING_CAP];
static uint32_t  g_ms_head = 0, g_ms_tail = 0;

static uint32_t g_last_ts = 0u;
static void ring_push(DI8Event *ring, uint32_t *head, uint32_t *tail, uint32_t ofs, uint32_t data) {
    /* v86: Reserve 16 slots in g_ms_ring so fast mouse sweeps never evict LMB UP/DOWN events */
    uint32_t used = (*head + DI8_RING_CAP - *tail) % DI8_RING_CAP;
    if (ring == g_ms_ring && ofs < 12u && used >= (DI8_RING_CAP - 16u)) return;
    uint32_t next = (*head + 1u) % DI8_RING_CAP;
    if (next == *tail) *tail = (*tail + 1u) % DI8_RING_CAP;
    uint32_t ts = win32_peek_vclk_ms();
    if (ts < g_last_ts) ts = g_last_ts;
    g_last_ts = ts;
    ring[*head].dwOfs       = ofs;
    ring[*head].dwData      = data;
    ring[*head].dwTimeStamp = ts;
    ring[*head].dwSequence  = g_seq++;
    *head = next;
}

/* ---- Platform Feed API (called by platform_sdl.c v74 HybridKB) ---- */
static void key_sync(uint8_t dik_code) {
    uint8_t eff = g_keys_kb[dik_code] | g_keys_ds3[dik_code];
    if (g_keys_eff[dik_code] != eff) {
        g_keys_eff[dik_code] = eff;
        ring_push(g_kb_ring, &g_kb_head, &g_kb_tail, (uint32_t)dik_code, (uint32_t)eff);
    }
}

void dinput8_set_key(uint8_t dik_code, int down) {
    uint8_t v = down ? 0x80u : 0x00u;
    if (g_keys_kb[dik_code] != v) {
        g_keys_kb[dik_code] = v;
        key_sync(dik_code);
    }
}

static int32_t g_cursor_x = 400;
static int32_t g_cursor_y = 300;

void dinput8_get_cursor_pos(int32_t *out_x, int32_t *out_y) {
    if (out_x) *out_x = g_cursor_x;
    if (out_y) *out_y = g_cursor_y;
}

void dinput8_set_cursor_pos(int32_t x, int32_t y) {
    g_cursor_x = x;
    g_cursor_y = y;
}

uint16_t dinput8_get_vk_state(uint32_t vk) {
    int down = 0;
    switch (vk & 0xFFu) {
        case 0x01u: down = (g_mouse_btn_eff[0] | g_mouse_btn_latch[0]) != 0u; break; /* VK_LBUTTON */
        case 0x02u: down = (g_mouse_btn_eff[1] | g_mouse_btn_latch[1]) != 0u; break; /* VK_RBUTTON */
        case 0x04u: down = (g_mouse_btn_eff[2] | g_mouse_btn_latch[2]) != 0u; break; /* VK_MBUTTON */
        case 0x08u: down = g_keys_eff[0x0E] != 0u; break; /* VK_BACK */
        case 0x09u: down = g_keys_eff[0x0F] != 0u; break; /* VK_TAB */
        case 0x0Du: down = g_keys_eff[0x1C] != 0u; break; /* VK_RETURN */
        case 0x10u: down = (g_keys_eff[0x2A] | g_keys_eff[0x36]) != 0u; break; /* VK_SHIFT */
        case 0x11u: down = (g_keys_eff[0x1D] | g_keys_eff[0x9D]) != 0u; break; /* VK_CONTROL */
        case 0x12u: down = (g_keys_eff[0x38] | g_keys_eff[0xB8]) != 0u; break; /* VK_MENU (ALT) */
        case 0x1Bu: down = g_keys_eff[0x01] != 0u; break; /* VK_ESCAPE */
        case 0x20u: down = g_keys_eff[0x39] != 0u; break; /* VK_SPACE */
        case 0x25u: down = g_keys_eff[0xCB] != 0u; break; /* VK_LEFT */
        case 0x26u: down = g_keys_eff[0xC8] != 0u; break; /* VK_UP */
        case 0x27u: down = g_keys_eff[0xCD] != 0u; break; /* VK_RIGHT */
        case 0x28u: down = g_keys_eff[0xD0] != 0u; break; /* VK_DOWN */
        case 0x30u: down = g_keys_eff[0x0B] != 0u; break; /* v83: '0' -> DIK_0 */
        case 0x31u: down = g_keys_eff[0x02] != 0u; break; /* v83: '1' -> DIK_1 */
        case 0x32u: down = g_keys_eff[0x03] != 0u; break; /* v83: '2' -> DIK_2 */
        case 0x33u: down = g_keys_eff[0x04] != 0u; break; /* v83: '3' -> DIK_3 */
        case 0x34u: down = g_keys_eff[0x05] != 0u; break; /* v83: '4' -> DIK_4 */
        case 0x35u: down = g_keys_eff[0x06] != 0u; break; /* v83: '5' -> DIK_5 */
        case 0x36u: down = g_keys_eff[0x07] != 0u; break; /* v83: '6' -> DIK_6 */
        case 0x37u: down = g_keys_eff[0x08] != 0u; break; /* v83: '7' -> DIK_7 */
        case 0x38u: down = g_keys_eff[0x09] != 0u; break; /* v83: '8' -> DIK_8 */
        case 0x39u: down = g_keys_eff[0x0A] != 0u; break; /* v83: '9' -> DIK_9 */
        case 0x41u: down = g_keys_eff[0x1E] != 0u; break; /* 'A' */
        case 0x43u: down = g_keys_eff[0x2E] != 0u; break; /* 'C' */
        case 0x44u: down = g_keys_eff[0x20] != 0u; break; /* 'D' */
        case 0x45u: down = g_keys_eff[0x12] != 0u; break; /* 'E' */
        case 0x47u: down = g_keys_eff[0x22] != 0u; break; /* 'G' */
        case 0x4Du: down = g_keys_eff[0x32] != 0u; break; /* 'M' */
        case 0x52u: down = g_keys_eff[0x13] != 0u; break; /* 'R' */
        case 0x53u: down = g_keys_eff[0x1F] != 0u; break; /* 'S' */
        case 0x57u: down = g_keys_eff[0x11] != 0u; break; /* 'W' */
        case 0xA0u: down = g_keys_eff[0x2A] != 0u; break; /* VK_LSHIFT */
        case 0xA1u: down = g_keys_eff[0x36] != 0u; break; /* VK_RSHIFT */
        case 0xA2u: down = g_keys_eff[0x1D] != 0u; break; /* VK_LCONTROL */
        case 0xA3u: down = g_keys_eff[0x9D] != 0u; break; /* VK_RCONTROL */
        case 0xA4u: down = g_keys_eff[0x38] != 0u; break; /* VK_LMENU */
        case 0xA5u: down = g_keys_eff[0xB8] != 0u; break; /* VK_RMENU */
        default: break;
    }
    return down ? 0x8001u : 0x0000u;
}

static int32_t  g_ms_frame_dx = 0, g_ms_frame_dy = 0, g_ms_frame_dz = 0;
static uint32_t g_ms_frame_calls = 0u;

void dinput8_on_present(void) {
    g_ms_frame_dx = 0;
    g_ms_frame_dy = 0;
    g_ms_frame_dz = 0;
    g_ms_frame_calls = 0u;
    /* v88: Kill IGI 2 engine mouse down_count[i] (0x00708988) desync causing permanent blind firing */
    static uint8_t s_btn_up_frames[8] = { 0 };
    static uint32_t s_fix_log = 0u;
    int ms_ready = (g_inited && RD8(0x084B7230u) != 0u);
    for (int i = 0; i < 8; i++) {
        if (!g_mouse_btn_eff[i]) {
            g_mouse_btn_latch[i] = 0u;
            if (s_btn_up_frames[i] < 255u) s_btn_up_frames[i]++;
            if (ms_ready && s_btn_up_frames[i] >= 1u) {
                uint32_t dc = RD32(0x00708988u + (uint32_t)i * 4u);
                uint32_t bm = RD32(0x084B723Cu);
                if (dc != 0u || (bm & (1u << i)) != 0u) {
                    WR32(0x00708988u + (uint32_t)i * 4u, 0u);
                    WR32(0x007089C4u + (uint32_t)i * 4u, 0u);
                    WR8(0x007089B0u + (uint32_t)i, 0u);
                    WR8(0x007089B8u + (uint32_t)i, 0u);
                    WR32(0x084B723Cu, bm & ~(1u << i));
                    if (s_fix_log < 12u) {
                        s_fix_log++;
                        igi2_logf("DI8_FIX", "Cleared stuck mouse btn%d (dc=%u bm=0x%X)", i, (unsigned)dc, (unsigned)bm);
                    }
                }
            }
        } else {
            s_btn_up_frames[i] = 0u;
        }
    }
}

void dinput8_add_mouse_delta(int32_t dx, int32_t dy, int32_t dz) {
    g_mouse_dx += dx;
    g_mouse_dy += dy;
    g_mouse_dz += dz;
    g_cursor_x += dx;
    g_cursor_y += dy;
    if (g_cursor_x < 0) g_cursor_x = 0;
    if (g_cursor_x > 799) g_cursor_x = 799;
    if (g_cursor_y < 0) g_cursor_y = 0;
    if (g_cursor_y > 599) g_cursor_y = 599;
    if (dx != 0) ring_push(g_ms_ring, &g_ms_head, &g_ms_tail, 0u, (uint32_t)dx);
    if (dy != 0) ring_push(g_ms_ring, &g_ms_head, &g_ms_tail, 4u, (uint32_t)dy);
    if (dz != 0) ring_push(g_ms_ring, &g_ms_head, &g_ms_tail, 8u, (uint32_t)dz);
}

static void mouse_btn_sync(int btn_idx) {
    uint8_t eff = g_mouse_btn_hw[btn_idx] | g_mouse_btn_ds3[btn_idx];
    if (g_mouse_btn_eff[btn_idx] != eff) {
        g_mouse_btn_eff[btn_idx] = eff;
        ring_push(g_ms_ring, &g_ms_head, &g_ms_tail, (uint32_t)(12 + btn_idx), (uint32_t)eff);
    }
}

void dinput8_set_mouse_button(int btn_idx, int down) {
    if (btn_idx < 0 || btn_idx >= 8) return;
    uint8_t v = down ? 0x80u : 0x00u;
    if (g_mouse_btn_hw[btn_idx] != v) {
        g_mouse_btn_hw[btn_idx] = v;
        g_mouse_btn_latch[btn_idx] = v; /* v86: edge-only latch, cleared on release */
        mouse_btn_sync(btn_idx);
    }
}

static void ds3_sync_key(uint8_t dik, int down) {
    uint8_t v = down ? 0x80u : 0x00u;
    if (g_keys_ds3[dik] != v) {
        g_keys_ds3[dik] = v;
        key_sync(dik);
    }
}

void dinput8_update_ds3(float lx, float ly, float rx, float ry, uint32_t buttons) {
    const float dead = 0.22f;
    ds3_sync_key(DIK_W,      ly < -dead);
    ds3_sync_key(DIK_S,      ly >  dead);
    ds3_sync_key(DIK_A,      lx < -dead);
    ds3_sync_key(DIK_D,      lx >  dead);
    ds3_sync_key(DIK_SPACE,  (buttons & DS3_CROSS)    != 0u);
    ds3_sync_key(DIK_C,      (buttons & DS3_CIRCLE)   != 0u);
    /* v88: Square -> both DIK_E & DIK_RSHIFT (Activate) + diag log */
    {
        static uint8_t s_sq_prev = 0u;
        static uint32_t s_sq_log = 0u;
        uint8_t sq = (buttons & DS3_SQUARE) ? 1u : 0u;
        if (sq != s_sq_prev) {
            s_sq_prev = sq;
            if (s_sq_log < 12u) {
                s_sq_log++;
                igi2_logf("DS3_SQ", "Square=%u (DIK_E+RSHIFT) ts=%u", (unsigned)sq, (unsigned)win32_peek_vclk_ms());
            }
        }
        ds3_sync_key(DIK_E,      sq != 0u);
        ds3_sync_key(DIK_RSHIFT, sq != 0u);
    }
    ds3_sync_key(DIK_R,      (buttons & DS3_TRIANGLE) != 0u);
    ds3_sync_key(DIK_LSHIFT, (buttons & DS3_L3)       != 0u);
    ds3_sync_key(DIK_G,      (buttons & DS3_R1)       != 0u);
    ds3_sync_key(DIK_ESCAPE, (buttons & DS3_START)    != 0u);
    ds3_sync_key(DIK_M,      (buttons & DS3_SELECT)   != 0u);
    ds3_sync_key(DIK_1,      (buttons & DS3_UP)       != 0u);
    ds3_sync_key(DIK_2,      (buttons & DS3_RIGHT)    != 0u);
    ds3_sync_key(DIK_3,      (buttons & DS3_DOWN)     != 0u);
    ds3_sync_key(DIK_4,      (buttons & DS3_LEFT)     != 0u);

    /* v77: Right stick -> dinput8_add_mouse_delta (feeds GetDeviceState + GetDeviceData ring + cursor for main menu) */
    {
        int32_t mdx = (rx > 0.15f || rx < -0.15f) ? (int32_t)(rx * 14.0f) : 0;
        int32_t mdy = (ry > 0.15f || ry < -0.15f) ? (int32_t)(ry * 14.0f) : 0;
        if (mdx || mdy) dinput8_add_mouse_delta(mdx, mdy, 0);
    }

    uint8_t fire = (buttons & DS3_R2) ? 0x80u : 0x00u;
    uint8_t aim  = (buttons & DS3_L2) ? 0x80u : 0x00u;
    if (g_mouse_btn_ds3[0] != fire) {
        g_mouse_btn_ds3[0] = fire;
        mouse_btn_sync(0);
        static uint32_t s_r2_log = 0u;
        if (s_r2_log < 12u) {
            s_r2_log++;
            igi2_logf("DI8_R2", "R2 fire=0x%02X ts=%u", (unsigned)fire, (unsigned)win32_peek_vclk_ms());
        }
    }
    if (g_mouse_btn_ds3[1] != aim) {
        g_mouse_btn_ds3[1] = aim;
        mouse_btn_sync(1);
    }
}

/* ---- COM Setup ---- */
static uint32_t build_vtable(uint32_t iface, uint32_t slots) {
    uint32_t vt = guest_virt_alloc(slots * 4u);
    for (uint32_t s = 0; s < slots; s++) WR32(vt + s * 4u, DI8_MAKE_THUNK(iface, s));
    return vt;
}

void dinput8_init(void) {
    if (g_inited) return;
    memset(g_devs, 0, sizeof(g_devs));
    memset(g_keys_kb, 0, sizeof(g_keys_kb));
    memset(g_keys_ds3, 0, sizeof(g_keys_ds3));
    memset(g_keys_eff, 0, sizeof(g_keys_eff));
    memset(g_mouse_btn_hw, 0, sizeof(g_mouse_btn_hw));
    memset(g_mouse_btn_ds3, 0, sizeof(g_mouse_btn_ds3));
    memset(g_mouse_btn_eff, 0, sizeof(g_mouse_btn_eff));
    memset(g_mouse_btn_latch, 0, sizeof(g_mouse_btn_latch));
    g_vtbl_di  = build_vtable(DI8_IFACE_DI,     11u);
    g_vtbl_dev = build_vtable(DI8_IFACE_DEVICE, 32u);
    g_inited   = 1;
}

uint32_t dinput8_DirectInput8Create(uint32_t hinst, uint32_t dwVersion, uint32_t riid,
                                    uint32_t ppvOut, uint32_t punkOuter) {
    (void)hinst; (void)dwVersion; (void)riid; (void)punkOuter;
    dinput8_init();
    if (!g_di_obj) {
        g_di_obj = guest_virt_alloc(16u);
        WR32(g_di_obj, g_vtbl_di);
    }
    if (ppvOut) WR32(ppvOut, g_di_obj);
    return DI_OK;
}

static int32_t find_dev(uint32_t obj) {
    for (int32_t i = 0; i < 8; i++)
        if (g_devs[i].used && g_devs[i].guest_obj == obj) return i;
    return -1;
}

/* ---- Dispatchers ---- */
static uint32_t dispatch_di(uint32_t slot, uint32_t esp, uint32_t *out_pop) {
    uint32_t a1 = RD32(esp + 8u), a2 = RD32(esp + 12u);
    switch (slot) {
        case 0: *out_pop = 12u; if (a2) WR32(a2, RD32(esp + 4u)); return DI_OK;
        case 1: *out_pop = 4u;  return 1u;
        case 2: *out_pop = 4u;  return 0u;
        case 3: { /* CreateDevice(rguid, lplpDev, pUnkOuter) */
            *out_pop = 16u;
            int kind = DI8_DEV_KEYBOARD;
            if (a1) {
                uint32_t g0 = RD32(a1);
                if (g0 == 0x6F1D2B60u)      kind = DI8_DEV_MOUSE;
                else if (g0 == 0x6F1D2B61u) kind = DI8_DEV_KEYBOARD;
                else                        kind = DI8_DEV_GAMEPAD;
            }
            for (int i = 0; i < 8; i++) {
                if (!g_devs[i].used) {
                    g_devs[i].used = 1;
                    g_devs[i].kind = kind;
                    g_devs[i].acquired = 1;
                    g_devs[i].refcount = 1;
                    g_devs[i].guest_obj = guest_virt_alloc(16u);
                    WR32(g_devs[i].guest_obj, g_vtbl_dev);
                    if (a2) WR32(a2, g_devs[i].guest_obj);
                    igi2_logf("DI8_DEV", "CreateDevice id=%d kind=%d g0=0x%08X", i, kind, (unsigned)(a1 ? RD32(a1) : 0u));
                    return DI_OK;
                }
            }
            return DIERR_INVALID;
        }
        case 4:  *out_pop = 20u; return DI_OK;
        case 5:  *out_pop = 8u;  return DI_OK;
        case 6:  *out_pop = 12u; return DI_OK;
        case 7:  *out_pop = 12u; return DI_OK;
        case 8:  *out_pop = 16u; return DI_OK;
        case 9:  *out_pop = 24u; return DI_OK;
        case 10: *out_pop = 20u; return DI_OK;
        default: *out_pop = 4u;  return DI_OK;
    }
}

static uint32_t dispatch_dev(uint32_t slot, uint32_t esp, uint32_t *out_pop) {
    uint32_t obj = RD32(esp + 4u);
    int32_t  id  = find_dev(obj);
    uint32_t a1  = RD32(esp + 8u), a2 = RD32(esp + 12u), a3 = RD32(esp + 16u), a4 = RD32(esp + 20u);

    switch (slot) {
        case 0: *out_pop = 12u; if (a2) WR32(a2, obj); return DI_OK;
        case 1: *out_pop = 4u;  return (id >= 0) ? (uint32_t)(++g_devs[id].refcount) : 1u;
        case 2: *out_pop = 4u;
            if (id >= 0 && --g_devs[id].refcount <= 0) { g_devs[id].used = 0; return 0u; }
            return 1u;
        case 3: /* GetCapabilities (v76: populate dwAxes + dwButtons read by 0x004278C1) */
            *out_pop = 8u;
            if (a1 && id >= 0) {
                uint32_t sz = RD32(a1);
                for (uint32_t i = 4u; i < sz && i < 64u; i++) WR8(a1 + i, 0);
                WR32(a1 + 4u, 1u); /* DIDC_ATTACHED */
                if (g_devs[id].kind == DI8_DEV_MOUSE) {
                    WR32(a1 + 8u, 0x0112u); /* DI8DEVTYPE_MOUSE */
                    if (sz >= 16u) WR32(a1 + 12u, 3u); /* dwAxes */
                    if (sz >= 20u) WR32(a1 + 16u, 8u); /* dwButtons */
                } else {
                    WR32(a1 + 8u, 0x0113u); /* DI8DEVTYPE_KEYBOARD */
                    if (sz >= 20u) WR32(a1 + 16u, 128u); /* dwButtons */
                }
            }
            return DI_OK;
        case 4:  *out_pop = 16u; return DI_OK;
        case 5:  *out_pop = 12u; return DI_OK;
        case 6:  *out_pop = 12u; return DI_OK;
        case 7:  *out_pop = 4u;  if (id >= 0) g_devs[id].acquired = 1; return DI_OK;
        case 8:  *out_pop = 4u;  if (id >= 0) { g_devs[id].acquired = 0; if (g_devs[id].kind == DI8_DEV_MOUSE) memset(g_mouse_btn_latch, 0, sizeof(g_mouse_btn_latch)); } return DI_OK;
        case 9: { /* GetDeviceState(cbData, lpvData) */
            *out_pop = 12u;
            if (id < 0 || !a2) return DIERR_INVALID;
            if (g_devs[id].kind == DI8_DEV_KEYBOARD) {
                uint32_t n = (a1 < 256u) ? a1 : 256u;
                for (uint32_t i = 0; i < n; i++) WR8(a2 + i, g_keys_eff[i]);
            } else if (g_devs[id].kind == DI8_DEV_MOUSE) {
                if (a1 >= 16u) {
                    /* v76: fold new deltas into per-frame latch so 2nd GetDeviceState in same frame never zeroes dx/dy */
                    g_ms_frame_dx += g_mouse_dx;
                    g_ms_frame_dy += g_mouse_dy;
                    g_ms_frame_dz += g_mouse_dz;
                    g_mouse_dx = g_mouse_dy = g_mouse_dz = 0;
                    g_ms_frame_calls++;
                    {
                        static uint32_t s_gate_log = 0u;
                        if (s_gate_log < 3u && (g_ms_frame_dx || g_ms_frame_dy || g_ms_frame_calls >= 2u)) {
                            s_gate_log++;
                            igi2_logf("DI8_GATE", "w6c07d4=%u ms_en=%u kb_en=%u kb_sup=%u ms_btn_cap=%u fcalls=%u dx=%d dy=%d",
                                      (unsigned)RD32(0x006C07D4u), (unsigned)RD8(0x084B7230u),
                                      (unsigned)RD8(0x084B7861u), (unsigned)RD8(0x084B7860u),
                                      (unsigned)RD8(0x084B7231u), (unsigned)g_ms_frame_calls,
                                      (int)g_ms_frame_dx, (int)g_ms_frame_dy);
                        }
                    }
                    if (g_ms_frame_dx || g_ms_frame_dy || g_mouse_btn_eff[0] || g_mouse_btn_latch[0]) {
                        static uint32_t s_ms_st_log = 0u;
                        if (s_ms_st_log < 5u) {
                            s_ms_st_log++;
                            igi2_logf("DI8_MS_ST", "dx=%d dy=%d b0=0x%02X cb=%u fc=%u",
                                      (int)g_ms_frame_dx, (int)g_ms_frame_dy,
                                      (unsigned)(g_mouse_btn_eff[0] | g_mouse_btn_latch[0]),
                                      (unsigned)a1, (unsigned)g_ms_frame_calls);
                        }
                    }
                    WR32(a2 + 0u, (uint32_t)g_ms_frame_dx);
                    WR32(a2 + 4u, (uint32_t)g_ms_frame_dy);
                    WR32(a2 + 8u, (uint32_t)g_ms_frame_dz);
                    uint32_t nb = (a1 >= 20u) ? 8u : 4u;
                    int ms_eng_ready = (g_inited && RD8(0x084B7230u) != 0u);
                    for (uint32_t i = 0; i < nb; i++) {
                        uint8_t bv = g_mouse_btn_eff[i] | g_mouse_btn_latch[i];
                        WR8(a2 + 12u + i, bv);
                        g_mouse_btn_latch[i] = 0u;
                        /* v90: Zero engine down_count/bitmask immediately if physical+engine btn are both UP */
                        if (ms_eng_ready && bv == 0u && RD8(0x007089B8u + i) == 0u && RD8(0x007089B0u + i) == 0u) {
                            uint32_t dc = RD32(0x00708988u + i * 4u);
                            uint32_t bm = RD32(0x084B723Cu);
                            if (dc != 0u || (bm & (1u << i)) != 0u) {
                                WR32(0x00708988u + i * 4u, 0u);
                                WR32(0x007089C4u + i * 4u, 0u);
                                WR32(0x084B723Cu, bm & ~(1u << i));
                            }
                        }
                    }
                }
            } else {
                for (uint32_t i = 0; i < a1; i++) WR8(a2 + i, 0);
            }
            return DI_OK;
        }
        case 10: { /* GetDeviceData(cbObjData, rgdod, pdwInOut, dwFlags) */
            *out_pop = 20u;
            if (id < 0 || !a3) return DIERR_INVALID;
            uint32_t max_out = RD32(a3);
            uint32_t count = 0;
            int is_ms = (g_devs[id].kind == DI8_DEV_MOUSE);
            DI8Event *ring = is_ms ? g_ms_ring : g_kb_ring;
            uint32_t *head = is_ms ? &g_ms_head : &g_kb_head;
            uint32_t *tail = is_ms ? &g_ms_tail : &g_kb_tail;
            uint32_t cur = *tail;
            while (cur != *head && count < max_out) {
                if (!(a4 & DIGDD_PEEK) && is_ms &&
                    ring[cur].dwOfs >= 12u && ring[cur].dwOfs < 20u && (ring[cur].dwData & 0x80u)) {
                    g_mouse_btn_latch[ring[cur].dwOfs - 12u] = 0u;
                }
                if (is_ms && ring[cur].dwOfs == 12u) {
                    static uint32_t s_ms_btn_log = 0u;
                    if (s_ms_btn_log < 12u) {
                        s_ms_btn_log++;
                        igi2_logf("DI8_MS", "GetDeviceData btn0=0x%02X ts=%u seq=%u cb=%u fl=0x%X a2=0x%X",
                                  (unsigned)ring[cur].dwData, (unsigned)ring[cur].dwTimeStamp,
                                  (unsigned)ring[cur].dwSequence, (unsigned)a1, (unsigned)a4, (unsigned)a2);
                    }
                }
                if (a2) {
                    uint32_t dst = a2 + count * a1;
                    WR32(dst +  0u, ring[cur].dwOfs);
                    WR32(dst +  4u, ring[cur].dwData);
                    WR32(dst +  8u, ring[cur].dwTimeStamp);
                    WR32(dst + 12u, ring[cur].dwSequence);
                    if (a1 >= 20u) WR32(dst + 16u, 0u);
                }
                cur = (cur + 1u) % DI8_RING_CAP;
                count++;
            }
            if (!(a4 & DIGDD_PEEK)) *tail = cur;
            WR32(a3, count);
            return DI_OK;
        }
        case 11: *out_pop = 8u;  return DI_OK;
        case 12: *out_pop = 8u;  return DI_OK;
        case 13: *out_pop = 12u; return DI_OK;
        case 25: *out_pop = 4u;  return DI_OK;
        default:
            *out_pop = (slot == 14 || slot == 17 || slot == 19 || slot == 23 || slot == 29 || slot == 30) ? 16u
                     : (slot == 15 || slot == 21 || slot == 22 || slot == 24 || slot == 31) ? 8u
                     : (slot == 16 || slot == 20) ? 12u : 20u;
            return DI_OK;
    }
}

/* ---- Master DInput8 COM Thunk Dispatcher (called from recomp_rt.c) ---- */
int dinput8_com_dispatch(uint32_t thunk_va, uint32_t *io_esp, uint32_t *out_eax) {
    if (thunk_va < DI8_THUNK_BASE || thunk_va > DI8_THUNK_END) return 0;
    uint32_t iface = (thunk_va >> 12) & 0xFu;
    uint32_t slot  = (thunk_va >> 2)  & 0xFFu;
    uint32_t pop   = 4u;
    uint32_t ret   = DI_OK;
    if (iface == DI8_IFACE_DI)          ret = dispatch_di(slot, *io_esp, &pop);
    else if (iface == DI8_IFACE_DEVICE) ret = dispatch_dev(slot, *io_esp, &pop);
    if (out_eax) *out_eax = ret;
    *io_esp += 4u + pop; /* stdcall: pop return address + args */
    return 1;
}
