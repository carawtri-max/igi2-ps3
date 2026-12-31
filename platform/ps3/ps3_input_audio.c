/*
 * platform/ps3/ps3_input_audio.c
 * PS3 Hardware Clock (Anti-Slow-Mo) + Hardware-Synced 48kHz Audio Thread + USB KBM & DS3 Input
 */

#include <stdint.h>
#include <string.h>
#include <audio/audio.h>
#include <io/pad.h>
#include <io/kb.h>
#include <io/mouse.h>
#include <sys/thread.h>
#include <sys/systime.h>
#include <sys/event_queue.h>
#include <sys/process.h>
#include <sysutil/sysutil.h>
#include <stdlib.h>

/* ---- External Shim Hooks ---- */
extern void igi2_logf(const char *tag, const char *fmt, ...);
extern void guest_mem_shutdown(void);
extern void mss32_mix_block(float *out_lr, uint32_t frames);
extern void dinput8_set_key(uint8_t dik_code, int down);
extern void dinput8_add_mouse_delta(int32_t dx, int32_t dy, int32_t dz);
extern void dinput8_set_mouse_button(int btn_idx, int down);
extern void dinput8_update_ds3(float lx, float ly, float rx, float ry, uint32_t buttons);


/* ---- 0. Clean PS3 XMB Exit Handler (Prevents Black-Screen Hang on Quit) ---- */
static volatile int g_ps3_exit_requested = 0;
static volatile int g_ps3_exiting = 0;
static volatile int g_audio_running = 0;

void ps3_audio_shutdown(void);

void ps3_clean_exit(int code);
static void ps3_sysutil_exit_cb(u64 status, u64 param, void *usrdata) {
    (void)param;
    (void)usrdata;
    if (status == SYSUTIL_EXIT_GAME) {
        g_ps3_exit_requested = 1;
        ps3_clean_exit(0);
    }
}

void ps3_clean_exit(int code) {
    if (g_ps3_exiting) return;
    g_ps3_exiting = 1;
    g_audio_running = 0;
    igi2_logf("EXIT", "Instant PS3 shutdown requested (code=%d)...", code);
    guest_mem_shutdown();
#ifdef __lv2ppu__
    sysProcessExit(code);
#else
    exit(code);
#endif
}

/* ---- 1. Exact Real-Time Hardware Clock (Prevents Jones Slow-Mo!) ---- */
static uint64_t g_start_ns = 0;

uint64_t ps3_get_qpf(void) {
    return 1000000000ULL; /* Exact 1 GHz nanosecond wall clock */
}

uint64_t ps3_get_qpc(void) {
    u64 sec = 0, nsec = 0;
    sysGetCurrentTime(&sec, &nsec);
    return (uint64_t)sec * 1000000000ULL + (uint64_t)nsec;
}

uint32_t ps3_get_ticks_ms(void) {
    uint64_t now = ps3_get_qpc();
    if (g_start_ns == 0) g_start_ns = now;
    return (uint32_t)((now - g_start_ns) / 1000000ULL);
}

/* ---- 2. Hardware-Synced 48 kHz Stereo Audio Thread (Zero-Buzz Monotonic Ring Writer) ---- */
static u32               g_audio_port    = 0;
static audioPortConfig   g_audio_cfg;
static sys_ppu_thread_t  g_audio_tid     = 0;
static int               g_audio_has_q   = 0;
static sys_event_queue_t g_audio_q       = 0;
static sys_ipc_key_t     g_audio_qkey    = 0;

static void write_ring_block(float *ring, u32 blk, u32 ch_stride, const float *mix_buf) {
    float *dst = ring + (size_t)blk * AUDIO_BLOCK_SAMPLES * ch_stride;
    if (ch_stride == 2u) {
        memcpy(dst, mix_buf, (size_t)AUDIO_BLOCK_SAMPLES * 2u * sizeof(float));
    } else {
        memset(dst, 0, (size_t)AUDIO_BLOCK_SAMPLES * ch_stride * sizeof(float));
        for (u32 i = 0; i < AUDIO_BLOCK_SAMPLES; i++) {
            dst[i * ch_stride + 0u] = mix_buf[i * 2u + 0u];
            dst[i * ch_stride + 1u] = mix_buf[i * 2u + 1u];
        }
    }
#ifdef __lv2ppu__
    __asm__ volatile ("lwsync" ::: "memory");
#endif
}

static void ps3_audio_thread(void *arg) {
    (void)arg;
    float *ring = (float *)(uintptr_t)g_audio_cfg.audioDataStart;
    volatile u64 *read_idx_ptr = (volatile u64 *)(uintptr_t)g_audio_cfg.readIndex;
    const u32 num_blocks = (u32)(g_audio_cfg.numBlocks ? g_audio_cfg.numBlocks : AUDIO_BLOCK_8);
    const u32 ch_stride  = (u32)(g_audio_cfg.channelCount ? g_audio_cfg.channelCount : AUDIO_PORT_2CH);

    /*
     * Monotonic block writer synced to PS3 cellAudio 5.333ms notify queue.
     * Never stalls even if readIndex is 32-bit vs 64-bit on Big-Endian PPU,
     * eliminating stuck-slot 23.4 Hz ring buzz completely!
     */
    u64 first_r64 = read_idx_ptr ? *read_idx_ptr : 0ULL;
    u32 init_lo   = (u32)(first_r64 & 0xFFFFFFFFu);
    u32 init_hi   = (u32)(first_r64 >> 32);
    u32 write_blk = ((init_lo < num_blocks ? init_lo : (init_hi % num_blocks)) + 2u) % num_blocks;
    int ridx_mode = 0; /* 0=unknown, 1=u64-low advancing, 2=u32-high advancing */
    u32 tick_cnt  = 0u;
    u32 last_cur  = 0xFFFFFFFFu;

    float mix_buf[AUDIO_BLOCK_SAMPLES * 2u];

    while (g_audio_running) {
        if (g_audio_has_q) {
            sys_event_t ev;
            s32 qrc = sysEventQueueReceive(g_audio_q, &ev, 20000ULL);
            if (!g_audio_running) break;
            if (qrc != 0) continue; /* timeout: do not over-advance */
        } else {
            sysUsleep(5333);
            if (!g_audio_running) break;
        }

        tick_cnt++;

        /* Auto-detect readIndex endianness/width without ever stalling playback */
        u64 r64 = read_idx_ptr ? *read_idx_ptr : 0ULL;
        u32 r_lo = (u32)(r64 & 0xFFFFFFFFu);
        u32 r_hi = (u32)(r64 >> 32);
        if (ridx_mode == 0) {
            if (r_lo != init_lo)      ridx_mode = 1;
            else if (r_hi != init_hi) ridx_mode = 2;
        }

        if (tick_cnt == 1u || tick_cnt == 20u) {
            igi2_logf("AUD", "TICK#%u r64=0x%08X%08X mode=%d wblk=%u",
                      (unsigned)tick_cnt, (unsigned)r_hi, (unsigned)r_lo,
                      ridx_mode, (unsigned)write_blk);
        }

        if (ridx_mode != 0) {
            u32 cur_read = ((ridx_mode == 1) ? r_lo : r_hi) % num_blocks;
            /* Keep write_blk safely 2 blocks ahead of hardware DMA read pointer */
            if (cur_read != last_cur) {
                u32 ahead = (write_blk + num_blocks - cur_read) % num_blocks;
                if (ahead == 0u || ahead > 4u) {
                    write_blk = (cur_read + 2u) % num_blocks;
                }
                last_cur = cur_read;
            }
        }

        /* Always mix & write 1 fresh block every hardware tick (outputs clean silence when idle) */
        mss32_mix_block(mix_buf, AUDIO_BLOCK_SAMPLES);
        write_ring_block(ring, write_blk, ch_stride, mix_buf);
        write_blk = (write_blk + 1u) % num_blocks;
    }
}

void ps3_audio_init(void) {
    if (g_audio_running) return;
    s32 rc = audioInit();
    if (rc != 0) {
        igi2_logf("AUD", "audioInit failed rc=0x%08X", (unsigned)rc);
        return;
    }

    audioPortParam ap;
    memset(&ap, 0, sizeof(ap));
    ap.numChannels = AUDIO_PORT_2CH;
    ap.numBlocks   = AUDIO_BLOCK_8;
    ap.attrib      = AUDIO_PORT_INITLEVEL;
    ap.level       = 1.0f;

    rc = audioPortOpen(&ap, &g_audio_port);
    if (rc != 0) {
        ap.attrib = 0;
        rc = audioPortOpen(&ap, &g_audio_port);
        if (rc != 0) {
            igi2_logf("AUD", "audioPortOpen failed rc=0x%08X", (unsigned)rc);
            return;
        }
    }
    rc = audioGetPortConfig(g_audio_port, &g_audio_cfg);
    if (rc != 0) {
        igi2_logf("AUD", "audioGetPortConfig failed rc=0x%08X", (unsigned)rc);
        return;
    }

    /* Zero the entire audio ring buffer before starting DMA playback */
    if (g_audio_cfg.audioDataStart && g_audio_cfg.numBlocks) {
        u32 ch = (u32)(g_audio_cfg.channelCount ? g_audio_cfg.channelCount : AUDIO_PORT_2CH);
        size_t ring_bytes = (size_t)g_audio_cfg.numBlocks * AUDIO_BLOCK_SAMPLES * ch * sizeof(float);
        memset((void *)(uintptr_t)g_audio_cfg.audioDataStart, 0, ring_bytes);
    }

    /* Register official PS3 cellAudio hardware notify event queue (5.333ms exact tick) */
    g_audio_has_q = 0;
    if (audioCreateNotifyEventQueue(&g_audio_q, &g_audio_qkey) == 0) {
        if (audioSetNotifyEventQueue(g_audio_qkey) == 0) {
            g_audio_has_q = 1;
        } else {
            sysEventQueueDestroy(g_audio_q, 0);
            g_audio_q = 0;
        }
    }

    rc = audioPortStart(g_audio_port);
    if (rc != 0) {
        igi2_logf("AUD", "audioPortStart failed rc=0x%08X", (unsigned)rc);
        return;
    }

    g_audio_running = 1;
    sysThreadCreate(&g_audio_tid, ps3_audio_thread, NULL, 400, 0x10000, THREAD_JOINABLE, "igi2_audio");
    igi2_logf("AUD", "PS3 cellAudio 48kHz stereo started (port=%u ch=%u blocks=%u notify=%d ring=0x%08X ridx=0x%08X)",
              (unsigned)g_audio_port, (unsigned)g_audio_cfg.channelCount,
              (unsigned)g_audio_cfg.numBlocks, g_audio_has_q,
              (unsigned)g_audio_cfg.audioDataStart, (unsigned)g_audio_cfg.readIndex);
}

void ps3_audio_shutdown(void) {
    if (!g_audio_running) return;
    g_audio_running = 0;
    if (g_audio_tid) { u64 jret = 0; sysThreadJoin(g_audio_tid, &jret); g_audio_tid = 0; }
    if (g_audio_cfg.audioDataStart && g_audio_cfg.numBlocks) {
        u32 ch = (u32)(g_audio_cfg.channelCount ? g_audio_cfg.channelCount : AUDIO_PORT_2CH);
        size_t ring_bytes = (size_t)g_audio_cfg.numBlocks * AUDIO_BLOCK_SAMPLES * ch * sizeof(float);
        memset((void *)(uintptr_t)g_audio_cfg.audioDataStart, 0, ring_bytes);
    }
    audioPortStop(g_audio_port);
    if (g_audio_has_q) {
        audioRemoveNotifyEventQueue(g_audio_qkey);
        sysEventQueueDestroy(g_audio_q, 0);
        g_audio_has_q = 0;
    }
    audioPortClose(g_audio_port);
}

/* ---- 3. Hybrid USB Keyboard + USB Mouse + DualShock 3 Input ---- */
static int     g_input_inited = 0;
static uint8_t  g_prev_hid[256];
static uint8_t  g_kb_cfg_done[4];
static u8       g_mouse_conn_port[4];
static uint32_t g_kb_log_cnt = 0u;

/* USB HID Usage ID -> DirectInput DIK_* scancode map */
static const uint8_t g_hid_to_dik[128] = {
    [0x04] = 0x1E, /* A */ [0x05] = 0x30, /* B */ [0x06] = 0x2E, /* C */ [0x07] = 0x20, /* D */
    [0x08] = 0x12, /* E */ [0x09] = 0x21, /* F */ [0x0A] = 0x22, /* G */ [0x0B] = 0x23, /* H */
    [0x0C] = 0x17, /* I */ [0x0D] = 0x24, /* J */ [0x0E] = 0x25, /* K */ [0x0F] = 0x26, /* L */
    [0x10] = 0x32, /* M */ [0x11] = 0x31, /* N */ [0x12] = 0x18, /* O */ [0x13] = 0x19, /* P */
    [0x14] = 0x10, /* Q */ [0x15] = 0x13, /* R */ [0x16] = 0x1F, /* S */ [0x17] = 0x14, /* T */
    [0x18] = 0x16, /* U */ [0x19] = 0x2F, /* V */ [0x1A] = 0x11, /* W */ [0x1B] = 0x2D, /* X */
    [0x1C] = 0x15, /* Y */ [0x1D] = 0x2C, /* Z */
    [0x1E] = 0x02, /* 1 */ [0x1F] = 0x03, /* 2 */ [0x20] = 0x04, /* 3 */ [0x21] = 0x05, /* 4 */
    [0x22] = 0x06, /* 5 */ [0x23] = 0x07, /* 6 */ [0x24] = 0x08, /* 7 */ [0x25] = 0x09, /* 8 */
    [0x26] = 0x0A, /* 9 */ [0x27] = 0x0B, /* 0 */
    [0x28] = 0x1C, /* ENTER */ [0x29] = 0x01, /* ESC */ [0x2A] = 0x0E, /* BACKSPACE */
    [0x2B] = 0x0F, /* TAB */   [0x2C] = 0x39, /* SPACE */
    [0x2D] = 0x0C, /* - */     [0x2E] = 0x0D, /* = */
    [0x2F] = 0x1A, /* [ */     [0x30] = 0x1B, /* ] */   [0x31] = 0x2B, /* backslash */
    [0x33] = 0x27, /* ; */     [0x34] = 0x28, /* ' */   [0x35] = 0x29, /* grave ~ */
    [0x36] = 0x33, /* , */     [0x37] = 0x34, /* . */   [0x38] = 0x35, /* / */
    [0x39] = 0x2A, /* v82: CAPS -> DIK_LSHIFT (instant standalone Shift on PS3 KB_RMODE_PACKET) */
    [0x3A] = 0x3B, /* F1 */  [0x3B] = 0x3C, /* F2 */  [0x3C] = 0x3D, /* F3 */  [0x3D] = 0x3E, /* F4 */
    [0x3E] = 0x3F, /* F5 */  [0x3F] = 0x40, /* F6 */  [0x40] = 0x41, /* F7 */  [0x41] = 0x42, /* F8 */
    [0x42] = 0x43, /* F9 */  [0x43] = 0x44, /* F10 */ [0x44] = 0x57, /* F11 */ [0x45] = 0x58, /* F12 */
    [0x49] = 0xD2, /* INS */ [0x4A] = 0xC7, /* HOME */ [0x4B] = 0xC9, /* PGUP */
    [0x4C] = 0xD3, /* DEL */ [0x4D] = 0xCF, /* END */  [0x4E] = 0xD1, /* PGDN */
    [0x4F] = 0xCD, /* RIGHT */ [0x50] = 0xCB, /* LEFT */
    [0x51] = 0xD0, /* DOWN */  [0x52] = 0xC8, /* UP */
    [0x58] = 0x9C  /* KPAD_ENTER */
};

void ps3_input_init(void) {
    sysUtilRegisterCallback(1, ps3_sysutil_exit_cb, NULL);
    if (g_input_inited) return;
    memset(g_prev_hid, 0, sizeof(g_prev_hid));
    memset(g_kb_cfg_done, 0, sizeof(g_kb_cfg_done));
    memset(g_mouse_conn_port, 0, sizeof(g_mouse_conn_port));
    s32 r_pad = ioPadInit(7);
    s32 r_kb  = ioKbInit(4);
    s32 r_ms  = ioMouseInit(4);
    igi2_logf("INPUT", "ps3_input_init: pad=%d kb=%d mouse=%d", (int)r_pad, (int)r_kb, (int)r_ms);
    g_start_ns = ps3_get_qpc();
    g_input_inited = 1;
}

void ps3_poll_input(void) {
    if (g_ps3_exit_requested) ps3_clean_exit(0);
    if (!g_input_inited) ps3_input_init();

    uint32_t now_ms = ps3_get_ticks_ms();
    static uint32_t s_last_pad_ms = 0u;
    int poll_pad = (s_last_pad_ms == 0u || (now_ms - s_last_pad_ms) >= 8u);
    if (poll_pad) {
        s_last_pad_ms = now_ms;
        sysUtilCheckCallback();
        if (g_ps3_exit_requested) ps3_clean_exit(0);
    }

    /* DualShock 3 (v74: fresh-packet-only dinput8_update_ds3 + drift baseline subtraction; USB KB/Mouse never rate-limited) */
    static int      s_ds3_connected = 0;
    static int      s_ds3_has_last  = 0;
    static padData  s_ds3_last_pd;
    static int      s_ds3_r2_armed     = 0;
    static int      s_ds3_btn_takeover = 0;
    static uint32_t s_ds3_r2_rel_ms    = 0u;
    static int      s_ds3_has_base     = 0;
    static float    s_ds3_base_lx = 0.0f, s_ds3_base_ly = 0.0f, s_ds3_base_rx = 0.0f, s_ds3_base_ry = 0.0f;
    static uint32_t s_usb_last_ms      = 0u;
    /* v86: Restore 1.5s USB cooldown so resting DS3 R2 never phantom-fires during USB KBM play */
    int usb_recent = (s_usb_last_ms != 0u && (now_ms - s_usb_last_ms) < 3000u);

    padInfo pinfo;
    if (poll_pad && ioPadGetInfo(&pinfo) == 0 && pinfo.status[0]) {
        if (!s_ds3_connected) {
            s_ds3_connected = 1;
            s_ds3_has_last  = 0;
            s_ds3_r2_armed  = 0;
            s_ds3_btn_takeover = 0;
            s_ds3_r2_rel_ms = 0u;
            s_ds3_has_base  = 0;
        }
        padData tmp;
        memset(&tmp, 0, sizeof(tmp));
        int ds3_fresh = 0;
        if (ioPadGetData(0, &tmp) == 0 && tmp.len >= 8) {
            s_ds3_last_pd  = tmp;
            s_ds3_has_last = 1;
            ds3_fresh      = 1;
        }
        if (ds3_fresh && s_ds3_has_last) {
            const padData *pd = &s_ds3_last_pd;
            float lx = ((float)pd->ANA_L_H - 127.5f) / 127.5f;
            float ly = ((float)pd->ANA_L_V - 127.5f) / 127.5f;
            float rx = ((float)pd->ANA_R_H - 127.5f) / 127.5f;
            float ry = ((float)pd->ANA_R_V - 127.5f) / 127.5f;
            if (!s_ds3_has_base) {
                float alx = lx < 0.0f ? -lx : lx, aly = ly < 0.0f ? -ly : ly;
                float arx = rx < 0.0f ? -rx : rx, ary = ry < 0.0f ? -ry : ry;
                if (alx < 0.35f && aly < 0.35f && arx < 0.35f && ary < 0.35f) {
                    s_ds3_base_lx = lx; s_ds3_base_ly = ly;
                    s_ds3_base_rx = rx; s_ds3_base_ry = ry;
                    s_ds3_has_base = 1;
                }
            }
            float dlx = lx - s_ds3_base_lx; if (dlx < 0.0f) dlx = -dlx;
            float dly = ly - s_ds3_base_ly; if (dly < 0.0f) dly = -dly;
            float drx = rx - s_ds3_base_rx; if (drx < 0.0f) drx = -drx;
            float dry = ry - s_ds3_base_ry; if (dry < 0.0f) dry = -dry;
            int sticks_moved = (dlx > 0.20f || dly > 0.20f || drx > 0.20f || dry > 0.20f);

            uint32_t btns = 0;
            if (pd->BTN_CROSS)    btns |= (1u << 0);
            if (pd->BTN_CIRCLE)   btns |= (1u << 1);
            if (pd->BTN_SQUARE)   btns |= (1u << 2);
            if (pd->BTN_TRIANGLE) btns |= (1u << 3);
            if (pd->BTN_L1)       btns |= (1u << 4);
            if (pd->BTN_R1)       btns |= (1u << 5);
            if (pd->BTN_L2)       btns |= (1u << 6);
            if (pd->BTN_SELECT)   btns |= (1u << 8);
            if (pd->BTN_START)    btns |= (1u << 9);
            if (pd->BTN_L3)       btns |= (1u << 10);
            if (pd->BTN_R3)       btns |= (1u << 11);
            if (pd->BTN_UP)       btns |= (1u << 12);
            if (pd->BTN_DOWN)     btns |= (1u << 13);
            if (pd->BTN_LEFT)     btns |= (1u << 14);
            if (pd->BTN_RIGHT)    btns |= (1u << 15);

            int usb_kbm_present = (g_kb_cfg_done[0] || g_kb_cfg_done[1] || g_kb_cfg_done[2] || g_kb_cfg_done[3] ||
                                   g_mouse_conn_port[0] || g_mouse_conn_port[1] || g_mouse_conn_port[2] || g_mouse_conn_port[3]);
            if (usb_recent) s_ds3_btn_takeover = 0;
            /* v87: Any DS3 button, stick move, or fresh armed R2 press wakes DS3 cleanly */
            if (!usb_recent && (btns != 0u || sticks_moved)) s_ds3_btn_takeover = 1;

            if (!pd->BTN_R2) {
                if (s_ds3_r2_rel_ms == 0u) s_ds3_r2_rel_ms = now_ms ? now_ms : 1u;
                else if ((now_ms - s_ds3_r2_rel_ms) >= 250u) s_ds3_r2_armed = 1;
            } else {
                s_ds3_r2_rel_ms = 0u;
                if (usb_recent) {
                    s_ds3_r2_armed = 0;
                } else if (s_ds3_r2_armed && (!usb_kbm_present || s_ds3_btn_takeover)) {
                    /* v90: Never let resting DS3 R2 alone wake DS3 when USB KBM is connected */
                    btns |= (1u << 7);
                }
            }
            /* v78: Always allow DS3 Right Stick cursor when sticks moved, even if USB KBM muted R2 fire */
            if (usb_kbm_present && !s_ds3_btn_takeover) {
                if (sticks_moved && !usb_recent) {
                    dinput8_update_ds3(0.0f, 0.0f, rx - s_ds3_base_rx, ry - s_ds3_base_ry, 0u);
                } else {
                    dinput8_update_ds3(0.0f, 0.0f, 0.0f, 0.0f, 0u);
                }
            } else {
                dinput8_update_ds3(lx - s_ds3_base_lx, ly - s_ds3_base_ly,
                                   rx - s_ds3_base_rx, ry - s_ds3_base_ry, btns);
            }
        }
    } else if (poll_pad && s_ds3_connected) {
        s_ds3_connected = 0;
        s_ds3_has_last  = 0;
        s_ds3_r2_armed  = 0;
        s_ds3_btn_takeover = 0;
        s_ds3_r2_rel_ms = 0u;
        s_ds3_has_base  = 0;
        dinput8_update_ds3(0.0f, 0.0f, 0.0f, 0.0f, 0u);
    }

    /* USB Keyboard (scan ports 0..3; configure RAW + PACKET once on connect, keep held keys on nb==0) */
    KbInfo kinfo;
    if (ioKbGetInfo(&kinfo) == 0) {
        for (u32 kp = 0u; kp < 4u; kp++) {
            if (!kinfo.status[kp]) {
                if (g_kb_cfg_done[kp]) {
                    g_kb_cfg_done[kp] = 0u;
                    for (int d = 1; d < 256; d++) {
                        if (g_prev_hid[d]) { dinput8_set_key((uint8_t)d, 0); g_prev_hid[d] = 0u; }
                    }
                }
                continue;
            }
            if (!g_kb_cfg_done[kp]) {
                s32 rc_ct = ioKbSetCodeType(kp, KB_CODETYPE_RAW);
                s32 rc_rm = ioKbSetReadMode(kp, KB_RMODE_PACKET);
                ioKbClearBuf(kp);
                KbConfig kcfg;
                memset(&kcfg, 0, sizeof(kcfg));
                s32 rc_gc = ioKbGetConfiguration(kp, &kcfg);
                g_kb_cfg_done[kp] = 1u;
                igi2_logf("KB_CFG", "port=%u rc_ct=%d rc_rm=%d rc_gc=%d rmode=%u ct=%u map=%u",
                          (unsigned)kp, (int)rc_ct, (int)rc_rm, (int)rc_gc,
                          (unsigned)kcfg.rmode, (unsigned)kcfg.codetype, (unsigned)kcfg.mapping);
            }
            KbData kd;
            memset(&kd, 0, sizeof(kd));
            if (ioKbRead(kp, &kd) == 0) {
                /* v76: endian-safe mkey read (1/2/4B) + track modifier release when nb==0 && mkey drops to 0 */
                uint32_t mkey_bits = 0u;
                if (sizeof(kd.mkey) == 1u) {
                    uint8_t b = 0u; memcpy(&b, &kd.mkey, 1u); mkey_bits = (uint32_t)b;
                } else if (sizeof(kd.mkey) == 2u) {
                    uint16_t h = 0u; memcpy(&h, &kd.mkey, 2u); mkey_bits = (uint32_t)h;
                } else {
                    memcpy(&mkey_bits, &kd.mkey, sizeof(mkey_bits));
                }
                /* v78: NEVER clear held Shift/modifiers on empty polls (nb==0 && mkey==0)!
                 * Matches SDL2 PSL1GHT contract: nb==0 means no new USB packet arrived. */
                if (kd.nb_keycode > 0 || mkey_bits != 0u) {
                    s_usb_last_ms = now_ms ? now_ms : 1u;
                    uint8_t cur_hid[256];
                    if (kd.nb_keycode > 0) {
                        memset(cur_hid, 0, sizeof(cur_hid));
                        for (s32 i = 0; i < kd.nb_keycode && i < 62; i++) {
                            u16 kc = kd.keycode[i] & 0xFFu;
                            if (kc > 0u && kc < 128u && g_hid_to_dik[kc]) {
                                cur_hid[g_hid_to_dik[kc]] = 1u;
                            } else if (kc == 0xE0u) {
                                cur_hid[0x1D] = 1u; /* HID L_CTRL -> DIK_LCONTROL */
                            } else if (kc == 0xE1u) {
                                cur_hid[0x2A] = 1u; cur_hid[0x36] = 1u; /* v82: HID L_SHIFT -> L+R SHIFT */
                            } else if (kc == 0xE2u) {
                                cur_hid[0x38] = 1u; /* HID L_ALT -> DIK_LMENU */
                            } else if (kc == 0xE4u) {
                                cur_hid[0x9D] = 1u; /* HID R_CTRL -> DIK_RCONTROL */
                            } else if (kc == 0xE5u) {
                                cur_hid[0x2A] = 1u; cur_hid[0x36] = 1u; /* v82: HID R_SHIFT -> L+R SHIFT */
                            } else if (kc == 0xE6u) {
                                cur_hid[0xB8] = 1u; /* HID R_ALT -> DIK_RMENU */
                            }
                        }
                    } else {
                        memcpy(cur_hid, g_prev_hid, sizeof(cur_hid));
                        cur_hid[0x1D] = cur_hid[0x2A] = cur_hid[0x38] = 0u;
                        cur_hid[0x9D] = cur_hid[0x36] = cur_hid[0xB8] = 0u;
                    }
                    uint32_t mk = mkey_bits;
                    if (mk & 0x01u) cur_hid[0x1D] = 1u; /* L_CTRL */
                    if (mk & 0x22u) { cur_hid[0x2A] = 1u; cur_hid[0x36] = 1u; } /* v82: L/R SHIFT -> both DIK_LSHIFT & DIK_RSHIFT */
                    if (mk & 0x04u) cur_hid[0x38] = 1u; /* L_ALT */
                    if (mk & 0x10u) cur_hid[0x9D] = 1u; /* R_CTRL */
                    if (mk & 0x40u) cur_hid[0xB8] = 1u; /* R_ALT */
                    if (g_kb_log_cnt < 10u) {
                        g_kb_log_cnt++;
                        igi2_logf("KB", "port=%u nb=%d k0=0x%02X mkey=0x%08X sz=%u",
                                  (unsigned)kp, (int)kd.nb_keycode,
                                  (unsigned)(kd.keycode[0] & 0xFFu),
                                  (unsigned)mkey_bits, (unsigned)sizeof(kd.mkey));
                    }
                    static uint32_t s_kb_mod_log = 0u;
                    if (s_kb_mod_log < 16u &&
                        (mkey_bits != 0u || cur_hid[0x2A] != g_prev_hid[0x2A] || cur_hid[0x36] != g_prev_hid[0x36] ||
                         (kd.nb_keycode > 0 && (kd.keycode[0] & 0xFFu) == 0u))) {
                        s_kb_mod_log++;
                        igi2_logf("KB_MOD", "port=%u nb=%d k0=0x%04X mkey=0x%08X ls=%u rs=%u",
                                  (unsigned)kp, (int)kd.nb_keycode,
                                  (unsigned)kd.keycode[0], (unsigned)mkey_bits,
                                  (unsigned)cur_hid[0x2A], (unsigned)cur_hid[0x36]);
                    }
                    for (int d = 1; d < 256; d++) {
                        if (cur_hid[d] != g_prev_hid[d]) {
                            dinput8_set_key((uint8_t)d, cur_hid[d]);
                            g_prev_hid[d] = cur_hid[d];
                        }
                    }
                }
            }
        }
    }

    /* USB Mouse (v74b: zeroed structs, connect log, ioMouseGetData fallback, 8-packet diag) */
    static u8 s_mouse_btn_port[4]  = { 0u, 0u, 0u, 0u };
    static uint32_t s_ms_log_cnt   = 0u;
    mouseInfo minfo;
    memset(&minfo, 0, sizeof(minfo));
    if (ioMouseGetInfo(&minfo) == 0) {
        int any_change = 0;
        static u8 s_mouse_btn_prev = 0u;
        u8 seen_down = 0u;
        for (u32 mp = 0u; mp < 4u; mp++) {
            if (!minfo.status[mp]) {
                if (g_mouse_conn_port[mp]) { g_mouse_conn_port[mp] = 0u; }
                if (s_mouse_btn_port[mp]) { s_mouse_btn_port[mp] = 0u; any_change = 1; }
                continue;
            }
            if (!g_mouse_conn_port[mp]) {
                g_mouse_conn_port[mp] = 1u;
                igi2_logf("MS", "USB Mouse connected on port %u (status=%u vid=0x%04X pid=0x%04X conn=%u)",
                          (unsigned)mp, (unsigned)minfo.status[mp],
                          (unsigned)minfo.vendor_id[mp], (unsigned)minfo.product_id[mp],
                          (unsigned)minfo.connected);
            }
            /* v86: Unified s_mouse_btn_prev across list/single/disconnect paths (fixes stuck LMB) */
            mouseDataList ml;
            memset(&ml, 0, sizeof(ml));
            s32 mr = ioMouseGetDataList(mp, &ml);
            if (mr == 0 && ml.count > 0) {
                int32_t dx = 0, dy = 0, dz = 0;
                for (u32 i = 0; i < ml.count && i < 8u; i++) {
                    dx += (int32_t)(int8_t)ml.list[i].x_axis;
                    dy += (int32_t)(int8_t)ml.list[i].y_axis;
                    dz += (int32_t)(int8_t)ml.list[i].wheel;
                    u8 b = ml.list[i].buttons;
                    seen_down |= b;
                    if (b != s_mouse_btn_port[mp]) {
                        s_mouse_btn_port[mp] = b;
                        u8 comb = s_mouse_btn_port[0] | s_mouse_btn_port[1] | s_mouse_btn_port[2] | s_mouse_btn_port[3];
                        if (comb != s_mouse_btn_prev) {
                            s_mouse_btn_prev = comb;
                            s_usb_last_ms = now_ms ? now_ms : 1u;
                            dinput8_set_mouse_button(0, (comb & 1u) != 0u);
                            dinput8_set_mouse_button(1, (comb & 2u) != 0u);
                            dinput8_set_mouse_button(2, (comb & 4u) != 0u);
                        }
                    }
                }
                if (s_ms_log_cnt < 8u && (dx || dy || dz || seen_down)) {
                    s_ms_log_cnt++;
                    igi2_logf("MS", "list port=%u cnt=%u dx=%d dy=%d dz=%d btn=0x%02X",
                              (unsigned)mp, (unsigned)ml.count, (int)dx, (int)dy, (int)dz, (unsigned)s_mouse_btn_port[mp]);
                }
                if (dx || dy || dz) { s_usb_last_ms = now_ms ? now_ms : 1u; dinput8_add_mouse_delta(dx, dy, dz * 120); }
            } else if (mr != 0) {
                mouseData md;
                memset(&md, 0, sizeof(md));
                if (ioMouseGetData(mp, &md) == 0 && md.update) {
                    int32_t dx = (int32_t)(int8_t)md.x_axis;
                    int32_t dy = (int32_t)(int8_t)md.y_axis;
                    int32_t dz = (int32_t)(int8_t)md.wheel;
                    seen_down |= md.buttons;
                    if (md.buttons != s_mouse_btn_port[mp]) {
                        s_mouse_btn_port[mp] = md.buttons;
                        any_change = 1;
                    }
                    if (s_ms_log_cnt < 8u && (dx || dy || dz || md.buttons)) {
                        s_ms_log_cnt++;
                        igi2_logf("MS", "single port=%u dx=%d dy=%d dz=%d btn=0x%02X",
                                  (unsigned)mp, (int)dx, (int)dy, (int)dz, (unsigned)md.buttons);
                    }
                    if (dx || dy || dz) { s_usb_last_ms = now_ms ? now_ms : 1u; dinput8_add_mouse_delta(dx, dy, dz * 120); }
                }
            } else if (mr == 0 && ml.count == 0 && s_mouse_btn_port[mp] != 0u) {
                /* v83: Safety check so a dropped mouse-up packet can never stick fire down */
                mouseData md;
                memset(&md, 0, sizeof(md));
                if (ioMouseGetData(mp, &md) == 0 && md.update && md.buttons != s_mouse_btn_port[mp]) {
                    s_mouse_btn_port[mp] = md.buttons;
                    any_change = 1;
                }
            }
        }
        if (any_change) {
            u8 comb = s_mouse_btn_port[0] | s_mouse_btn_port[1] | s_mouse_btn_port[2] | s_mouse_btn_port[3];
            if (comb != s_mouse_btn_prev) {
                s_mouse_btn_prev = comb;
                s_usb_last_ms = now_ms ? now_ms : 1u;
                dinput8_set_mouse_button(0, (comb & 1u) != 0u);
                dinput8_set_mouse_button(1, (comb & 2u) != 0u);
                dinput8_set_mouse_button(2, (comb & 4u) != 0u);
            }
        }
    }
}
