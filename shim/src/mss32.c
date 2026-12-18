#include "recomp.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

extern uint32_t guest_virt_alloc(uint32_t size);

static void mss_log(const char *msg) {
    FILE *fp = fopen("/dev_hdd0/game/IGI200000/USRDIR/igi2_boot.log", "a");
    if (fp) { fprintf(fp, "[MSS] %s\n", msg); fclose(fp); }
}

/* Miles Sound System (mss32.dll) status & format constants */
#define MSS_SMP_FREE       1u
#define MSS_SMP_DONE       2u
#define MSS_SMP_PLAYING    4u
#define MSS_SMP_STOPPED    8u

#define MSS_DIG_MONO_8     0u
#define MSS_DIG_MONO_16    1u
#define MSS_DIG_STEREO_8   2u
#define MSS_DIG_STEREO_16  3u

#define MSS_MAX_2D         32
#define MSS_MAX_3D         32
#define MSS_MAX_STREAMS    4
#define MSS_MIX_RATE       48000u

typedef struct {
    int      used;
    uint32_t status;
    uint32_t guest_addr;
    uint32_t byte_len;
    uint32_t rate;
    uint32_t fmt;
    int32_t  loop_count;
    float    vol_l, vol_r;
    double   pos_frames;
    /* 3D fields */
    int      is_3d;
    float    px, py, pz;
    float    min_dist, max_dist;
    float    vol_3d;
    float    occlusion;
} MssVoice;

typedef struct {
    int      used;
    uint32_t status;
    FILE    *fp;
    uint32_t data_offset;
    uint32_t data_size;
    uint32_t rate;
    uint16_t channels;
    uint16_t bits;
    int32_t  loop_count;
    float    vol_l, vol_r;
    uint32_t bytes_read;
} MssStream;

static int       g_mss_started = 0;
static MssVoice  g_v2d[MSS_MAX_2D];
static MssVoice  g_v3d[MSS_MAX_3D];
static MssStream g_streams[MSS_MAX_STREAMS];

/* Handle encoding: 0x1000+i = 2D, 0x2000+i = 3D, 0x3000+i = Stream */
static MssVoice *get_2d(uint32_t h) {
    if (h >= 0x1000u && h < 0x1000u + MSS_MAX_2D) return &g_v2d[h - 0x1000u];
    return NULL;
}

static MssVoice *get_3d(uint32_t h) {
    if (h >= 0x2000u && h < 0x2000u + MSS_MAX_3D) return &g_v3d[h - 0x2000u];
    return NULL;
}

static MssStream *get_stream(uint32_t h) {
    if (h >= 0x3000u && h < 0x3000u + MSS_MAX_STREAMS) return &g_streams[h - 0x3000u];
    return NULL;
}

static void read_guest_cstr(uint32_t va, char *out, size_t max_len) {
    size_t i = 0;
    if (!va || !max_len) { if (max_len) out[0] = 0; return; }
    while (i + 1 < max_len) {
        char c = (char)RD8(va + (uint32_t)i);
        out[i++] = c;
        if (c == '\0') return;
    }
    out[max_len - 1] = '\0';
}

static void map_ps3_path(const char *win_path, char *out, size_t max_len) {
    const char *base = "/dev_hdd0/game/IGI200000/USRDIR/pc/";
    size_t n = (size_t)snprintf(out, max_len, "%s", base);
    for (size_t i = 0; win_path[i] && n + 1 < max_len; i++) {
        char c = (win_path[i] == '\\') ? '/' : win_path[i];
        if (c == '/' && i == 0) continue;
        out[n++] = c;
    }
    out[n] = '\0';
}

static void set_vol_pan(MssVoice *v, int32_t vol, int32_t pan) {
    float g = (vol <= 0) ? 0.0f : (vol >= 127 ? 1.0f : (float)vol / 127.0f);
    float p = (pan <= 0) ? 0.0f : (pan >= 127 ? 1.0f : (float)pan / 127.0f);
    v->vol_l = g * (1.0f - (p > 0.5f ? (p - 0.5f) * 2.0f : 0.0f));
    v->vol_r = g * (1.0f - (p < 0.5f ? (0.5f - p) * 2.0f : 0.0f));
}

static float u32_to_f32(uint32_t u) {
    float f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

/* ---- 48 kHz Stereo Float Software Mixer (called directly by PS3 cellAudio thread) ---- */
void mss32_mix_block(float *out_lr, uint32_t frames) {
    memset(out_lr, 0, frames * 2u * sizeof(float));
    if (!g_mss_started) return;

    for (int pass = 0; pass < 2; pass++) {
        MssVoice *arr = (pass == 0) ? g_v2d : g_v3d;
        int count = (pass == 0) ? MSS_MAX_2D : MSS_MAX_3D;
        for (int i = 0; i < count; i++) {
            MssVoice *v = &arr[i];
            if (!v->used || v->status != MSS_SMP_PLAYING || !v->guest_addr || !v->byte_len)
                continue;

            uint32_t ch = (v->fmt == MSS_DIG_STEREO_8 || v->fmt == MSS_DIG_STEREO_16) ? 2u : 1u;
            uint32_t bps = (v->fmt == MSS_DIG_MONO_16 || v->fmt == MSS_DIG_STEREO_16) ? 2u : 1u;
            uint32_t stride = ch * bps;
            uint32_t total_frames = v->byte_len / stride;
            if (total_frames == 0) { v->status = MSS_SMP_DONE; continue; }

            float gl = v->vol_l, gr = v->vol_r;
            if (v->is_3d) {
                float d = sqrtf(v->px * v->px + v->py * v->py + v->pz * v->pz);
                float att = 1.0f;
                if (d > v->min_dist && v->max_dist > v->min_dist) {
                    att = 1.0f - (d - v->min_dist) / (v->max_dist - v->min_dist);
                    if (att < 0.0f) att = 0.0f;
                }
                float g3 = v->vol_3d * att * (1.0f - v->occlusion * 0.5f);
                gl = gr = g3;
            }

            double step = (double)(v->rate ? v->rate : 22050u) / (double)MSS_MIX_RATE;
            for (uint32_t f = 0; f < frames; f++) {
                uint32_t idx = (uint32_t)v->pos_frames;
                if (idx >= total_frames) {
                    if (v->loop_count == 0 || v->loop_count > 1) {
                        if (v->loop_count > 1) v->loop_count--;
                        v->pos_frames = 0.0;
                        idx = 0;
                    } else {
                        v->status = MSS_SMP_DONE;
                        break;
                    }
                }
                uint32_t a = v->guest_addr + idx * stride;
                float sl, sr;
                if (bps == 2u) {
                    sl = (float)(int16_t)RD16(a) * (1.0f / 32768.0f);
                    sr = (ch == 2u) ? (float)(int16_t)RD16(a + 2u) * (1.0f / 32768.0f) : sl;
                } else {
                    sl = ((float)RD8(a) - 128.0f) * (1.0f / 128.0f);
                    sr = (ch == 2u) ? ((float)RD8(a + 1u) - 128.0f) * (1.0f / 128.0f) : sl;
                }
                out_lr[f * 2u]     += sl * gl;
                out_lr[f * 2u + 1] += sr * gr;
                v->pos_frames += step;
            }
        }
    }

    for (uint32_t i = 0; i < frames * 2u; i++) {
        if (out_lr[i] > 1.0f) out_lr[i] = 1.0f;
        else if (out_lr[i] < -1.0f) out_lr[i] = -1.0f;
    }
}

/* ---- Master Dispatcher for All 46 mss32.dll Imports (Exact stdcall io_esp ABI) ---- */
int mss32_dispatch(const char *name, uint32_t *io_esp, uint32_t *out_eax) {
    if (!name || !io_esp) return 0;
    uint32_t esp = *io_esp;
    uint32_t a[6] = {
        RD32(esp +  4u), RD32(esp +  8u), RD32(esp + 12u),
        RD32(esp + 16u), RD32(esp + 20u), RD32(esp + 24u)
    };
    const char *at = strrchr(name, '@');
    uint32_t arg_bytes = at ? (uint32_t)atoi(at + 1) : 0u;
    uint32_t r = 0;

    if (!strcmp(name, "_AIL_startup@0")) {
        memset(g_v2d, 0, sizeof(g_v2d));
        memset(g_v3d, 0, sizeof(g_v3d));
        memset(g_streams, 0, sizeof(g_streams));
        g_mss_started = 1;
        r = 1;
    } else if (!strcmp(name, "_AIL_shutdown@0")) {
        for (int i = 0; i < MSS_MAX_STREAMS; i++) {
            if (g_streams[i].fp) fclose(g_streams[i].fp);
        }
        g_mss_started = 0;
    } else if (!strcmp(name, "_AIL_set_redist_directory@4")) {
        r = a[0];
    } else if (!strcmp(name, "_AIL_open_digital_driver@16")) {
        r = 0xD1600001u;
    } else if (!strcmp(name, "_AIL_allocate_sample_handle@4")) {
        for (int i = 0; i < MSS_MAX_2D; i++) {
            if (!g_v2d[i].used) {
                memset(&g_v2d[i], 0, sizeof(MssVoice));
                g_v2d[i].used = 1;
                g_v2d[i].status = MSS_SMP_FREE;
                g_v2d[i].rate = 22050u;
                g_v2d[i].fmt = MSS_DIG_MONO_16;
                g_v2d[i].vol_l = g_v2d[i].vol_r = 1.0f;
                r = 0x1000u + (uint32_t)i;
                break;
            }
        }
    } else if (!strcmp(name, "_AIL_release_sample_handle@4")) {
        MssVoice *v = get_2d(a[0]);
        if (v) v->used = 0;
    } else if (!strcmp(name, "_AIL_init_sample@4")) {
        MssVoice *v = get_2d(a[0]);
        if (v) { v->status = MSS_SMP_DONE; v->pos_frames = 0.0; v->loop_count = 1; }
    } else if (!strcmp(name, "_AIL_set_sample_address@12")) {
        MssVoice *v = get_2d(a[0]);
        if (v) { v->guest_addr = a[1]; v->byte_len = a[2]; v->pos_frames = 0.0; }
    } else if (!strcmp(name, "_AIL_set_sample_type@12")) {
        MssVoice *v = get_2d(a[0]);
        if (v) v->fmt = a[1];
    } else if (!strcmp(name, "_AIL_set_sample_playback_rate@8")) {
        MssVoice *v = get_2d(a[0]);
        if (v && a[1]) v->rate = a[1];
    } else if (!strcmp(name, "_AIL_set_sample_volume_pan@12")) {
        MssVoice *v = get_2d(a[0]);
        if (v) set_vol_pan(v, (int32_t)a[1], (int32_t)a[2]);
    } else if (!strcmp(name, "_AIL_set_sample_loop_count@8")) {
        MssVoice *v = get_2d(a[0]);
        if (v) v->loop_count = (int32_t)a[1];
    } else if (!strcmp(name, "_AIL_set_sample_ms_position@8")) {
        MssVoice *v = get_2d(a[0]);
        if (v) v->pos_frames = ((double)a[1] * (double)v->rate) / 1000.0;
    } else if (!strcmp(name, "_AIL_sample_ms_position@12")) {
        MssVoice *v = get_2d(a[0]);
        if (v) {
            uint32_t total_ms = (v->rate) ? (uint32_t)(((uint64_t)v->byte_len * 500u) / v->rate) : 0u;
            uint32_t cur_ms   = (v->rate) ? (uint32_t)((v->pos_frames * 1000.0) / (double)v->rate) : 0u;
            if (a[1]) WR32(a[1], total_ms);
            if (a[2]) WR32(a[2], cur_ms);
        }
    } else if (!strcmp(name, "_AIL_resume_sample@4")) {
        MssVoice *v = get_2d(a[0]);
        if (v) v->status = MSS_SMP_PLAYING;
    } else if (!strcmp(name, "_AIL_stop_sample@4")) {
        MssVoice *v = get_2d(a[0]);
        if (v) v->status = MSS_SMP_STOPPED;
    } else if (!strcmp(name, "_AIL_sample_status@4")) {
        MssVoice *v = get_2d(a[0]);
        r = v ? v->status : MSS_SMP_DONE;
    } else if (!strcmp(name, "_AIL_set_named_sample_file@20")) {
        MssVoice *v = get_2d(a[0]);
        if (v) { v->guest_addr = a[2]; v->byte_len = a[3]; v->pos_frames = 0.0; r = 1; }
    } else if (!strcmp(name, "_AIL_enumerate_3D_providers@12")) {
        static uint32_t s_prov_name0 = 0;
        static uint32_t s_prov_name1 = 0;
        if (!s_prov_name0) {
            const char *p0 = "Miles Fast 2D Positional Audio";
            const char *p1 = "DirectSound3D Software Emulation";
            s_prov_name0 = guest_virt_alloc(64u);
            s_prov_name1 = guest_virt_alloc(64u);
            if (s_prov_name0) {
                for (size_t i = 0; p0[i]; i++) WR8(s_prov_name0 + (uint32_t)i, (uint8_t)p0[i]);
                WR8(s_prov_name0 + (uint32_t)strlen(p0), 0u);
            }
            if (s_prov_name1) {
                for (size_t i = 0; p1[i]; i++) WR8(s_prov_name1 + (uint32_t)i, (uint8_t)p1[i]);
                WR8(s_prov_name1 + (uint32_t)strlen(p1), 0u);
            }
            mss_log("enumerate_3D_providers -> Miles Fast 2D Positional Audio");
        }
        uint32_t idx = a[0] ? RD32(a[0]) : 2u;
        if (idx == 0u) {
            if (a[0]) WR32(a[0], 1u);
            if (a[1]) WR32(a[1], 0x3D000001u);
            if (a[2]) WR32(a[2], s_prov_name0);
            r = 1;
        } else if (idx == 1u) {
            if (a[0]) WR32(a[0], 2u);
            if (a[1]) WR32(a[1], 0x3D000002u);
            if (a[2]) WR32(a[2], s_prov_name1);
            r = 1;
        } else {
            r = 0;
        }
    } else if (!strcmp(name, "_AIL_open_3D_provider@4")) {
        mss_log("open_3D_provider -> M3D_NOERR (0)");
        r = 0;
    } else if (!strcmp(name, "_AIL_close_3D_provider@4")) {
        r = 0;
    } else if (!strcmp(name, "_AIL_3D_speaker_type@4")) {
        r = 2;
    } else if (!strcmp(name, "_AIL_set_3D_speaker_type@8")) {
        r = 0;
    } else if (!strcmp(name, "_AIL_allocate_3D_sample_handle@4")) {
        for (int i = 0; i < MSS_MAX_3D; i++) {
            if (!g_v3d[i].used) {
                memset(&g_v3d[i], 0, sizeof(MssVoice));
                g_v3d[i].used = 1;
                g_v3d[i].is_3d = 1;
                g_v3d[i].status = MSS_SMP_FREE;
                g_v3d[i].rate = 22050u;
                g_v3d[i].fmt = MSS_DIG_MONO_16;
                g_v3d[i].min_dist = 2.0f;
                g_v3d[i].max_dist = 100.0f;
                g_v3d[i].vol_3d = 1.0f;
                r = 0x2000u + (uint32_t)i;
                break;
            }
        }
    } else if (!strcmp(name, "_AIL_release_3D_sample_handle@4")) {
        MssVoice *v = get_3d(a[0]);
        if (v) v->used = 0;
    } else if (!strcmp(name, "_AIL_set_3D_sample_info@8")) {
        MssVoice *v = get_3d(a[0]);
        if (v && a[1]) {
            v->guest_addr = RD32(a[1] + 4u);
            v->byte_len   = RD32(a[1] + 8u);
            v->rate       = RD32(a[1] + 12u);
            uint32_t bits = RD32(a[1] + 16u);
            uint32_t ch   = RD32(a[1] + 20u);
            v->fmt = (ch >= 2u) ? ((bits == 16u) ? MSS_DIG_STEREO_16 : MSS_DIG_STEREO_8)
                                : ((bits == 16u) ? MSS_DIG_MONO_16 : MSS_DIG_MONO_8);
            v->pos_frames = 0.0;
            r = 1;
        }
    } else if (!strcmp(name, "_AIL_set_3D_position@16")) {
        MssVoice *v = get_3d(a[0]);
        if (v) { v->px = u32_to_f32(a[1]); v->py = u32_to_f32(a[2]); v->pz = u32_to_f32(a[3]); }
    } else if (!strcmp(name, "_AIL_set_3D_velocity@20")) {
        r = 0;
    } else if (!strcmp(name, "_AIL_set_3D_sample_distances@12")) {
        MssVoice *v = get_3d(a[0]);
        if (v) { v->max_dist = u32_to_f32(a[1]); v->min_dist = u32_to_f32(a[2]); }
    } else if (!strcmp(name, "_AIL_set_3D_sample_volume@8")) {
        MssVoice *v = get_3d(a[0]);
        if (v) v->vol_3d = (a[1] >= 127u) ? 1.0f : ((float)a[1] / 127.0f);
    } else if (!strcmp(name, "_AIL_set_3D_sample_playback_rate@8")) {
        MssVoice *v = get_3d(a[0]);
        if (v && a[1]) v->rate = a[1];
    } else if (!strcmp(name, "_AIL_set_3D_sample_loop_count@8")) {
        MssVoice *v = get_3d(a[0]);
        if (v) v->loop_count = (int32_t)a[1];
    } else if (!strcmp(name, "_AIL_set_3D_sample_occlusion@8")) {
        MssVoice *v = get_3d(a[0]);
        if (v) v->occlusion = u32_to_f32(a[1]);
    } else if (!strcmp(name, "_AIL_set_3D_sample_offset@8")) {
        MssVoice *v = get_3d(a[0]);
        if (v) v->pos_frames = (double)a[1];
    } else if (!strcmp(name, "_AIL_3D_sample_offset@4")) {
        MssVoice *v = get_3d(a[0]);
        r = v ? (uint32_t)v->pos_frames : 0u;
    } else if (!strcmp(name, "_AIL_resume_3D_sample@4")) {
        MssVoice *v = get_3d(a[0]);
        if (v) v->status = MSS_SMP_PLAYING;
    } else if (!strcmp(name, "_AIL_stop_3D_sample@4") || !strcmp(name, "_AIL_end_3D_sample@4")) {
        MssVoice *v = get_3d(a[0]);
        if (v) v->status = MSS_SMP_DONE;
    } else if (!strcmp(name, "_AIL_3D_sample_status@4")) {
        MssVoice *v = get_3d(a[0]);
        r = v ? v->status : MSS_SMP_DONE;
    } else if (!strcmp(name, "_AIL_open_stream@12")) {
        char wpath[256], ppath[512];
        read_guest_cstr(a[1], wpath, sizeof(wpath));
        map_ps3_path(wpath, ppath, sizeof(ppath));
        for (int i = 0; i < MSS_MAX_STREAMS; i++) {
            if (!g_streams[i].used) {
                memset(&g_streams[i], 0, sizeof(MssStream));
                g_streams[i].used = 1;
                g_streams[i].status = MSS_SMP_STOPPED;
                g_streams[i].vol_l = g_streams[i].vol_r = 1.0f;
                g_streams[i].fp = fopen(ppath, "rb");
                r = 0x3000u + (uint32_t)i;
                break;
            }
        }
    } else if (!strcmp(name, "_AIL_close_stream@4")) {
        MssStream *s = get_stream(a[0]);
        if (s) { if (s->fp) fclose(s->fp); s->fp = NULL; s->used = 0; }
    } else if (!strcmp(name, "_AIL_start_stream@4")) {
        MssStream *s = get_stream(a[0]);
        if (s) s->status = MSS_SMP_PLAYING;
    } else if (!strcmp(name, "_AIL_pause_stream@8")) {
        MssStream *s = get_stream(a[0]);
        if (s) s->status = a[1] ? MSS_SMP_STOPPED : MSS_SMP_PLAYING;
    } else if (!strcmp(name, "_AIL_set_stream_loop_count@8")) {
        MssStream *s = get_stream(a[0]);
        if (s) s->loop_count = (int32_t)a[1];
    } else if (!strcmp(name, "_AIL_set_stream_volume_pan@12")) {
        MssStream *s = get_stream(a[0]);
        if (s) {
            float g = (a[1] >= 127u) ? 1.0f : ((float)a[1] / 127.0f);
            s->vol_l = s->vol_r = g;
        }
    } else if (!strcmp(name, "_AIL_stream_status@4")) {
        MssStream *s = get_stream(a[0]);
        r = s ? s->status : MSS_SMP_DONE;
    } else {
        return 0;
    }

    if (out_eax) *out_eax = r;
    *io_esp += 4u + arg_bytes;
    return 1;
}
