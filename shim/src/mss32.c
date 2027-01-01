#include "recomp.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <ctype.h>

#if defined(__has_include)
#  if __has_include("minimp3.h")
#    define IGI2_HAS_MINIMP3 1
#    define MINIMP3_ONLY_MP3
#    define MINIMP3_NO_SIMD
#    define MINIMP3_IMPLEMENTATION
#    pragma GCC diagnostic push
#    pragma GCC diagnostic ignored "-Wunused-function"
#    pragma GCC diagnostic ignored "-Wsign-compare"
#    pragma GCC diagnostic ignored "-Wunused-parameter"
#    pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#    include "minimp3.h"
#    pragma GCC diagnostic pop
#  endif
#endif

#ifdef IGI2_HAS_MINIMP3
#define MSS_MP3_INBUF 8192u
typedef struct {
    mp3dec_t dec;
    uint8_t  in_buf[MSS_MP3_INBUF];
    uint32_t in_valid;
    uint32_t src_pos;
    uint32_t src_start;
    uint32_t src_len;
    int16_t  pcm[MINIMP3_MAX_SAMPLES_PER_FRAME];
    uint32_t pcm_frames;
    uint32_t pcm_ch;
    uint32_t pcm_hz;
    double   pcm_pos;
    int      eof;
} MssMp3State;
#else
typedef struct { int dummy; } MssMp3State;
#endif

extern uint32_t guest_virt_alloc(uint32_t size);
extern void     guest_mem_pin_range(uint32_t va, uint32_t len);
extern void     guest_mem_unpin_range(uint32_t va, uint32_t len);
extern uint8_t  guest_mem_audio_rd8(uint32_t addr);
extern uint16_t guest_mem_audio_rd16(uint32_t addr);
extern void     igi2_logf(const char *tag, const char *fmt, ...);

static void mss_log(const char *msg) {
    igi2_logf("MSS", "%s", msg ? msg : "");
}

/* v73: Cell LV2 mutex (eliminates PPU SMT spinlock starvation between main & audio threads) */
#ifdef __lv2ppu__
#include <sys/mutex.h>
static sys_mutex_t g_mss_mtx = 0;
static sys_mutex_t g_mss_io_mtx = 0;
static volatile int g_mss_mtx_ready = 0;
static volatile int g_mss_mtx_init_lock = 0;
static void mss_mtx_init(void) {
    while (__sync_lock_test_and_set(&g_mss_mtx_init_lock, 1)) {}
    if (!g_mss_mtx_ready) {
        sys_mutex_attr_t attr;
        sysMutexAttrInitialize(attr);
        attr.attr_protocol = SYS_MUTEX_PROTOCOL_FIFO;
        attr.attr_recursive = SYS_MUTEX_ATTR_NOT_RECURSIVE;
        if (sysMutexCreate(&g_mss_mtx, &attr) == 0) {
            (void)sysMutexCreate(&g_mss_io_mtx, &attr);
            __sync_synchronize();
            g_mss_mtx_ready = 1;
        }
    }
    __sync_lock_release(&g_mss_mtx_init_lock);
}
static inline void mss_lock(void) {
    if (!g_mss_mtx_ready) mss_mtx_init();
    if (g_mss_mtx_ready) sysMutexLock(g_mss_mtx, 0);
}
static inline void mss_unlock(void) {
    if (g_mss_mtx_ready) sysMutexUnlock(g_mss_mtx);
}
static inline void mss_io_lock(void) {
    if (!g_mss_mtx_ready) mss_mtx_init();
    if (g_mss_mtx_ready && g_mss_io_mtx) sysMutexLock(g_mss_io_mtx, 0);
}
static inline void mss_io_unlock(void) {
    if (g_mss_mtx_ready && g_mss_io_mtx) sysMutexUnlock(g_mss_io_mtx);
}
#else
static volatile int g_mss_spin = 0;
static volatile int g_mss_io_spin = 0;
static inline void mss_lock(void) {
    while (__sync_lock_test_and_set(&g_mss_spin, 1)) {}
}
static inline void mss_unlock(void) {
    __sync_lock_release(&g_mss_spin);
}
static inline void mss_io_lock(void) {
    while (__sync_lock_test_and_set(&g_mss_io_spin, 1)) {}
}
static inline void mss_io_unlock(void) {
    __sync_lock_release(&g_mss_io_spin);
}
#endif
static inline void mss_safe_fclose_locked(FILE **p_fp) {
    FILE *old = *p_fp;
    if (!old) return;
    *p_fp = NULL;
    mss_unlock();
    mss_io_lock();
    fclose(old);
    mss_io_unlock();
    mss_lock();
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
    volatile uint32_t status;
    uint32_t guest_addr;
    uint32_t byte_len;
    uint32_t pinned_addr;    /* guest RAM range currently pinned for audio thread */
    uint32_t pinned_len;
    int16_t *host_pcm;       /* optional decoded PCM buffer (e.g. IMA ADPCM) */
    uint32_t host_frames;    /* number of frames in host_pcm */
    uint32_t host_channels;  /* 1 or 2 */
    MssMp3State *mp3_st;     /* optional streaming MP3 decoder (~20KB) */
    FILE    *disk_fp;        /* optional disk MP3 file when guest RAM has stub */
    uint32_t rate;
    uint32_t fmt;
    int      signed_pcm;     /* 1 if signed PCM (DIG_PCM_SIGN or 16-bit), 0 if unsigned 8-bit */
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
    volatile uint32_t status;
    FILE    *fp;
    uint32_t data_offset;
    uint32_t data_size;
    uint32_t rate;
    uint16_t channels;
    uint16_t bits;
    uint16_t audio_fmt;
    int32_t  loop_count;
    float    vol_l, vol_r;
    double   pos_frames;
    /* Small PCM cache for smooth 48kHz resampling from FILE* */
    uint8_t  buf[4096];
    uint32_t buf_file_off;
    uint32_t buf_valid;
    MssMp3State *mp3_st;
} MssStream;

static volatile int g_mss_started = 0;
static MssVoice  g_v2d[MSS_MAX_2D];
static MssVoice  g_v3d[MSS_MAX_3D];
static MssStream g_streams[MSS_MAX_STREAMS];
static uint32_t  g_diag_plays = 0u;
static uint32_t  g_diag_mus = 0u;
static uint32_t  g_diag_streams = 0u;
static uint32_t  g_diag_unsup = 0u;
static uint32_t  g_diag_cfg = 0u;
#ifdef IGI2_HAS_MINIMP3
static uint32_t  g_diag_mp3_dec = 0u;
#endif

/* IMA ADPCM standard tables */
static const int8_t g_ima_idx_tbl[16] = {
    -1, -1, -1, -1, 2, 4, 6, 8,
    -1, -1, -1, -1, 2, 4, 6, 8
};

static const int16_t g_ima_step_tbl[89] = {
        7,     8,     9,    10,    11,    12,    13,    14,    16,    17,
       19,    21,    23,    25,    28,    31,    34,    37,    41,    45,
       50,    55,    60,    66,    73,    80,    88,    97,   107,   118,
      130,   143,   157,   173,   190,   209,   230,   253,   279,   307,
      337,   371,   408,   449,   494,   544,   598,   658,   724,   796,
      876,   963,  1060,  1166,  1282,  1411,  1552,  1707,  1878,  2066,
     2272,  2499,  2749,  3024,  3327,  3660,  4026,  4428,  4871,  5358,
     5894,  6484,  7132,  7845,  8630,  9493, 10442, 11487, 12635, 13899,
    15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767
};

static int16_t ima_decode_nibble(uint8_t nib, int32_t *pred, int32_t *step_idx) {
    int32_t step = g_ima_step_tbl[*step_idx];
    int32_t diff = step >> 3;
    if (nib & 1u) diff += step >> 2;
    if (nib & 2u) diff += step >> 1;
    if (nib & 4u) diff += step;
    if (nib & 8u) *pred -= diff;
    else          *pred += diff;
    if (*pred > 32767) *pred = 32767;
    else if (*pred < -32768) *pred = -32768;
    *step_idx += g_ima_idx_tbl[nib & 15u];
    if (*step_idx < 0) *step_idx = 0;
    else if (*step_idx > 88) *step_idx = 88;
    return (int16_t)(*pred);
}

static void voice_free_host_pcm(MssVoice *v) {
    if (!v) return;
    if (v->host_pcm) {
        free(v->host_pcm);
        v->host_pcm = NULL;
        v->host_frames = 0u;
        v->host_channels = 0u;
    }
    if (v->mp3_st) {
        free(v->mp3_st);
        v->mp3_st = NULL;
    }
    if (v->disk_fp) {
        mss_safe_fclose_locked(&v->disk_fp);
    }
}

static void stream_free_mp3(MssStream *s) {
    if (s && s->mp3_st) {
        free(s->mp3_st);
        s->mp3_st = NULL;
    }
}

static int suffix_is_mp3(const char *s) {
    if (!s) return 0;
    size_t n = strlen(s);
    if (n < 4u) return 0;
    return (tolower((unsigned char)s[n - 4u]) == '.' &&
            tolower((unsigned char)s[n - 3u]) == 'm' &&
            tolower((unsigned char)s[n - 2u]) == 'p' &&
            s[n - 1u] == '3');
}

/* Validate an MPEG-1/2/2.5 Layer III frame header and return its exact frame size in bytes (0 if invalid) */
static uint32_t mp3_header_frame_bytes(uint8_t b0, uint8_t b1, uint8_t b2) {
    if (b0 != 0xFFu || (b1 & 0xE0u) != 0xE0u) return 0u;
    uint32_t ver   = (b1 >> 3) & 3u; /* 0=2.5, 1=reserved, 2=2, 3=1 */
    uint32_t layer = (b1 >> 1) & 3u; /* 1=Layer III */
    if (ver == 1u || layer != 1u) return 0u;
    uint32_t br_i  = (b2 >> 4) & 0xFu;
    uint32_t sr_i  = (b2 >> 2) & 3u;
    uint32_t pad   = (b2 >> 1) & 1u;
    if (br_i == 0u || br_i == 15u || sr_i == 3u) return 0u;

    static const uint16_t br_v1[16] = {
        0, 32, 40, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 0
    };
    static const uint16_t br_v2[16] = {
        0, 8, 16, 24, 32, 40, 48, 56, 64, 80, 96, 112, 128, 144, 160, 0
    };
    static const uint16_t sr_v1[3]  = { 44100, 48000, 32000 };
    static const uint16_t sr_v2[3]  = { 22050, 24000, 16000 };
    static const uint16_t sr_v25[3] = { 11025, 12000, 8000  };

    uint32_t kbps = (ver == 3u) ? (uint32_t)br_v1[br_i] : (uint32_t)br_v2[br_i];
    uint32_t hz   = (ver == 3u) ? (uint32_t)sr_v1[sr_i]
                  : (ver == 2u) ? (uint32_t)sr_v2[sr_i]
                                : (uint32_t)sr_v25[sr_i];
    uint32_t coeff = (ver == 3u) ? 144000u : 72000u;
    return (coeff * kbps) / hz + pad;
}

/* Scan past leading zero padding (up to 16 KB, e.g. menu_music.mp3 has 1044 zero bytes)
 * and locate either an ID3v2 tag or 2 consecutive valid MPEG Layer III frames
 * (prevents false-positive MP3 detection on raw 16-bit PCM buffers!). */
static uint32_t find_mp3_start_guest(uint32_t base, uint32_t len, int *out_found) {
    if (out_found) *out_found = 0;
    if (!base || len < 4u) return 0u;
    uint32_t max_zero = (len < 16384u) ? len : 16384u;
    uint32_t nz = 0u;
    while (nz < max_zero && RD8(base + nz) == 0u) nz++;
    if (nz + 4u > len) return 0u;

    /* Check ID3v2 header at first non-zero byte */
    if (nz + 10u <= len &&
        RD8(base + nz) == 'I' && RD8(base + nz + 1u) == 'D' && RD8(base + nz + 2u) == '3') {
        uint32_t sz = ((uint32_t)(RD8(base + nz + 6u) & 0x7Fu) << 21) |
                      ((uint32_t)(RD8(base + nz + 7u) & 0x7Fu) << 14) |
                      ((uint32_t)(RD8(base + nz + 8u) & 0x7Fu) << 7)  |
                      ((uint32_t)(RD8(base + nz + 9u) & 0x7Fu));
        uint32_t skip = nz + 10u + sz;
        if (out_found) *out_found = 1;
        return (skip < len) ? skip : nz;
    }

    /* Scan up to 4096 bytes from first non-zero byte for 2 consecutive valid MPEG Layer III frames */
    uint32_t scan_end = nz + 4096u;
    if (scan_end + 4u > len) scan_end = len - 4u;
    for (uint32_t i = nz; i <= scan_end; i++) {
        uint8_t b0 = RD8(base + i);
        if (b0 != 0xFFu) continue;
        uint8_t b1 = RD8(base + i + 1u);
        uint8_t b2 = RD8(base + i + 2u);
        uint32_t fsz = mp3_header_frame_bytes(b0, b1, b2);
        if (fsz < 24u || fsz > 2880u) continue;
        if (i + fsz + 3u <= len) {
            uint8_t n0 = RD8(base + i + fsz);
            uint8_t n1 = RD8(base + i + fsz + 1u);
            uint8_t n2 = RD8(base + i + fsz + 2u);
            if ((n1 & 0xFEu) == (b1 & 0xFEu) && mp3_header_frame_bytes(n0, n1, n2) >= 24u) {
                if (out_found) *out_found = 1;
                return i;
            }
        }
    }
    return nz;
}

#ifdef IGI2_HAS_MINIMP3
static uint32_t mp3_id3v2_skip_guest(uint32_t base, uint32_t len) {
    if (!base || len < 10u) return 0u;
    if (RD8(base) == 'I' && RD8(base + 1u) == 'D' && RD8(base + 2u) == '3') {
        uint32_t sz = ((uint32_t)(RD8(base + 6u) & 0x7Fu) << 21) |
                      ((uint32_t)(RD8(base + 7u) & 0x7Fu) << 14) |
                      ((uint32_t)(RD8(base + 8u) & 0x7Fu) << 7)  |
                      ((uint32_t)(RD8(base + 9u) & 0x7Fu));
        uint32_t skip = 10u + sz;
        return (skip < len) ? skip : 0u;
    }
    return 0u;
}

static uint32_t mp3_id3v2_skip_file(FILE *fp, uint32_t file_base, uint32_t len) {
    if (!fp || len < 10u) return 0u;
    uint32_t nz = 0u;
    uint32_t max_zero = (len < 16384u) ? len : 16384u;
    uint8_t zbuf[512];
    fseek(fp, (long)file_base, SEEK_SET);
    while (nz < max_zero) {
        uint32_t chunk = max_zero - nz;
        if (chunk > (uint32_t)sizeof(zbuf)) chunk = (uint32_t)sizeof(zbuf);
        size_t got = fread(zbuf, 1, chunk, fp);
        if (got == 0u) break;
        size_t k = 0u;
        while (k < got && zbuf[k] == 0u) k++;
        nz += (uint32_t)k;
        if (k < got) break;
    }
    if (nz + 10u > len) return 0u;
    uint8_t hdr[10];
    fseek(fp, (long)(file_base + nz), SEEK_SET);
    if (fread(hdr, 1, 10, fp) != 10) return nz;
    if (hdr[0] == 'I' && hdr[1] == 'D' && hdr[2] == '3') {
        uint32_t sz = ((uint32_t)(hdr[6] & 0x7Fu) << 21) |
                      ((uint32_t)(hdr[7] & 0x7Fu) << 14) |
                      ((uint32_t)(hdr[8] & 0x7Fu) << 7)  |
                      ((uint32_t)(hdr[9] & 0x7Fu));
        uint32_t skip = nz + 10u + sz;
        return (skip < len) ? skip : nz;
    }
    return nz;
}

static MssMp3State *mp3_state_create(uint32_t start_off, uint32_t total_len) {
    MssMp3State *st = (MssMp3State *)calloc(1u, sizeof(MssMp3State));
    if (!st) return NULL;
    mp3dec_init(&st->dec);
    st->src_start = start_off;
    st->src_pos   = start_off;
    st->src_len   = total_len;
    st->pcm_hz    = 44100u;
    st->pcm_ch    = 2u;
    return st;
}

static void mp3_state_rewind(MssMp3State *st) {
    if (!st) return;
    mp3dec_init(&st->dec);
    st->in_valid   = 0u;
    st->src_pos    = st->src_start;
    st->pcm_frames = 0u;
    st->pcm_pos    = 0.0;
    st->eof        = 0;
}

static int mp3_decode_next_frame(MssMp3State *st, FILE *fp, uint32_t file_base, uint32_t guest_va) {
    if (!st || st->eof) return 0;
    for (int tries = 0; tries < 16; tries++) {
        if (st->in_valid < (MSS_MP3_INBUF / 2u) && st->src_pos < st->src_len) {
            uint32_t want = MSS_MP3_INBUF - st->in_valid;
            uint32_t rem  = st->src_len - st->src_pos;
            if (want > rem) want = rem;
            uint32_t got = 0u;
            if (fp) {
                long seek_pos = (long)(file_base + st->src_pos);
                uint8_t io_tmp[MSS_MP3_INBUF];
                if (want > sizeof(io_tmp)) want = (uint32_t)sizeof(io_tmp);
                mss_unlock();
                mss_io_lock();
                fseek(fp, seek_pos, SEEK_SET);
                got = (uint32_t)fread(io_tmp, 1, want, fp);
                mss_io_unlock();
                mss_lock();
                if (got > 0u && st->in_valid + got <= MSS_MP3_INBUF) {
                    memcpy(st->in_buf + st->in_valid, io_tmp, got);
                } else {
                    got = 0u;
                }
            } else if (guest_va) {
                for (uint32_t k = 0u; k < want; k++) {
                    st->in_buf[st->in_valid + k] = guest_mem_audio_rd8(guest_va + st->src_pos + k);
                }
                got = want;
            }
            st->src_pos  += got;
            st->in_valid += got;
        }
        if (st->in_valid == 0u) {
            st->eof = 1;
            return 0;
        }
        mp3dec_frame_info_t info;
        memset(&info, 0, sizeof(info));
        int samples = mp3dec_decode_frame(&st->dec, st->in_buf, (int)st->in_valid, st->pcm, &info);
        if (info.frame_bytes > 0) {
            uint32_t used = (uint32_t)info.frame_bytes;
            if (used > st->in_valid) used = st->in_valid;
            uint32_t left = st->in_valid - used;
            if (left > 0u) memmove(st->in_buf, st->in_buf + used, left);
            st->in_valid = left;
        }
        if (samples > 0) {
            st->pcm_frames = (uint32_t)samples;
            st->pcm_ch     = (info.channels >= 2) ? 2u : 1u;
            st->pcm_hz     = (info.hz > 0) ? (uint32_t)info.hz : 44100u;
            st->pcm_pos    = 0.0;
            if (g_diag_mp3_dec < 10u) {
                g_diag_mp3_dec++;
                int peak = 0;
                uint32_t ntot = (uint32_t)samples * st->pcm_ch;
                for (uint32_t k = 0u; k < ntot; k++) {
                    int s = (int)st->pcm[k];
                    if (s < 0) s = -s;
                    if (s > peak) peak = s;
                }
                igi2_logf("MSS", "MP3_DEC_OK #%u va=0x%08X hz=%u ch=%u samples=%d fbytes=%d peak=%d",
                          (unsigned)g_diag_mp3_dec, (unsigned)guest_va,
                          (unsigned)st->pcm_hz, (unsigned)st->pcm_ch,
                          samples, info.frame_bytes, peak);
            }
            return 1;
        }
        if (info.frame_bytes == 0) {
            if (st->src_pos >= st->src_len) {
                st->eof = 1;
                return 0;
            }
            if (st->in_valid >= MSS_MP3_INBUF) {
                uint32_t drop = 512u;
                memmove(st->in_buf, st->in_buf + drop, st->in_valid - drop);
                st->in_valid -= drop;
            }
        }
    }
    return 0;
}

static float mp3_mix_frames(MssMp3State *st, FILE *fp, uint32_t file_base, uint32_t guest_va,
                            int32_t *loop_count, volatile uint32_t *status,
                            double *out_pos_frames, uint32_t *out_rate,
                            float gl, float gr, float *out_lr, uint32_t frames) {
    float vpeak = 0.0f;
    for (uint32_t f = 0; f < frames; f++) {
        while (st->pcm_frames == 0u || (uint32_t)st->pcm_pos >= st->pcm_frames) {
            double overflow = (st->pcm_frames > 0u) ? (st->pcm_pos - (double)st->pcm_frames) : 0.0;
            if (!mp3_decode_next_frame(st, fp, file_base, guest_va)) {
                if (*loop_count == 0 || *loop_count > 1) {
                    if (*loop_count > 1) (*loop_count)--;
                    mp3_state_rewind(st);
                    if (out_pos_frames) *out_pos_frames = 0.0;
                    if (!mp3_decode_next_frame(st, fp, file_base, guest_va)) {
                        *status = MSS_SMP_DONE;
                        return vpeak;
                    }
                    overflow = 0.0;
                } else {
                    *status = MSS_SMP_DONE;
                    return vpeak;
                }
            }
            if (overflow > 0.0 && overflow < (double)st->pcm_frames) {
                st->pcm_pos = overflow;
            }
            if (out_rate && st->pcm_hz) *out_rate = st->pcm_hz;
        }
        uint32_t idx  = (uint32_t)st->pcm_pos;
        uint32_t idx1 = (idx + 1u < st->pcm_frames) ? (idx + 1u) : idx;
        float frac    = (float)(st->pcm_pos - (double)idx);
        float l0, r0, l1, r1;
        if (st->pcm_ch >= 2u) {
            l0 = (float)st->pcm[idx  * 2u]      * (1.0f / 32768.0f);
            r0 = (float)st->pcm[idx  * 2u + 1u] * (1.0f / 32768.0f);
            l1 = (float)st->pcm[idx1 * 2u]      * (1.0f / 32768.0f);
            r1 = (float)st->pcm[idx1 * 2u + 1u] * (1.0f / 32768.0f);
        } else {
            l0 = r0 = (float)st->pcm[idx]  * (1.0f / 32768.0f);
            l1 = r1 = (float)st->pcm[idx1] * (1.0f / 32768.0f);
        }
        float sl = l0 + (l1 - l0) * frac;
        float sr = r0 + (r1 - r0) * frac;
        float ol = sl * gl, or_ = sr * gr;
        out_lr[f * 2u]     += ol;
        out_lr[f * 2u + 1] += or_;
        float al = (ol < 0.0f) ? -ol : ol;
        float ar = (or_ < 0.0f) ? -or_ : or_;
        if (al > vpeak) vpeak = al;
        if (ar > vpeak) vpeak = ar;
        double step = (double)(st->pcm_hz ? st->pcm_hz : 44100u) / (double)MSS_MIX_RATE;
        st->pcm_pos += step;
        if (out_pos_frames) *out_pos_frames += step;
    }
    return vpeak;
}
#endif

/* Main-thread only: detach any pinned guest RAM range from a voice */
static void voice_unpin_locked(MssVoice *v, uint32_t *out_va, uint32_t *out_len) {
    *out_va = 0u;
    *out_len = 0u;
    if (v && v->pinned_len > 0u) {
        *out_va  = v->pinned_addr;
        *out_len = v->pinned_len;
        v->pinned_addr = 0u;
        v->pinned_len  = 0u;
    }
}

/* Decode guest-RAM IMA ADPCM (WAVE format 0x11) into a clean host int16_t buffer */
static int decode_guest_ima_adpcm(MssVoice *v, uint32_t data_va, uint32_t data_len,
                                  uint16_t channels, uint16_t block_align) {
    if (!v || !data_va || data_len < 4u || (channels != 1u && channels != 2u)) return 0;
    if (block_align < (uint16_t)(channels * 4u)) block_align = (uint16_t)data_len;

    uint32_t blocks = (data_len + block_align - 1u) / block_align;
    uint32_t max_frames = blocks * (1u + (uint32_t)(block_align - channels * 4u) * 2u / channels) + 16u;
    if (max_frames > 2u * 1024u * 1024u) return 0; /* v69: 8MB safety cap */

    int16_t *out = (int16_t *)malloc((size_t)max_frames * channels * sizeof(int16_t));
    if (!out) return 0;

    uint32_t out_f = 0u;
    uint32_t pos = 0u;
    while (pos + (uint32_t)(channels * 4u) <= data_len) {
        uint32_t blk_end = pos + block_align;
        if (blk_end > data_len) blk_end = data_len;

        int32_t pred[2] = { 0, 0 };
        int32_t sidx[2] = { 0, 0 };
        for (uint16_t c = 0; c < channels; c++) {
            pred[c] = (int16_t)RD16(data_va + pos);
            sidx[c] = (int32_t)RD8(data_va + pos + 2u);
            if (sidx[c] > 88) sidx[c] = 88;
            pos += 4u;
            if (out_f < max_frames) out[out_f * channels + c] = (int16_t)pred[c];
        }
        if (out_f < max_frames) out_f++;

        if (channels == 1u) {
            while (pos < blk_end && out_f + 2u <= max_frames) {
                uint8_t b = RD8(data_va + pos++);
                out[out_f++] = ima_decode_nibble(b & 0x0Fu, &pred[0], &sidx[0]);
                out[out_f++] = ima_decode_nibble((b >> 4) & 0x0Fu, &pred[0], &sidx[0]);
            }
        } else {
            /* Stereo IMA ADPCM: interleaved 4-byte (8-sample) chunks per channel */
            while (pos + 8u <= blk_end && out_f + 8u <= max_frames) {
                for (int k = 0; k < 4; k++) {
                    uint8_t b = RD8(data_va + pos + (uint32_t)k);
                    out[(out_f + (uint32_t)(k * 2)) * 2u]     = ima_decode_nibble(b & 0x0Fu, &pred[0], &sidx[0]);
                    out[(out_f + (uint32_t)(k * 2 + 1)) * 2u] = ima_decode_nibble((b >> 4) & 0x0Fu, &pred[0], &sidx[0]);
                }
                for (int k = 0; k < 4; k++) {
                    uint8_t b = RD8(data_va + pos + 4u + (uint32_t)k);
                    out[(out_f + (uint32_t)(k * 2)) * 2u + 1u]     = ima_decode_nibble(b & 0x0Fu, &pred[1], &sidx[1]);
                    out[(out_f + (uint32_t)(k * 2 + 1)) * 2u + 1u] = ima_decode_nibble((b >> 4) & 0x0Fu, &pred[1], &sidx[1]);
                }
                pos += 8u;
                out_f += 8u;
            }
        }
        pos = blk_end;
    }

    voice_free_host_pcm(v);
    v->host_pcm      = out;
    v->host_frames   = out_f;
    v->host_channels = channels;
    v->guest_addr    = 0u;
    v->byte_len      = out_f * channels * 2u;
    return out_f > 0u;
}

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

static FILE *open_stream_ps3(const char *win_path, char *resolved, size_t max_len) {
    if (!win_path || !win_path[0]) return NULL;
    const char *p = win_path;
    if ((p[0] == 'L' || p[0] == 'l') && (p[1] == 'O' || p[1] == 'o') &&
        (p[2] == 'C' || p[2] == 'c') && (p[3] == 'A' || p[3] == 'a') &&
        (p[4] == 'L' || p[4] == 'l') && p[5] == ':') {
        p += 6;
    }
    while (*p == '/' || *p == '\\' || (p[0] == '.' && (p[1] == '/' || p[1] == '\\'))) {
        if (p[0] == '.') p += 2;
        else p++;
    }
    const char *bases[6] = {
        "/dev_hdd0/game/IGI200000/USRDIR/pc/",
        "/dev_hdd0/game/IGI200000/USRDIR/",
        "/dev_hdd0/game/IGI200000/USRDIR/pc/LOCAL/",
        "/dev_hdd0/game/IGI200000/USRDIR/pc/sounds/",
        "/dev_hdd0/game/IGI200000/USRDIR/pc/sounds/music/",
        "/dev_hdd0/game/IGI200000/USRDIR/pc/music/"
    };
    const char *bname = p;
    for (const char *q = p; *q; q++) {
        if (*q == '/' || *q == '\\') bname = q + 1;
    }
    for (int b = 0; b < 6; b++) {
        const char *rel = (b < 3) ? p : bname;
        for (int cm = 0; cm < 3; cm++) {
            size_t n = (size_t)snprintf(resolved, max_len, "%s", bases[b]);
            int seen_sep = 0;
            for (size_t i = 0; rel[i] && n + 1 < max_len; i++) {
                char c = (rel[i] == '\\') ? '/' : rel[i];
                if (c == '/') seen_sep = 1;
                if (cm == 1) c = (char)tolower((unsigned char)c);
                else if (cm == 2) c = (!seen_sep) ? (char)toupper((unsigned char)c) : (char)tolower((unsigned char)c);
                resolved[n++] = c;
            }
            resolved[n] = '\0';
            FILE *fp = fopen(resolved, "rb");
            if (fp) return fp;
        }
    }
    return NULL;
}

static float u32_to_f32(uint32_t u) {
    float f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

/* Auto-detect Miles 6 (0..127 integer) vs Miles 7 (0.0f..1.0f IEEE float) */
static float decode_mss_01(uint32_t raw) {
    if (raw <= 127u) return (float)raw / 127.0f;
    float f = u32_to_f32(raw);
    if (f >= 0.0f && f <= 1.001f) return (f > 1.0f) ? 1.0f : f;
    return 1.0f;
}

static void set_vol_pan_raw(MssVoice *v, uint32_t raw_vol, uint32_t raw_pan) {
    float g = decode_mss_01(raw_vol);
    float p = (raw_pan <= 127u) ? ((float)raw_pan / 127.0f) : decode_mss_01(raw_pan);
    v->vol_l = g * (1.0f - (p > 0.5f ? (p - 0.5f) * 2.0f : 0.0f));
    v->vol_r = g * (1.0f - (p < 0.5f ? (0.5f - p) * 2.0f : 0.0f));
}

/* Perceptual loudness curve for 2D music/ambience (matches Miles dB taper so
 * low stealth volumes like 0.04 remain clearly audible on TV speakers while
 * true 0.0 stays silent and 1.0 stays bounded). */
static float mss_music_gain(float g) {
    if (g <= 0.0005f) return 0.0f;
    if (g >= 1.0f)    return 1.20f;
    return 1.20f * sqrtf(g);
}
#ifdef IGI2_HAS_MINIMP3
static float mss_voice_mp3_gain(float g) {
    if (g <= 0.0005f) return 0.0f;
    if (g >= 1.0f)    return 1.15f;
    return 1.15f * sqrtf(g);
}
#endif

/* Parse an in-memory RIFF/WAVE file image in guest RAM; handles PCM (1) and IMA ADPCM (0x11) */
static int load_guest_sample_file(MssVoice *v, uint32_t base, uint32_t len, const char *suffix) {
    if (!v || !base || len < 16u) return 0;
    v->status = MSS_SMP_STOPPED;
    voice_free_host_pcm(v);

    if (RD8(base) == 'R' && RD8(base + 1u) == 'I' &&
        RD8(base + 2u) == 'F' && RD8(base + 3u) == 'F' &&
        len >= 44u &&
        RD8(base + 8u) == 'W' && RD8(base + 9u) == 'A' &&
        RD8(base + 10u) == 'V' && RD8(base + 11u) == 'E') {

        uint32_t pos = 12u;
        uint16_t audio_fmt = 1u, channels = 1u, bits = 16u, block_align = 0u;
        uint32_t rate = 22050u;
        uint32_t data_va = 0u, data_len = 0u;

        while (pos + 8u <= len) {
            uint32_t tag = RD32(base + pos);
            uint32_t csz = RD32(base + pos + 4u);
            uint32_t cva = base + pos + 8u;
            if (pos + 8u + csz > len) csz = len - (pos + 8u);

            if (tag == 0x20746D66u && csz >= 16u) { /* "fmt " */
                audio_fmt   = RD16(cva + 0u);
                channels    = RD16(cva + 2u);
                rate        = RD32(cva + 4u);
                block_align = RD16(cva + 12u);
                bits        = RD16(cva + 14u);
            } else if (tag == 0x61746164u) { /* "data" */
                data_va  = cva;
                data_len = csz;
                break;
            }
            pos += 8u + ((csz + 1u) & ~1u);
        }

        v->rate = rate ? rate : 22050u;
        v->pos_frames = 0.0;

        if (audio_fmt == 1u && data_va != 0u && data_len > 0u) {
            v->guest_addr = data_va;
            v->byte_len   = data_len;
            v->fmt        = (channels >= 2u)
                                ? ((bits == 16u) ? MSS_DIG_STEREO_16 : MSS_DIG_STEREO_8)
                                : ((bits == 16u) ? MSS_DIG_MONO_16 : MSS_DIG_MONO_8);
            v->signed_pcm = (bits == 16u) ? 1 : 0;
            return 1;
        }
        if (audio_fmt == 0x11u && data_va != 0u && data_len > 0u) {
            if (decode_guest_ima_adpcm(v, data_va, data_len, channels, block_align)) {
                v->fmt = (channels >= 2u) ? MSS_DIG_STEREO_16 : MSS_DIG_MONO_16;
                v->signed_pcm = 1;
                return 1;
            }
        }
#ifdef IGI2_HAS_MINIMP3
        if (audio_fmt == 0x55u && data_va != 0u && data_len > 0u) {
            uint32_t skip = mp3_id3v2_skip_guest(data_va, data_len);
            MssMp3State *st = mp3_state_create(skip, data_len);
            if (st) {
                v->mp3_st     = st;
                v->guest_addr = data_va;
                v->byte_len   = data_len;
                v->fmt        = (channels >= 2u) ? MSS_DIG_STEREO_16 : MSS_DIG_MONO_16;
                v->signed_pcm = 1;
                if (g_diag_cfg < 12u) {
                    g_diag_cfg++;
                    igi2_logf("MSS", "MP3_WAV_OK va=0x%08X len=%u rate=%u ch=%u",
                              (unsigned)data_va, (unsigned)data_len, (unsigned)rate, (unsigned)channels);
                }
                return 1;
            }
        }
#endif
        /* Unsupported compressed WAV: silence instead of static */
        v->guest_addr = 0u;
        v->byte_len   = 0u;
        if (g_diag_unsup < 8u) {
            g_diag_unsup++;
            igi2_logf("MSS", "UNSUP_WAV fmt=0x%X rate=%u ch=%u bits=%u len=%u (silenced)",
                      (unsigned)audio_fmt, (unsigned)rate, (unsigned)channels,
                      (unsigned)bits, (unsigned)len);
        }
        return 1;
    }

    int mp3_hit = 0;
    uint32_t mp3_skip = find_mp3_start_guest(base, len, &mp3_hit);
    (void)mp3_skip;
    if (mp3_hit || suffix_is_mp3(suffix)) {
#ifdef IGI2_HAS_MINIMP3
        if (suffix && suffix_is_mp3(suffix)) {
            char disk_path[256];
            FILE *dfp = open_stream_ps3(suffix, disk_path, sizeof(disk_path));
            uint32_t dlen = 0u;
            if (dfp) {
                fseek(dfp, 0, SEEK_END);
                long ft = ftell(dfp);
                if (ft > 0) dlen = (uint32_t)ft;
                fseek(dfp, 0, SEEK_SET);
            }
            igi2_logf("MSS", "MP3_DISK_CHK suf='%s' mem_len=%u disk_len=%u path='%s'",
                      suffix, (unsigned)len, (unsigned)dlen, dfp ? disk_path : "NONE");
            if (dfp && dlen > len) {
                uint32_t dskip = mp3_id3v2_skip_file(dfp, 0u, dlen);
                MssMp3State *dst = mp3_state_create(dskip, dlen);
                if (dst) {
                    v->mp3_st     = dst;
                    v->disk_fp    = dfp;
                    v->guest_addr = 0u;
                    v->byte_len   = dlen;
                    v->fmt        = MSS_DIG_STEREO_16;
                    v->signed_pcm = 1;
                    return 1;
                }
            }
            if (dfp) fclose(dfp);
        }
        uint32_t skip = mp3_skip;
        if (skip >= len) skip = 0u;
        MssMp3State *st = mp3_state_create(skip, len);
        if (st) {
            v->mp3_st     = st;
            v->guest_addr = base;
            v->byte_len   = len;
            v->fmt        = MSS_DIG_STEREO_16;
            v->signed_pcm = 1;
            if (g_diag_cfg < 12u) {
                g_diag_cfg++;
                igi2_logf("MSS", "MP3_FILE_OK suf='%s' va=0x%08X len=%u skip=%u",
                          suffix ? suffix : "", (unsigned)base, (unsigned)len, (unsigned)skip);
            }
            return 1;
        }
#endif
        v->guest_addr = 0u;
        v->byte_len   = 0u;
        if (g_diag_unsup < 8u) {
            g_diag_unsup++;
            igi2_logf("MSS", "UNSUP_MP3 va=0x%08X len=%u b=%02X%02X%02X%02X (silenced)",
                      (unsigned)base, (unsigned)len,
                      (unsigned)RD8(base), (unsigned)RD8(base + 1u),
                      (unsigned)RD8(base + 2u), (unsigned)RD8(base + 3u));
        }
        return 1;
    }

    /* Unrecognized non-RIFF file image in _AIL_set_sample_file / _AIL_set_named_sample_file:
     * never play compressed or unknown containers as raw PCM buzz; silence and log header bytes */
    v->guest_addr = 0u;
    v->byte_len   = 0u;
    v->pos_frames = 0.0;
    if (g_diag_unsup < 8u) {
        g_diag_unsup++;
        uint32_t nz = 0u;
        uint32_t max_scan = (len < 4096u) ? len : 4096u;
        while (nz < max_scan && RD8(base + nz) == 0u) nz++;
        uint8_t b[8] = {0, 0, 0, 0, 0, 0, 0, 0};
        for (uint32_t k = 0u; k < 8u && (nz + k) < len; k++) {
            b[k] = RD8(base + nz + k);
        }
        igi2_logf("MSS", "UNSUP_FILE suf='%s' va=0x%08X len=%u nz=%u b=%02X%02X%02X%02X%02X%02X%02X%02X (silenced)",
                  suffix ? suffix : "", (unsigned)base, (unsigned)len, (unsigned)nz,
                  (unsigned)b[0], (unsigned)b[1], (unsigned)b[2], (unsigned)b[3],
                  (unsigned)b[4], (unsigned)b[5], (unsigned)b[6], (unsigned)b[7]);
    }
    return 1;
}

static uint16_t rd_le16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t rd_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* Parse RIFF/WAVE (PCM or MP3-in-WAV 0x55) or raw MP3 from an open FILE* for _AIL_open_stream@12 */
static void parse_stream_file(MssStream *s) {
    uint8_t hdr[12];
    if (!s->fp) return;
    fseek(s->fp, 0, SEEK_END);
    long flen = ftell(s->fp);
    if (flen <= 0) return;
    uint32_t file_size = (uint32_t)flen;
    (void)file_size;
    fseek(s->fp, 0, SEEK_SET);
    if (fread(hdr, 1, 12, s->fp) != 12) return;

    if (memcmp(hdr, "RIFF", 4) == 0 && memcmp(hdr + 8, "WAVE", 4) == 0) {
        uint32_t pos = 12u;
        uint8_t chdr[8];
        while (fread(chdr, 1, 8, s->fp) == 8) {
            uint32_t csz = rd_le32(chdr + 4);
            if (memcmp(chdr, "fmt ", 4) == 0 && csz >= 16u) {
                uint8_t fbuf[16];
                if (fread(fbuf, 1, 16, s->fp) == 16) {
                    s->audio_fmt = rd_le16(fbuf + 0);
                    s->channels  = rd_le16(fbuf + 2);
                    s->rate      = rd_le32(fbuf + 4);
                    s->bits      = rd_le16(fbuf + 14);
                }
                pos += 8u + ((csz + 1u) & ~1u);
                fseek(s->fp, (long)pos, SEEK_SET);
            } else if (memcmp(chdr, "data", 4) == 0) {
                s->data_offset = pos + 8u;
                s->data_size   = csz;
                break;
            } else {
                pos += 8u + ((csz + 1u) & ~1u);
                fseek(s->fp, (long)pos, SEEK_SET);
            }
        }
#ifdef IGI2_HAS_MINIMP3
        if (s->audio_fmt == 0x55u && s->data_size > 0u) {
            uint32_t skip = mp3_id3v2_skip_file(s->fp, s->data_offset, s->data_size);
            s->mp3_st = mp3_state_create(skip, s->data_size);
        }
#endif
        return;
    }

#ifdef IGI2_HAS_MINIMP3
    /* Non-RIFF stream (e.g. .mp3 mission music): initialize streaming MP3 decoder */
    {
        uint32_t skip = mp3_id3v2_skip_file(s->fp, 0u, file_size);
        s->mp3_st = mp3_state_create(skip, file_size);
        if (s->mp3_st) {
            s->audio_fmt   = 0x55u;
            s->data_offset = 0u;
            s->data_size   = file_size;
            s->rate        = 44100u;
            s->channels    = 2u;
            s->bits        = 16u;
        }
    }
#endif
}

static int stream_read_sample(MssStream *s, uint32_t byte_off, uint32_t stride, float *sl, float *sr) {
    if (byte_off + stride > s->data_size) return 0;
    uint32_t abs_off = s->data_offset + byte_off;
    if (abs_off < s->buf_file_off || (abs_off + stride) > (s->buf_file_off + s->buf_valid)) {
        FILE *fp = s->fp;
        if (!fp) return 0;
        uint8_t io_tmp[sizeof(s->buf)];
        mss_unlock();
        mss_io_lock();
        fseek(fp, (long)abs_off, SEEK_SET);
        size_t got = fread(io_tmp, 1, sizeof(io_tmp), fp);
        mss_io_unlock();
        mss_lock();
        if (!s->used || s->fp != fp) return 0;
        memcpy(s->buf, io_tmp, got);
        s->buf_file_off = abs_off;
        s->buf_valid    = (uint32_t)got;
        if (s->buf_valid < stride) return 0;
    }
    const uint8_t *p = s->buf + (abs_off - s->buf_file_off);
    if (s->bits == 16u) {
        *sl = (float)(int16_t)rd_le16(p) * (1.0f / 32768.0f);
        *sr = (s->channels >= 2u) ? (float)(int16_t)rd_le16(p + 2u) * (1.0f / 32768.0f) : *sl;
    } else {
        *sl = ((float)p[0] - 128.0f) * (1.0f / 128.0f);
        *sr = (s->channels >= 2u) ? ((float)p[1] - 128.0f) * (1.0f / 128.0f) : *sl;
    }
    return 1;
}

/* Audio-thread safe: reads only pinned RAM pages (zero page faults, zero HDD swap) */
static void read_voice_frame(const MssVoice *v, uint32_t idx, uint32_t ch, uint32_t bps,
                             uint32_t stride, float *sl, float *sr) {
    if (v->host_pcm) {
        if (v->host_channels >= 2u) {
            *sl = (float)v->host_pcm[idx * 2u]      * (1.0f / 32768.0f);
            *sr = (float)v->host_pcm[idx * 2u + 1u] * (1.0f / 32768.0f);
        } else {
            float s = (float)v->host_pcm[idx] * (1.0f / 32768.0f);
            *sl = s; *sr = s;
        }
        return;
    }
    uint32_t a = v->guest_addr + idx * stride;
    if (bps == 2u) {
        *sl = (float)(int16_t)guest_mem_audio_rd16(a) * (1.0f / 32768.0f);
        *sr = (ch == 2u) ? (float)(int16_t)guest_mem_audio_rd16(a + 2u) * (1.0f / 32768.0f) : *sl;
    } else if (v->signed_pcm) {
        *sl = (float)(int8_t)guest_mem_audio_rd8(a) * (1.0f / 128.0f);
        *sr = (ch == 2u) ? (float)(int8_t)guest_mem_audio_rd8(a + 1u) * (1.0f / 128.0f) : *sl;
    } else {
        *sl = ((float)guest_mem_audio_rd8(a) - 128.0f) * (1.0f / 128.0f);
        *sr = (ch == 2u) ? ((float)guest_mem_audio_rd8(a + 1u) - 128.0f) * (1.0f / 128.0f) : *sl;
    }
}

/* v77: Division-free cubic soft-clipper (zero fdivs on Cell PPU during loud combat) */
static inline float soft_clip(float x) {
    if (x >= 1.25f) return 1.0f;
    if (x <= -1.25f) return -1.0f;
    float ax = (x < 0.0f) ? -x : x;
    if (ax > 0.80f) {
        float t = (ax - 0.80f) * (1.0f / 0.45f);
        float shaped = 0.80f + 0.20f * (t * (2.0f - t));
        return (x < 0.0f) ? -shaped : shaped;
    }
    return x;
}

/* ---- 48 kHz Stereo Float Software Mixer (Thread-Safe, Linear Interp, Soft Headroom) ---- */
void mss32_mix_block(float *out_lr, uint32_t frames) {
    memset(out_lr, 0, frames * 2u * sizeof(float));
    if (!g_mss_started) return;

    mss_lock();
    float blk_mus_peak = 0.0f;
    int   blk_streams  = 0;

    for (int pass = 0; pass < 2; pass++) {
        MssVoice *arr = (pass == 0) ? g_v2d : g_v3d;
        int count = (pass == 0) ? MSS_MAX_2D : MSS_MAX_3D;
        for (int i = 0; i < count; i++) {
            MssVoice *v = &arr[i];
            if (!v->used || v->status != MSS_SMP_PLAYING) continue;
            if (!v->host_pcm && !v->disk_fp && (!v->guest_addr || !v->byte_len)) continue;

#ifdef IGI2_HAS_MINIMP3
            if (v->mp3_st) {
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
                int is_long_mus = (!v->is_3d && v->byte_len >= 200000u);
                float mg_l = is_long_mus ? mss_music_gain(gl) : (!v->is_3d ? mss_voice_mp3_gain(gl) : (gl * 0.55f));
                float mg_r = is_long_mus ? mss_music_gain(gr) : (!v->is_3d ? mss_voice_mp3_gain(gr) : (gr * 0.55f));
                float vp = mp3_mix_frames(v->mp3_st, v->disk_fp, 0u, v->disk_fp ? 0u : v->guest_addr,
                                          &v->loop_count, &v->status,
                                          &v->pos_frames, &v->rate,
                                          mg_l, mg_r, out_lr, frames);
                if (!v->is_3d && vp > blk_mus_peak) blk_mus_peak = vp;
                mss_unlock();
                mss_lock();
                continue;
            }
#endif

            uint32_t ch = v->host_pcm
                              ? v->host_channels
                              : ((v->fmt == MSS_DIG_STEREO_8 || v->fmt == MSS_DIG_STEREO_16) ? 2u : 1u);
            uint32_t bps = v->host_pcm
                               ? 2u
                               : ((v->fmt == MSS_DIG_MONO_16 || v->fmt == MSS_DIG_STEREO_16) ? 2u : 1u);
            uint32_t stride = ch * bps;
            uint32_t total_frames = v->host_pcm ? v->host_frames : (v->byte_len / stride);
            if (total_frames == 0u) { v->status = MSS_SMP_DONE; continue; }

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
            if (!v->is_3d && v->byte_len >= 200000u) {
                gl = mss_music_gain(gl);
                gr = mss_music_gain(gr);
            } else {
                gl *= 0.55f;
                gr *= 0.55f;
            }

            double step = (double)(v->rate ? v->rate : 22050u) / (double)MSS_MIX_RATE;
            for (uint32_t f = 0; f < frames; f++) {
                uint32_t idx = (uint32_t)v->pos_frames;
                if (idx >= total_frames) {
                    if (v->loop_count == 0 || v->loop_count > 1) {
                        if (v->loop_count > 1) v->loop_count--;
                        v->pos_frames = 0.0;
                        idx = 0u;
                    } else {
                        v->status = MSS_SMP_DONE;
                        if (v->byte_len >= 200000u) {
                            igi2_logf("MSS_DONE", "va=0x%08X len=%u rate=%u fmt=%u host=%u loop=%d",
                                      (unsigned)v->guest_addr, (unsigned)v->byte_len,
                                      (unsigned)v->rate, (unsigned)v->fmt,
                                      (unsigned)v->host_frames, v->loop_count);
                        }
                        break;
                    }
                }
                float frac = (float)(v->pos_frames - (double)idx);
                uint32_t idx1 = (idx + 1u < total_frames) ? (idx + 1u) : idx;
                float l0, r0, l1, r1;
                read_voice_frame(v, idx,  ch, bps, stride, &l0, &r0);
                read_voice_frame(v, idx1, ch, bps, stride, &l1, &r1);
                float sl = l0 + (l1 - l0) * frac;
                float sr = r0 + (r1 - r0) * frac;
                float ol = sl * gl, or_ = sr * gr;
                out_lr[f * 2u]     += ol;
                out_lr[f * 2u + 1] += or_;
                if (!v->is_3d && v->byte_len >= 200000u) {
                    float al = (ol < 0.0f) ? -ol : ol;
                    float ar = (or_ < 0.0f) ? -or_ : or_;
                    if (al > blk_mus_peak) blk_mus_peak = al;
                    if (ar > blk_mus_peak) blk_mus_peak = ar;
                }
                v->pos_frames += step;
            }
            /* v77: yield mutex per active voice so main-thread combat SFX never stall */
            mss_unlock();
            mss_lock();
        }
    }

    /* Mix active WAV & MP3 streams (mission music / ambience / briefings) */
    for (int i = 0; i < MSS_MAX_STREAMS; i++) {
        MssStream *s = &g_streams[i];
        if (!s->used || s->status != MSS_SMP_PLAYING || !s->fp) continue;
#ifdef IGI2_HAS_MINIMP3
        blk_streams++;
        if (s->mp3_st) {
            float vp = mp3_mix_frames(s->mp3_st, s->fp, s->data_offset, 0u,
                                      &s->loop_count, &s->status,
                                      &s->pos_frames, &s->rate,
                                      mss_music_gain(s->vol_l), mss_music_gain(s->vol_r), out_lr, frames);
            if (vp > blk_mus_peak) blk_mus_peak = vp;
            mss_unlock();
            mss_lock();
            continue;
        }
#endif
        if (s->audio_fmt != 1u || s->data_size == 0u || s->channels == 0u) {
            continue;
        }
        uint32_t bps = (s->bits == 16u) ? 2u : 1u;
        uint32_t stride = (uint32_t)s->channels * bps;
        uint32_t total_frames = s->data_size / stride;
        if (total_frames == 0u) { s->status = MSS_SMP_DONE; continue; }

        double step = (double)(s->rate ? s->rate : 22050u) / (double)MSS_MIX_RATE;
        for (uint32_t f = 0; f < frames; f++) {
            uint32_t idx = (uint32_t)s->pos_frames;
            if (idx >= total_frames) {
                if (s->loop_count == 0 || s->loop_count > 1) {
                    if (s->loop_count > 1) s->loop_count--;
                    s->pos_frames = 0.0;
                    idx = 0u;
                } else {
                    s->status = MSS_SMP_DONE;
                    break;
                }
            }
            float sl = 0.0f, sr = 0.0f;
            if (!stream_read_sample(s, idx * stride, stride, &sl, &sr)) {
                s->status = MSS_SMP_DONE;
                break;
            }
            out_lr[f * 2u]     += sl * mss_music_gain(s->vol_l);
            out_lr[f * 2u + 1] += sr * mss_music_gain(s->vol_r);
            s->pos_frames += step;
        }
        mss_unlock();
        mss_lock();
    }

    static uint32_t s_live_ticks = 0u;
    static float    s_live_peak = 0.0f;
    static float    s_live_mus_peak = 0.0f;
    static int      s_live_streams = 0;
    static int      s_mus_active = 0;
    static uint32_t s_mus_len = 0u;
    static float    s_mus_vol = 0.0f;
    static int      s_mus_mp3 = 0;
    static uint32_t s_mus_va = 0u;
    for (int mi = 0; mi < MSS_MAX_2D; mi++) {
        MssVoice *mv = &g_v2d[mi];
        if (mv->used && mv->status == MSS_SMP_PLAYING && (mv->mp3_st != NULL || mv->byte_len >= 200000u)) {
            s_mus_active = 1;
            s_mus_len = mv->byte_len;
            s_mus_vol = (mv->vol_l > mv->vol_r) ? mv->vol_l : mv->vol_r;
            s_mus_mp3 = (mv->mp3_st != NULL) ? 1 : 0;
            s_mus_va  = mv->guest_addr;
            break;
        }
    }
    mss_unlock();

    float blk_peak = 0.0f;
    for (uint32_t i = 0; i < frames * 2u; i++) {
        float s = soft_clip(out_lr[i]);
        out_lr[i] = s;
        float a_s = (s < 0.0f) ? -s : s;
        if (a_s > blk_peak) blk_peak = a_s;
    }
    if (blk_peak > s_live_peak) s_live_peak = blk_peak;
    if (blk_mus_peak > s_live_mus_peak) s_live_mus_peak = blk_mus_peak;
    if (blk_streams > s_live_streams) s_live_streams = blk_streams;
    s_live_ticks++;
    if (s_live_ticks >= 375u) { /* ~2s at 48kHz / 256 samples */
        if (s_mus_active || s_live_streams > 0) {
            extern volatile uint32_t g_last_hle_va;
            extern volatile uint32_t g_last_icall_va;
            igi2_logf("MSS_LIVE", "playing va=0x%08X len=%u mp3=%d vol=%.2f mus_peak=%.4f mix_peak=%.4f strm=%d hle=0x%08X ic=0x%08X",
                      (unsigned)s_mus_va, (unsigned)s_mus_len, s_mus_mp3,
                      (double)s_mus_vol, (double)s_live_mus_peak, (double)s_live_peak, s_live_streams,
                      (unsigned)g_last_hle_va, (unsigned)g_last_icall_va);
        }
        s_live_ticks = 0u;
        s_live_peak = 0.0f;
        s_live_mus_peak = 0.0f;
        s_live_streams = 0;
        s_mus_active = 0;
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
        uint32_t unpin_va[MSS_MAX_2D + MSS_MAX_3D];
        uint32_t unpin_len[MSS_MAX_2D + MSS_MAX_3D];
        int n_unpin = 0;
        mss_lock();
        for (int i = 0; i < MSS_MAX_2D; i++) {
            uint32_t uva = 0, ulen = 0;
            voice_unpin_locked(&g_v2d[i], &uva, &ulen);
            if (ulen) { unpin_va[n_unpin] = uva; unpin_len[n_unpin++] = ulen; }
            voice_free_host_pcm(&g_v2d[i]);
        }
        for (int i = 0; i < MSS_MAX_3D; i++) {
            uint32_t uva = 0, ulen = 0;
            voice_unpin_locked(&g_v3d[i], &uva, &ulen);
            if (ulen) { unpin_va[n_unpin] = uva; unpin_len[n_unpin++] = ulen; }
            voice_free_host_pcm(&g_v3d[i]);
        }
        for (int i = 0; i < MSS_MAX_STREAMS; i++) {
            if (g_streams[i].fp) mss_safe_fclose_locked(&g_streams[i].fp);
            stream_free_mp3(&g_streams[i]);
        }
        memset(g_v2d, 0, sizeof(g_v2d));
        memset(g_v3d, 0, sizeof(g_v3d));
        memset(g_streams, 0, sizeof(g_streams));
        g_mss_started = 1;
        mss_unlock();
        for (int i = 0; i < n_unpin; i++) guest_mem_unpin_range(unpin_va[i], unpin_len[i]);
        r = 1;
    } else if (!strcmp(name, "_AIL_shutdown@0")) {
        uint32_t unpin_va[MSS_MAX_2D + MSS_MAX_3D];
        uint32_t unpin_len[MSS_MAX_2D + MSS_MAX_3D];
        int n_unpin = 0;
        mss_lock();
        g_mss_started = 0;
        for (int i = 0; i < MSS_MAX_2D; i++) {
            uint32_t uva = 0, ulen = 0;
            voice_unpin_locked(&g_v2d[i], &uva, &ulen);
            if (ulen) { unpin_va[n_unpin] = uva; unpin_len[n_unpin++] = ulen; }
            voice_free_host_pcm(&g_v2d[i]);
        }
        for (int i = 0; i < MSS_MAX_3D; i++) {
            uint32_t uva = 0, ulen = 0;
            voice_unpin_locked(&g_v3d[i], &uva, &ulen);
            if (ulen) { unpin_va[n_unpin] = uva; unpin_len[n_unpin++] = ulen; }
            voice_free_host_pcm(&g_v3d[i]);
        }
        for (int i = 0; i < MSS_MAX_STREAMS; i++) {
            if (g_streams[i].fp) mss_safe_fclose_locked(&g_streams[i].fp);
            stream_free_mp3(&g_streams[i]);
        }
        mss_unlock();
        for (int i = 0; i < n_unpin; i++) guest_mem_unpin_range(unpin_va[i], unpin_len[i]);
    } else if (!strcmp(name, "_AIL_set_redist_directory@4")) {
        r = a[0];
    } else if (!strcmp(name, "_AIL_open_digital_driver@16")) {
        r = 0xD1600001u;
    } else if (!strcmp(name, "_AIL_allocate_sample_handle@4")) {
        mss_lock();
        for (int i = 0; i < MSS_MAX_2D; i++) {
            if (!g_v2d[i].used) {
                memset(&g_v2d[i], 0, sizeof(MssVoice));
                g_v2d[i].used = 1;
                g_v2d[i].status = MSS_SMP_FREE;
                g_v2d[i].rate = 22050u;
                g_v2d[i].fmt = MSS_DIG_MONO_16;
                g_v2d[i].signed_pcm = 1;
                g_v2d[i].loop_count = 1;
                g_v2d[i].vol_l = g_v2d[i].vol_r = 1.0f;
                r = 0x1000u + (uint32_t)i;
                break;
            }
        }
        mss_unlock();
    } else if (!strcmp(name, "_AIL_release_sample_handle@4")) {
        uint32_t uva = 0, ulen = 0;
        mss_lock();
        MssVoice *v = get_2d(a[0]);
        if (v) {
            v->status = MSS_SMP_STOPPED;
            voice_unpin_locked(v, &uva, &ulen);
            voice_free_host_pcm(v);
            v->used = 0;
        }
        mss_unlock();
        if (ulen) guest_mem_unpin_range(uva, ulen);
    } else if (!strcmp(name, "_AIL_init_sample@4")) {
        uint32_t uva = 0, ulen = 0;
        mss_lock();
        MssVoice *v = get_2d(a[0]);
        if (v) {
            v->status = MSS_SMP_DONE;
            voice_unpin_locked(v, &uva, &ulen);
            voice_free_host_pcm(v);
            v->pos_frames = 0.0;
            v->loop_count = 1;
        }
        mss_unlock();
        if (ulen) guest_mem_unpin_range(uva, ulen);
    } else if (!strcmp(name, "_AIL_set_sample_address@12")) {
        uint32_t uva = 0, ulen = 0;
        uint32_t w0 = (a[1] && a[2] >= 4u)  ? RD32(a[1])       : 0u;
        uint32_t w1 = (a[1] && a[2] >= 8u)  ? RD32(a[1] + 4u)  : 0u;
        uint32_t w2 = (a[1] && a[2] >= 12u) ? RD32(a[1] + 8u)  : 0u;
        uint32_t w3 = (a[1] && a[2] >= 16u) ? RD32(a[1] + 12u) : 0u;
        int is_riff = (a[1] && a[2] >= 44u && w0 == 0x46464952u && w2 == 0x45564157u); /* RIFF..WAVE */
        int is_mp3 = 0;
        uint32_t addr_mp3_skip = is_riff ? 0u : find_mp3_start_guest(a[1], a[2], &is_mp3);
        (void)addr_mp3_skip;
        int zero_lead = (!is_mp3 && !is_riff && a[1] && a[2] >= 8u && w0 == 0u && w1 == 0u);
        MssVoice riff_tmp;
        int riff_ok = 0;
        if (is_riff) {
            memset(&riff_tmp, 0, sizeof(riff_tmp));
            riff_ok = load_guest_sample_file(&riff_tmp, a[1], a[2], NULL);
        }
        mss_lock();
        MssVoice *v = get_2d(a[0]);
        if (v) {
            v->status = MSS_SMP_STOPPED;
            voice_unpin_locked(v, &uva, &ulen);
            voice_free_host_pcm(v);
            if (riff_ok) {
                v->guest_addr    = riff_tmp.guest_addr;
                v->byte_len      = riff_tmp.byte_len;
                v->fmt           = riff_tmp.fmt;
                v->signed_pcm    = riff_tmp.signed_pcm;
                v->rate          = riff_tmp.rate ? riff_tmp.rate : v->rate;
                v->host_pcm      = riff_tmp.host_pcm;
                v->host_frames   = riff_tmp.host_frames;
                v->host_channels = riff_tmp.host_channels;
                v->mp3_st        = riff_tmp.mp3_st;
            } else if (is_mp3) {
#ifdef IGI2_HAS_MINIMP3
                uint32_t skip = (addr_mp3_skip < a[2]) ? addr_mp3_skip : 0u;
                MssMp3State *st = mp3_state_create(skip, a[2]);
                if (st) {
                    v->mp3_st     = st;
                    v->guest_addr = a[1];
                    v->byte_len   = a[2];
                    v->fmt        = MSS_DIG_STEREO_16;
                    v->signed_pcm = 1;
                } else {
                    igi2_logf("MSS", "MP3_OOM va=0x%08X len=%u (mp3_state_create failed)",
                              (unsigned)a[1], (unsigned)a[2]);
                    v->guest_addr = 0u;
                    v->byte_len   = 0u;
                }
#else
                v->guest_addr = 0u;
                v->byte_len   = 0u;
#endif
            } else {
                v->guest_addr = a[1];
                v->byte_len   = a[2];
                if (zero_lead && (v->fmt == MSS_DIG_MONO_8 || v->fmt == MSS_DIG_STEREO_8)) {
                    v->signed_pcm = 1;
                }
            }
            v->pos_frames = 0.0;
        } else if (riff_ok) {
            voice_free_host_pcm(&riff_tmp);
        }
        mss_unlock();
        if (ulen) guest_mem_unpin_range(uva, ulen);
        if (is_mp3 && (g_diag_cfg < 12u || a[2] >= 200000u)) {
            g_diag_cfg++;
#ifdef IGI2_HAS_MINIMP3
            igi2_logf("MSS", "MP3_ADDR_OK h=0x%X va=0x%08X len=%u skip=%u (streaming minimp3)",
                      (unsigned)a[0], (unsigned)a[1], (unsigned)a[2], (unsigned)addr_mp3_skip);
#else
            igi2_logf("MSS", "UNSUP_MP3_ADDR h=0x%X va=0x%08X len=%u (no minimp3)",
                      (unsigned)a[0], (unsigned)a[1], (unsigned)a[2]);
#endif
        } else if (g_diag_cfg < 8u || is_riff || a[2] >= 200000u) {
            g_diag_cfg++;
            igi2_logf("MSS", "SET_ADDR h=0x%X va=0x%08X len=%u zlead=%d riff=%d w=%08X %08X %08X %08X",
                      (unsigned)a[0], (unsigned)a[1], (unsigned)a[2], zero_lead, riff_ok,
                      (unsigned)w0, (unsigned)w1, (unsigned)w2, (unsigned)w3);
        }
    } else if (!strcmp(name, "_AIL_set_sample_type@12")) {
        int sgn = (a[2] & 1u) ? 1 : 0; /* DIG_PCM_SIGN = 0x0001 */
        uint32_t ga = 0u, gl = 0u;
        mss_lock();
        MssVoice *v = get_2d(a[0]);
        if (v) {
            v->fmt = a[1];
            v->signed_pcm = (a[1] == MSS_DIG_MONO_16 || a[1] == MSS_DIG_STEREO_16) ? 1 : sgn;
            ga = v->guest_addr;
            gl = v->byte_len;
        }
        mss_unlock();
        if (ga && gl >= 8u && (a[1] == MSS_DIG_MONO_8 || a[1] == MSS_DIG_STEREO_8) && !sgn) {
            if (RD32(ga) == 0u && RD32(ga + 4u) == 0u) {
                mss_lock();
                if (v) v->signed_pcm = 1;
                mss_unlock();
            }
        }
        if (g_diag_cfg < 8u) {
            g_diag_cfg++;
            igi2_logf("MSS", "SET_TYPE h=0x%X fmt=%u flags=0x%X",
                      (unsigned)a[0], (unsigned)a[1], (unsigned)a[2]);
        }
    } else if (!strcmp(name, "_AIL_set_sample_playback_rate@8")) {
        mss_lock();
        MssVoice *v = get_2d(a[0]);
        if (v && a[1]) v->rate = a[1];
        mss_unlock();
    } else if (!strcmp(name, "_AIL_set_sample_volume_pan@12")) {
        int log_m = 0; float vl = 0.0f, vr = 0.0f; uint32_t mlen = 0u;
        mss_lock();
        MssVoice *v = get_2d(a[0]);
        if (v) {
            set_vol_pan_raw(v, a[1], a[2]);
            if (v->byte_len >= 200000u && g_diag_mus < 64u) {
                g_diag_mus++; log_m = 1; vl = v->vol_l; vr = v->vol_r; mlen = v->byte_len;
            }
        }
        mss_unlock();
        if (log_m) igi2_logf("MSS_MUS", "VOL_PAN h=0x%X len=%u raw=0x%08X/0x%08X -> %.2f/%.2f", (unsigned)a[0], (unsigned)mlen, (unsigned)a[1], (unsigned)a[2], vl, vr);
    } else if (!strcmp(name, "_AIL_set_sample_volume@8")) {
        int log_m = 0; float vl = 0.0f; uint32_t mlen = 0u;
        mss_lock();
        MssVoice *v = get_2d(a[0]);
        if (v) {
            float g = decode_mss_01(a[1]);
            v->vol_l = g;
            v->vol_r = g;
            if (v->byte_len >= 200000u && g_diag_mus < 64u) {
                g_diag_mus++; log_m = 1; vl = g; mlen = v->byte_len;
            }
        }
        mss_unlock();
        if (log_m) igi2_logf("MSS_MUS", "VOL h=0x%X len=%u raw=0x%08X -> %.2f", (unsigned)a[0], (unsigned)mlen, (unsigned)a[1], vl);
    } else if (!strcmp(name, "_AIL_set_sample_volume_levels@12")) {
        int log_m = 0; float vl = 0.0f, vr = 0.0f; uint32_t mlen = 0u;
        mss_lock();
        MssVoice *v = get_2d(a[0]);
        if (v) {
            v->vol_l = decode_mss_01(a[1]);
            v->vol_r = decode_mss_01(a[2]);
            if (v->byte_len >= 200000u && g_diag_mus < 64u) {
                g_diag_mus++; log_m = 1; vl = v->vol_l; vr = v->vol_r; mlen = v->byte_len;
            }
        }
        mss_unlock();
        if (log_m) igi2_logf("MSS_MUS", "VOL_LVL h=0x%X len=%u raw=0x%08X/0x%08X -> %.2f/%.2f", (unsigned)a[0], (unsigned)mlen, (unsigned)a[1], (unsigned)a[2], vl, vr);
    } else if (!strcmp(name, "_AIL_set_sample_pan@8")) {
        mss_lock();
        MssVoice *v = get_2d(a[0]);
        if (v) {
            float g = (v->vol_l > v->vol_r) ? v->vol_l : v->vol_r;
            float p = (a[1] <= 127u) ? ((float)a[1] / 127.0f) : decode_mss_01(a[1]);
            v->vol_l = g * (1.0f - (p > 0.5f ? (p - 0.5f) * 2.0f : 0.0f));
            v->vol_r = g * (1.0f - (p < 0.5f ? (0.5f - p) * 2.0f : 0.0f));
        }
        mss_unlock();
    } else if (!strcmp(name, "_AIL_set_sample_loop_count@8")) {
        mss_lock();
        MssVoice *v = get_2d(a[0]);
        if (v) v->loop_count = (int32_t)a[1];
        mss_unlock();
    } else if (!strcmp(name, "_AIL_set_sample_ms_position@8")) {
        mss_lock();
        MssVoice *v = get_2d(a[0]);
        if (v) v->pos_frames = ((double)a[1] * (double)v->rate) / 1000.0;
        mss_unlock();
    } else if (!strcmp(name, "_AIL_sample_ms_position@12")) {
        uint32_t total_ms = 0u, cur_ms = 0u;
        int ok = 0;
        mss_lock();
        MssVoice *v = get_2d(a[0]);
        if (v) {
            uint32_t ch = v->host_pcm
                              ? v->host_channels
                              : ((v->fmt == MSS_DIG_STEREO_8 || v->fmt == MSS_DIG_STEREO_16) ? 2u : 1u);
            uint32_t bps = v->host_pcm
                               ? 2u
                               : ((v->fmt == MSS_DIG_MONO_16 || v->fmt == MSS_DIG_STEREO_16) ? 2u : 1u);
            uint32_t stride = ch * bps; if (stride == 0u) stride = 2u;
            if (v->mp3_st) {
                /* Estimate MP3 duration at ~128 kbps (16 bytes/ms) so game never stops MP3 music early */
                total_ms = (v->byte_len >= 16u) ? (v->byte_len / 16u) : 1000u;
                uint32_t mhz = v->rate ? v->rate : 44100u;
                cur_ms = (uint32_t)((v->pos_frames * 1000.0) / (double)mhz);
                if (cur_ms > total_ms) total_ms = cur_ms + 1000u;
            } else {
                uint32_t tframes = v->host_pcm ? v->host_frames : (v->byte_len / stride);
                total_ms = (v->rate) ? (uint32_t)(((uint64_t)tframes * 1000u) / v->rate) : 0u;
                cur_ms   = (v->rate) ? (uint32_t)((v->pos_frames * 1000.0) / (double)v->rate) : 0u;
            }
            ok = 1;
        }
        mss_unlock();
        if (ok) {
            if (a[1]) WR32(a[1], total_ms);
            if (a[2]) WR32(a[2], cur_ms);
        }
    } else if (!strcmp(name, "_AIL_resume_sample@4") || !strcmp(name, "_AIL_start_sample@4")) {
        MssVoice *v = get_2d(a[0]);
        if (v) {
            int is_start = (name[5] == 's');
            /* Pin guest PCM pages outside spinlock so audio thread never sees swapped pages */
            uint32_t pin_va = 0, pin_len = 0;
            uint32_t old_va = 0, old_len = 0;
            if (!v->host_pcm && v->guest_addr && v->byte_len) {
                pin_va  = v->guest_addr;
                pin_len = v->byte_len;
                guest_mem_pin_range(pin_va, pin_len);
            }
            int do_log = 0;
            uint32_t l_rate = 0, l_fmt = 0, b0 = 0, b1 = 0;
            int32_t l_loop = 1;
            int l_host = 0;
            float l_vl = 1.0f, l_vr = 1.0f;
            mss_lock();
            voice_unpin_locked(v, &old_va, &old_len);
            v->pinned_addr = pin_va;
            v->pinned_len  = pin_len;
            if (is_start) {
                v->pos_frames = 0.0;
#ifdef IGI2_HAS_MINIMP3
                if (v->mp3_st) mp3_state_rewind(v->mp3_st);
#endif
            }
            if (g_diag_plays < 8u || (pin_len >= 200000u && g_diag_mus < 64u)) {
                if (g_diag_plays < 8u) g_diag_plays++; else g_diag_mus++;
                do_log = 1;
                l_rate = v->rate;
                l_fmt  = v->fmt;
                l_loop = v->loop_count;
                l_host = v->host_pcm ? 1 : 0;
                l_vl   = v->vol_l;
                l_vr   = v->vol_r;
                b0 = pin_va ? RD32(pin_va) : 0u;
                b1 = pin_va ? RD32(pin_va + 4u) : 0u;
            }
            v->status = MSS_SMP_PLAYING;
            mss_unlock();
            if (old_len) guest_mem_unpin_range(old_va, old_len);
            if (do_log) {
                igi2_logf("MSS", "PLAY_2D h=0x%X va=0x%08X len=%u rate=%u fmt=%u loop=%d vol=%.2f/%.2f host=%d w0=%08X w1=%08X",
                          (unsigned)a[0], (unsigned)pin_va, (unsigned)pin_len,
                          (unsigned)l_rate, (unsigned)l_fmt, (int)l_loop,
                          l_vl, l_vr, l_host, (unsigned)b0, (unsigned)b1);
            }
        }
    } else if (!strcmp(name, "_AIL_stop_sample@4")) {
        uint32_t uva = 0, ulen = 0;
        mss_lock();
        MssVoice *v = get_2d(a[0]);
        if (v) {
            v->status = MSS_SMP_STOPPED;
            voice_unpin_locked(v, &uva, &ulen);
        }
        mss_unlock();
        if (ulen) guest_mem_unpin_range(uva, ulen);
    } else if (!strcmp(name, "_AIL_sample_status@4")) {
        MssVoice *v = get_2d(a[0]);
        r = v ? v->status : MSS_SMP_DONE;
    } else if (!strcmp(name, "_AIL_set_named_sample_file@20") || !strcmp(name, "_AIL_set_sample_file@12")) {
        uint32_t uva = 0, ulen = 0;
        uint32_t src_va  = (name[9] == 'n') ? a[2] : a[1];
        uint32_t src_len = (name[9] == 'n') ? a[3] : 0x40000u; /* v73: 256KB safe cap instead of 4MB over-pin */
        MssVoice *v = get_2d(a[0]);
        if (v) {
            MssVoice tmp;
            memset(&tmp, 0, sizeof(tmp));
            mss_lock();
            tmp.fmt        = v->fmt;
            tmp.signed_pcm = v->signed_pcm;
            tmp.rate       = v->rate;
            mss_unlock();
            char suf[64];
            suf[0] = '\0';
            if (name[9] == 'n' && a[1]) read_guest_cstr(a[1], suf, sizeof(suf));
            r = (uint32_t)load_guest_sample_file(&tmp, src_va, src_len, suf);
            if (!tmp.host_pcm && tmp.guest_addr && tmp.byte_len >= 8u &&
                (tmp.fmt == MSS_DIG_MONO_8 || tmp.fmt == MSS_DIG_STEREO_8) &&
                !tmp.signed_pcm &&
                RD32(tmp.guest_addr) == 0u && RD32(tmp.guest_addr + 4u) == 0u) {
                tmp.signed_pcm = 1;
            }
            mss_lock();
            v->status = MSS_SMP_STOPPED;
            voice_unpin_locked(v, &uva, &ulen);
            voice_free_host_pcm(v);
            v->guest_addr    = tmp.guest_addr;
            v->byte_len      = tmp.byte_len;
            v->host_pcm      = tmp.host_pcm;
            v->host_frames   = tmp.host_frames;
            v->host_channels = tmp.host_channels;
            v->mp3_st        = tmp.mp3_st;
            v->disk_fp       = tmp.disk_fp;
            v->rate          = tmp.rate ? tmp.rate : v->rate;
            v->fmt           = tmp.fmt;
            v->signed_pcm    = tmp.signed_pcm;
            v->pos_frames    = 0.0;
            mss_unlock();
            if (ulen) guest_mem_unpin_range(uva, ulen);
            if (g_diag_cfg < 8u) {
                g_diag_cfg++;
                igi2_logf("MSS", "SET_FILE h=0x%X va=0x%08X len=%u -> fmt=%u sgn=%d rate=%u host=%d",
                          (unsigned)a[0], (unsigned)src_va, (unsigned)src_len,
                          (unsigned)tmp.fmt, tmp.signed_pcm, (unsigned)tmp.rate,
                          tmp.host_pcm ? 1 : 0);
            }
        }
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
        mss_lock();
        for (int i = 0; i < MSS_MAX_3D; i++) {
            if (!g_v3d[i].used) {
                memset(&g_v3d[i], 0, sizeof(MssVoice));
                g_v3d[i].used = 1;
                g_v3d[i].is_3d = 1;
                g_v3d[i].status = MSS_SMP_FREE;
                g_v3d[i].rate = 22050u;
                g_v3d[i].fmt = MSS_DIG_MONO_16;
                g_v3d[i].signed_pcm = 1;
                g_v3d[i].loop_count = 1;
                g_v3d[i].min_dist = 2.0f;
                g_v3d[i].max_dist = 100.0f;
                g_v3d[i].vol_3d = 1.0f;
                r = 0x2000u + (uint32_t)i;
                break;
            }
        }
        mss_unlock();
    } else if (!strcmp(name, "_AIL_release_3D_sample_handle@4")) {
        uint32_t uva = 0, ulen = 0;
        mss_lock();
        MssVoice *v = get_3d(a[0]);
        if (v) {
            v->status = MSS_SMP_STOPPED;
            voice_unpin_locked(v, &uva, &ulen);
            voice_free_host_pcm(v);
            v->used = 0;
        }
        mss_unlock();
        if (ulen) guest_mem_unpin_range(uva, ulen);
    } else if (!strcmp(name, "_AIL_set_3D_sample_info@8")) {
        uint32_t uva = 0, ulen = 0;
        mss_lock();
        MssVoice *v = get_3d(a[0]);
        if (v && a[1]) {
            v->status = MSS_SMP_STOPPED;
            voice_unpin_locked(v, &uva, &ulen);
            voice_free_host_pcm(v);
            v->guest_addr = RD32(a[1] + 4u);
            v->byte_len   = RD32(a[1] + 8u);
            v->rate       = RD32(a[1] + 12u);
            uint32_t bits = RD32(a[1] + 16u);
            uint32_t ch   = RD32(a[1] + 20u);
            v->fmt = (ch >= 2u) ? ((bits == 16u) ? MSS_DIG_STEREO_16 : MSS_DIG_STEREO_8)
                                : ((bits == 16u) ? MSS_DIG_MONO_16 : MSS_DIG_MONO_8);
            v->signed_pcm = (bits == 16u) ? 1 : 0;
            v->pos_frames = 0.0;
            r = 1;
        }
        mss_unlock();
        if (ulen) guest_mem_unpin_range(uva, ulen);
    } else if (!strcmp(name, "_AIL_set_3D_position@16")) {
        mss_lock();
        MssVoice *v = get_3d(a[0]);
        if (v) { v->px = u32_to_f32(a[1]); v->py = u32_to_f32(a[2]); v->pz = u32_to_f32(a[3]); }
        mss_unlock();
    } else if (!strcmp(name, "_AIL_set_3D_velocity@20")) {
        r = 0;
    } else if (!strcmp(name, "_AIL_set_3D_sample_distances@12")) {
        mss_lock();
        MssVoice *v = get_3d(a[0]);
        if (v) { v->max_dist = u32_to_f32(a[1]); v->min_dist = u32_to_f32(a[2]); }
        mss_unlock();
    } else if (!strcmp(name, "_AIL_set_3D_sample_volume@8")) {
        mss_lock();
        MssVoice *v = get_3d(a[0]);
        if (v) v->vol_3d = decode_mss_01(a[1]);
        mss_unlock();
    } else if (!strcmp(name, "_AIL_set_3D_sample_playback_rate@8")) {
        mss_lock();
        MssVoice *v = get_3d(a[0]);
        if (v && a[1]) v->rate = a[1];
        mss_unlock();
    } else if (!strcmp(name, "_AIL_set_3D_sample_loop_count@8")) {
        mss_lock();
        MssVoice *v = get_3d(a[0]);
        if (v) v->loop_count = (int32_t)a[1];
        mss_unlock();
    } else if (!strcmp(name, "_AIL_set_3D_sample_occlusion@8")) {
        mss_lock();
        MssVoice *v = get_3d(a[0]);
        if (v) v->occlusion = u32_to_f32(a[1]);
        mss_unlock();
    } else if (!strcmp(name, "_AIL_set_3D_sample_offset@8")) {
        mss_lock();
        MssVoice *v = get_3d(a[0]);
        if (v) v->pos_frames = (double)a[1];
        mss_unlock();
    } else if (!strcmp(name, "_AIL_3D_sample_offset@4")) {
        MssVoice *v = get_3d(a[0]);
        r = v ? (uint32_t)v->pos_frames : 0u;
    } else if (!strcmp(name, "_AIL_start_3D_sample@4") || !strcmp(name, "_AIL_resume_3D_sample@4")) {
        int is_start_3d = (name[5] == 's');
        MssVoice *v = get_3d(a[0]);
        if (v) {
            uint32_t pin_va = 0, pin_len = 0;
            uint32_t old_va = 0, old_len = 0;
            if (!v->host_pcm && v->guest_addr && v->byte_len) {
                pin_va  = v->guest_addr;
                pin_len = v->byte_len;
                guest_mem_pin_range(pin_va, pin_len);
            }
            int do_log = 0;
            uint32_t l_rate = 0, l_fmt = 0, b0 = 0, b1 = 0;
            mss_lock();
            voice_unpin_locked(v, &old_va, &old_len);
            v->pinned_addr = pin_va;
            v->pinned_len  = pin_len;
            if (is_start_3d) v->pos_frames = 0.0;
            if (g_diag_plays < 8u) {
                g_diag_plays++;
                do_log = 1;
                l_rate = v->rate;
                l_fmt  = v->fmt;
                b0 = pin_va ? RD32(pin_va) : 0u;
                b1 = pin_va ? RD32(pin_va + 4u) : 0u;
            }
            v->status = MSS_SMP_PLAYING;
            mss_unlock();
            if (old_len) guest_mem_unpin_range(old_va, old_len);
            if (do_log) {
                igi2_logf("MSS", "PLAY_3D h=0x%X va=0x%08X len=%u rate=%u fmt=%u w0=%08X w1=%08X",
                          (unsigned)a[0], (unsigned)pin_va, (unsigned)pin_len,
                          (unsigned)l_rate, (unsigned)l_fmt, (unsigned)b0, (unsigned)b1);
            }
        }
    } else if (!strcmp(name, "_AIL_stop_3D_sample@4") || !strcmp(name, "_AIL_end_3D_sample@4")) {
        uint32_t uva = 0, ulen = 0;
        mss_lock();
        MssVoice *v = get_3d(a[0]);
        if (v) {
            v->status = MSS_SMP_DONE;
            voice_unpin_locked(v, &uva, &ulen);
        }
        mss_unlock();
        if (ulen) guest_mem_unpin_range(uva, ulen);
    } else if (!strcmp(name, "_AIL_3D_sample_status@4")) {
        MssVoice *v = get_3d(a[0]);
        r = v ? v->status : MSS_SMP_DONE;
    } else if (!strcmp(name, "_AIL_open_stream@12")) {
        char wpath[256], ppath[512];
        read_guest_cstr(a[1], wpath, sizeof(wpath));
        FILE *fp = open_stream_ps3(wpath, ppath, sizeof(ppath));
        MssStream tmp_st;
        memset(&tmp_st, 0, sizeof(MssStream));
        tmp_st.used = 1;
        tmp_st.status = MSS_SMP_STOPPED;
        tmp_st.vol_l = tmp_st.vol_r = 1.0f;
        tmp_st.loop_count = 1;
        tmp_st.fp = fp;
        if (tmp_st.fp) parse_stream_file(&tmp_st);
        mss_lock();
        int slot = -1;
        for (int i = 0; i < MSS_MAX_STREAMS; i++) {
            if (!g_streams[i].used) {
                g_streams[i] = tmp_st;
                slot = i;
                r = 0x3000u + (uint32_t)i;
                break;
            }
        }
        mss_unlock();
        if (slot < 0) {
            stream_free_mp3(&tmp_st);
            if (tmp_st.fp) fclose(tmp_st.fp);
        }
        if (slot >= 0 && g_diag_streams < 12u) {
            g_diag_streams++;
            igi2_logf("MSS", "STREAM_OPEN '%s' ok=%d mp3=%d fmt=0x%X rate=%u ch=%u bytes=%u",
                      wpath, g_streams[slot].fp ? 1 : 0,
                      g_streams[slot].mp3_st ? 1 : 0,
                      (unsigned)g_streams[slot].audio_fmt, (unsigned)g_streams[slot].rate,
                      (unsigned)g_streams[slot].channels, (unsigned)g_streams[slot].data_size);
        }
    } else if (!strcmp(name, "_AIL_close_stream@4")) {
        mss_lock();
        MssStream *s = get_stream(a[0]);
        if (s) {
            s->status = MSS_SMP_STOPPED;
            if (s->fp) mss_safe_fclose_locked(&s->fp);
            stream_free_mp3(s);
            s->used = 0;
        }
        mss_unlock();
    } else if (!strcmp(name, "_AIL_start_stream@4")) {
        mss_lock();
        MssStream *s = get_stream(a[0]);
        if (s) s->status = MSS_SMP_PLAYING;
        mss_unlock();
    } else if (!strcmp(name, "_AIL_pause_stream@8")) {
        mss_lock();
        MssStream *s = get_stream(a[0]);
        if (s) s->status = a[1] ? MSS_SMP_STOPPED : MSS_SMP_PLAYING;
        mss_unlock();
    } else if (!strcmp(name, "_AIL_set_stream_loop_count@8")) {
        mss_lock();
        MssStream *s = get_stream(a[0]);
        if (s) s->loop_count = (int32_t)a[1];
        mss_unlock();
    } else if (!strcmp(name, "_AIL_set_stream_volume_pan@12")) {
        mss_lock();
        MssStream *s = get_stream(a[0]);
        if (s) {
            float g = decode_mss_01(a[1]);
            s->vol_l = s->vol_r = g;
        }
        mss_unlock();
    } else if (!strcmp(name, "_AIL_set_stream_volume@8")) {
        mss_lock();
        MssStream *s = get_stream(a[0]);
        if (s) {
            float g = decode_mss_01(a[1]);
            s->vol_l = s->vol_r = g;
        }
        mss_unlock();
    } else if (!strcmp(name, "_AIL_set_stream_volume_levels@12")) {
        mss_lock();
        MssStream *s = get_stream(a[0]);
        if (s) {
            s->vol_l = decode_mss_01(a[1]);
            s->vol_r = decode_mss_01(a[2]);
        }
        mss_unlock();
    } else if (!strcmp(name, "_AIL_stream_status@4")) {
        MssStream *s = get_stream(a[0]);
        r = s ? s->status : MSS_SMP_DONE;
    } else {
        static uint32_t s_unh_hashes[48];
        static uint32_t s_unhandled_log = 0u;
        uint32_t fh = 2166136261u;
        for (const char *p = name; *p; p++) fh = (fh ^ (uint8_t)*p) * 16777619u;
        int seen = 0;
        for (uint32_t k = 0u; k < s_unhandled_log; k++) {
            if (s_unh_hashes[k] == fh) { seen = 1; break; }
        }
        if (!seen && s_unhandled_log < 48u) {
            s_unh_hashes[s_unhandled_log++] = fh;
            igi2_logf("MSS", "UNHANDLED %s", name);
        }
        return 0;
    }

    if (out_eax) *out_eax = r;
    *io_esp += 4u + arg_bytes;
    return 1;
}
