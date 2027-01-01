#define _DEFAULT_SOURCE 1
/*
 * platform/ps3/ps3_rsx.c
 * Direct RSX 720p Triple-Buffered Hardware Renderer for I.G.I.-2: Covert Strike (PS3)
 *
 * Includes:
 *   - Triple-buffered 1280x720 X8R8G8B8 + Z24S8 VRAM surfaces (NV47 pitch=64 on MRT1..3)
 *   - Real NV40 Cg Vertex + Fragment Shaders (igi2_shaders.h)
 *   - 8 MB Persistent RSX VRAM Vertex Ring Buffer (triple-sliced, zero per-draw malloc)
 *   - Unified 2D RHW (HUD/Menus/Cutscenes) + 3D MVP (World/Weapons) pipeline
 *   - 1x1 White VRAM fallback texture for untextured draws
 *   - Exact A,R,G,B GCM_TEXTURE_REMAP (no purple/green menus) + DXT1/3/5 + NPOT CLAMP
 *   - Deferred SafeTexFree queue (zero rsxFinish console hangs), DepthAlwaysFix, NegWClip
 *   - Built-in FPS + Dark-Triangle / NaN / Zero-MVP / Bad-Texture Glitch Detector
 */

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <stdio.h>
#include <math.h>
#include <unistd.h>
#include <rsx/rsx.h>
#include <sysutil/video.h>
#include <sysutil/sysutil.h>
#include "igi2_shaders.h"

/* ---- External Platform & D3D8 Shim Bridge ---- */
extern void     ps3_poll_input(void);
extern void     dinput8_on_present(void);
extern uint32_t ps3_get_ticks_ms(void);
extern void     igi2_logf(const char *tag, const char *fmt, ...);

#define D3D8_MAX_TEXTURES 4096
#define D3D8_MAX_STAGES   8
#define D3D8_MAX_RS       256
#define D3D8_MAX_TSS      32

#define D3DFMT_DXT1       0x31545844u
#define D3DFMT_DXT3       0x33545844u
#define D3DFMT_DXT5       0x35545844u

#define D3DRS_ZENABLE          7u
#define D3DRS_ZWRITEENABLE     14u
#define D3DRS_ALPHATESTENABLE  15u
#define D3DRS_SRCBLEND         19u
#define D3DRS_DESTBLEND        20u
#define D3DRS_CULLMODE         22u
#define D3DRS_ZFUNC            23u
#define D3DRS_ALPHAREF         24u
#define D3DRS_ALPHAFUNC        25u
#define D3DRS_ALPHABLENDENABLE 27u
#define D3DRS_TEXTUREFACTOR    60u
#define D3DRS_LIGHTING         137u
#define D3DRS_AMBIENT          139u

/* RSX hardware constants (avoid SDK header macro drift) */
#define RSX_VTX_F32            2u   /* GCM_VERTEX_DATA_TYPE_F32 */
#define RSX_VTX_U8             4u   /* GCM_VERTEX_DATA_TYPE_U8 (normalized 0..1) */
#define RSX_PRIM_TRIANGLES     5u   /* GCM_TYPE_TRIANGLES */
#define RSX_PRIM_TRI_STRIP     6u   /* GCM_TYPE_TRIANGLE_STRIP */
#define RSX_PRIM_TRI_FAN       7u   /* GCM_TYPE_TRIANGLE_FAN */
#define RSX_TEX_LINEAR         2u   /* GCM_TEXTURE_LINEAR */
#define RSX_TEX_CONV_QUINCUNX  1u   /* GCM_TEXTURE_CONVOLUTION_QUINCUNX */
#define RSX_TEX_WRAP_REPEAT    1u   /* GCM_TEXTURE_REPEAT */
#define RSX_TEX_WRAP_CLAMP     3u   /* GCM_TEXTURE_CLAMP_TO_EDGE */
#define RSX_INVALIDATE_TEX     1u   /* GCM_INVALIDATE_TEXTURE */

typedef struct D3D8Vert {
    float    px, py, pz, rhw;
    float    nx, ny, nz;
    uint32_t diffuse;
    uint32_t specular;
    float    u0, v0;
    float    u1, v1;
    uint8_t  is_rhw;
    uint8_t  has_normal;
    uint8_t  has_diffuse;
    uint8_t  tex_count;
} D3D8Vert;

typedef struct D3D8StateSnapshot {
    uint32_t rs[D3D8_MAX_RS];
    uint32_t tss[D3D8_MAX_STAGES][D3D8_MAX_TSS];
    int32_t  bound_tex[D3D8_MAX_STAGES];
    float    mat_world[16];
    float    mat_view[16];
    float    mat_proj[16];
    float    mat_mvp[16];
    uint32_t vp_x, vp_y, vp_w, vp_h;
    float    vp_minz, vp_maxz;
    uint32_t backbuf_w, backbuf_h;
} D3D8StateSnapshot;

typedef struct D3D8BackendOps {
    void (*on_init)(uint32_t width, uint32_t height);
    void (*on_clear)(uint32_t flags, uint32_t argb, float z, uint32_t stencil);
    void (*on_present)(void);
    void (*on_tex_upload)(int32_t tex_id, uint32_t level, uint32_t w, uint32_t h,
                          uint32_t d3dfmt, const void *pixels, uint32_t byte_size, int is_argb8888);
    void (*on_tex_destroy)(int32_t tex_id);
    void (*on_draw)(uint32_t prim_type, const D3D8Vert *verts, uint32_t num_verts,
                    const uint16_t *indices, uint32_t num_indices,
                    const D3D8StateSnapshot *state);
} D3D8BackendOps;

extern void d3d8_register_backend(const D3D8BackendOps *ops);

/* ---- RSX Display, Shaders & 8 MB Vertex Ring Buffer ---- */
#define RSX_NUM_BUFS       3
#define RSX_WIDTH          1280u
#define RSX_HEIGHT         720u
#define RSX_VRING_BYTES    (16u * 1024u * 1024u) /* v83: 16MB prevents mid-frame wrap flashes */
#define RSX_DEFER_FREE_MAX 2048u

typedef struct {
    float    x, y, z, w;
    uint32_t rgba;      /* Big-endian [R,G,B,A] for RSX_VTX_U8 (normalized) */
    float    u, v;
    float    u1, v1;
} RsxGpuVert; /* 36 bytes (-25% VRAM ring bandwidth) */

typedef struct {
    int        used;
    void      *vram_ptr;
    u32        vram_offset;
    u32        width, height, pitch;
    u32        d3dfmt;
    u32        byte_size;
    uint64_t   last_hash;
    u32        sample_argb;
    u32        alpha_nz;
    gcmTexture gcm_tex;
} RsxTex;

typedef struct {
    void *ptr;
    u32   retire_frame;
} RsxDeferFree;

static gcmContextData *g_ctx = NULL;
static void           *g_host_mem = NULL;
static void           *g_color_buf[RSX_NUM_BUFS];
static u32             g_color_off[RSX_NUM_BUFS];
static u32             g_color_pitch = RSX_WIDTH * 4u;
static void           *g_depth_buf = NULL;
static u32             g_depth_off = 0;
static u32             g_depth_pitch = RSX_WIDTH * 4u;
static u8              g_cur_buf = 0;
static int             g_rsx_ready = 0;
static u32             g_frame_count = 0;
static u32             g_negw_clips = 0;
static RsxTex          g_rsx_texs[D3D8_MAX_TEXTURES];
static RsxDeferFree    g_defer_free[RSX_DEFER_FREE_MAX];

/* Shaders, 1x1 White Texture & Dynamic VRAM Vertex Ring */
static rsxVertexProgram   *g_vp = NULL;
static void               *g_vp_ucode = NULL;
static rsxFragmentProgram *g_fp = NULL;
static void               *g_fp_vram = NULL;
static u32                 g_fp_offset = 0;
static rsxFragmentProgram *g_fp2x = NULL;
static void               *g_fp2x_vram = NULL;
static u32                 g_fp2x_offset = 0;
static int                 g_fp2x_is_real = 0;
static rsxFragmentProgram *g_fp4x = NULL;
static void               *g_fp4x_vram = NULL;
static u32                 g_fp4x_offset = 0;
static int                 g_fp4x_is_real = 0;
static int                 g_c_fp_mode = -1;
static int                 g_shaders_ready = 0;

static void               *g_vring_ptr = NULL;
static u32                 g_vring_off = 0;
static u32                 g_vring_cursor = 0;

static int                 g_st_cache_valid = 0;
static u32                 g_c_zen, g_c_zwr, g_c_zfn, g_c_blen, g_c_sf, g_c_df, g_c_aten, g_c_afn, g_c_aref, g_c_cull_en, g_c_cull_face;
static const gcmTexture   *g_c_tex0 = NULL;
static const gcmTexture   *g_c_tex1 = NULL;
static u8                  g_c_min0 = 0xFFu, g_c_mag0 = 0xFFu, g_c_wu0 = 0xFFu, g_c_wv0 = 0xFFu;
static u8                  g_c_min1 = 0xFFu, g_c_mag1 = 0xFFu, g_c_wu1 = 0xFFu, g_c_wv1 = 0xFFu;
static uint32_t            g_f_draws_3d = 0u, g_f_draws_2d = 0u, g_f_tris = 0u, g_f_oob_idx = 0u;
static int                 g_seen_first_3d_frame = 0;

typedef struct {
    uint32_t tris, prim, cop0, carg1, carg2, cop1, aop0;
    uint32_t bl_en, sf, df, at_en, cull, z_en, z_wr, lgt, hd, cm;
    int32_t  t0, t1;
    int      use0, use1;
    float    r, g, b, a;
} Top3DRec;
#define TOP3D_MAX 8
static Top3DRec g_top3d[TOP3D_MAX];
static uint32_t g_top3d_n = 0;
static uint32_t g_f_st1_draws = 0;
static uint32_t g_f_notex_draws = 0;
static int                 g_f_logged_3d_sample = 0;
static int                 g_first_flip = 1;
#define RSX_VRING_SLICE    ((RSX_VRING_BYTES / RSX_NUM_BUFS) & ~127u)

static inline void rsx_mem_barrier(void) {
#if defined(__PPU__) || defined(__powerpc__) || defined(__powerpc64__)
    __asm__ volatile("eieio" ::: "memory");
#endif
}

static u32 g_defer_head = 0u;
static u32 g_defer_tail = 0u;

static void rsx_defer_vram_free(void *ptr) {
    if (!ptr) return;
    u32 next_tail = (g_defer_tail + 1u) & (RSX_DEFER_FREE_MAX - 1u);
    if (next_tail == g_defer_head) {
        /* v73: O(1) FIFO ring full: sync GPU once and drain cleanly */
        if (g_ctx) rsxFinish(g_ctx, 0u);
        while (g_defer_head != g_defer_tail) {
            if (g_defer_free[g_defer_head].ptr) {
                rsxFree(g_defer_free[g_defer_head].ptr);
                g_defer_free[g_defer_head].ptr = NULL;
            }
            g_defer_head = (g_defer_head + 1u) & (RSX_DEFER_FREE_MAX - 1u);
        }
        next_tail = (g_defer_tail + 1u) & (RSX_DEFER_FREE_MAX - 1u);
    }
    g_defer_free[g_defer_tail].ptr = ptr;
    g_defer_free[g_defer_tail].retire_frame = g_frame_count + 4u;
    g_defer_tail = next_tail;
}

static void rsx_pump_deferred_frees(void) {
    while (g_defer_head != g_defer_tail) {
        if (g_frame_count < g_defer_free[g_defer_head].retire_frame) break;
        if (g_defer_free[g_defer_head].ptr) {
            rsxFree(g_defer_free[g_defer_head].ptr);
            g_defer_free[g_defer_head].ptr = NULL;
        }
        g_defer_head = (g_defer_head + 1u) & (RSX_DEFER_FREE_MAX - 1u);
    }
}

static RsxTex              g_white_tex;

/* ---- FPS + Dark-Triangle / Visual Glitch Detector (zero-overhead, 2s flush) ---- */
static uint32_t g_diag_win_start_ms = 0;
static uint32_t g_diag_last_frame_ms = 0;
static uint32_t g_diag_win_frames = 0;
static uint32_t g_diag_max_frame_ms = 0;
static uint32_t g_diag_draws = 0;
static uint64_t g_diag_draw_us = 0;
static uint64_t g_diag_flip_us = 0;
extern uint64_t g_d3d8_unp_us;
extern uint64_t g_mem_stall_us;
extern uint32_t g_mem_vram_in_win;
extern uint32_t g_mem_hdd_in_win;
/* v16: Raw PPC timebase ticks (zero 64-bit divisions per draw!); converted once per 2s window */
static inline uint64_t rsx_now_us(void) {
#if defined(__powerpc__) || defined(__powerpc64__) || defined(__PPU__)
    uint64_t tb;
    __asm__ __volatile__ ("mftb %0" : "=r"(tb));
    return tb;
#else
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (uint64_t)tv.tv_sec * 1000000ULL + (uint64_t)tv.tv_usec;
#endif
}
static uint32_t g_diag_tris = 0;
static uint32_t g_diag_tex_uploads = 0;
uint32_t g_diag_tex_skipped = 0;
static int      g_tex_cache_dirty  = 0;
static uint32_t g_err_dark_tri = 0;
static uint32_t g_err_nan_vert = 0;
static uint32_t g_err_zero_mvp = 0;
static uint32_t g_err_bad_tex = 0;
static uint32_t g_err_zfix = 0;
static uint32_t g_err_blank_f = 0;
static uint32_t g_err_draw_swing = 0;
static uint32_t g_err_z_fight = 0;
static uint32_t g_frame_draws = 0;
static uint32_t g_prev_frame_draws = 0;
static int      g_had_nonempty_frame = 0;
static uint32_t g_first_glitch_mask = 0;

static uint32_t count_prims(uint32_t prim_type, uint32_t n) {
    if (prim_type == 4u) return n / 3u;
    if (prim_type == 5u || prim_type == 6u) return (n >= 3u) ? (n - 2u) : 0u;
    return 0u;
}

static int is_bad_f32(float v) {
    return isnan(v) || isinf(v);
}

static void inspect_draw_glitches(uint32_t prim_type, const D3D8Vert *verts,
                                  uint32_t num_verts, uint32_t num_indices,
                                  const D3D8StateSnapshot *st) {
    g_diag_draws++;
    g_frame_draws++;
    g_diag_tris += count_prims(prim_type, num_indices ? num_indices : num_verts);
    if (!verts[0].is_rhw && st->rs[D3DRS_ZENABLE] && !st->rs[D3DRS_ZWRITEENABLE] &&
        (st->rs[D3DRS_ZFUNC] == 3u || st->rs[D3DRS_ZFUNC] == 4u) && g_frame_draws > 1u) {
        g_err_z_fight++;
        if (!(g_first_glitch_mask & 16u)) {
            g_first_glitch_mask |= 16u;
            igi2_logf("GLITCH", "FIRST z_fight: zfunc=%u zwrite=0 tex0=%d draws=%u",
                      (unsigned)st->rs[D3DRS_ZFUNC], (int)st->bound_tex[0], (unsigned)g_frame_draws);
        }
    }

    int32_t t0 = st->bound_tex[0];
    if (t0 >= 0 && (t0 >= D3D8_MAX_TEXTURES || !g_rsx_texs[t0].used)) {
        g_err_bad_tex++;
        if (!(g_first_glitch_mask & 1u)) {
            g_first_glitch_mask |= 1u;
            igi2_logf("GLITCH", "FIRST bad_tex: stage0=%d rhw=%u draws=%u",
                      (int)t0, (unsigned)verts[0].is_rhw, (unsigned)g_diag_draws);
        }
    }

    uint32_t lighting = st->rs[D3DRS_LIGHTING];
    uint32_t ambient  = st->rs[D3DRS_AMBIENT];
    uint32_t amb_lum  = ((ambient >> 16) & 0xFFu) + ((ambient >> 8) & 0xFFu) + (ambient & 0xFFu);
    int dark_hit = 0;
    if (verts[0].has_diffuse) {
        uint32_t d = verts[0].diffuse;
        uint32_t a = (d >> 24) & 0xFFu;
        uint32_t lum = ((d >> 16) & 0xFFu) + ((d >> 8) & 0xFFu) + (d & 0xFFu);
        if (a > 0u && lum < 24u) dark_hit = 1;
    } else if (lighting && amb_lum < 24u) {
        dark_hit = 1;
    }
    if (dark_hit) {
        g_err_dark_tri++;
        if (!(g_first_glitch_mask & 2u)) {
            g_first_glitch_mask |= 2u;
            igi2_logf("GLITCH", "FIRST dark_tri: diff=0x%08X light=%u amb=0x%08X tex0=%d rhw=%u",
                      (unsigned)verts[0].diffuse, (unsigned)lighting,
                      (unsigned)ambient, (int)t0, (unsigned)verts[0].is_rhw);
        }
    }

    if (is_bad_f32(verts[0].px) || is_bad_f32(verts[0].py) || is_bad_f32(verts[0].pz)) {
        g_err_nan_vert++;
        if (!(g_first_glitch_mask & 4u)) {
            g_first_glitch_mask |= 4u;
            igi2_logf("GLITCH", "FIRST nan_vert: rhw=%u nv=%u tex0=%d",
                      (unsigned)verts[0].is_rhw, (unsigned)num_verts, (int)t0);
        }
    }
    if (!verts[0].is_rhw) {
        float sum = 0.0f;
        int bad_m = 0;
        for (int i = 0; i < 16; i++) {
            if (is_bad_f32(st->mat_mvp[i])) { bad_m = 1; break; }
            sum += fabsf(st->mat_mvp[i]);
        }
        if (bad_m) {
            g_err_nan_vert++;
        } else if (sum < 1e-6f) {
            g_err_zero_mvp++;
            if (!(g_first_glitch_mask & 8u)) {
                g_first_glitch_mask |= 8u;
                igi2_logf("GLITCH", "FIRST zero_mvp: 3D draw with all-zero MVP! nv=%u tex0=%d",
                          (unsigned)num_verts, (int)t0);
            }
        }
    }
}

/* ---- D3D8 -> RSX Enum Translators ---- */
static u32 map_cmp_func(uint32_t d3d_cmp) {
    switch (d3d_cmp) {
        case 1: return GCM_NEVER;
        case 2: return GCM_LESS;
        case 3: return GCM_EQUAL;
        case 4: return GCM_LEQUAL;
        case 5: return GCM_GREATER;
        case 6: return GCM_NOTEQUAL;
        case 7: return GCM_GEQUAL;
        default: return GCM_ALWAYS;
    }
}

static u32 map_blend_factor(uint32_t d3d_blend) {
    switch (d3d_blend) {
        case 1:  return GCM_ZERO;
        case 2:  return GCM_ONE;
        case 3:  return GCM_SRC_COLOR;
        case 4:  return GCM_ONE_MINUS_SRC_COLOR;
        case 5:  return GCM_SRC_ALPHA;
        case 6:  return GCM_ONE_MINUS_SRC_ALPHA;
        case 7:  return GCM_DST_ALPHA;
        case 8:  return GCM_ONE_MINUS_DST_ALPHA;
        case 9:  return GCM_DST_COLOR;
        case 10: return GCM_ONE_MINUS_DST_COLOR;
        case 11: return 0x0308u; /* D3DBLEND_SRCALPHASAT */
        default: return GCM_ONE;
    }
}

static void rsx_bind_render_target(u8 idx) {
    gcmSurface sf;
    memset(&sf, 0, sizeof(sf));
    sf.colorFormat      = GCM_SURFACE_X8R8G8B8;
    sf.colorTarget      = GCM_SURFACE_TARGET_0;
    sf.colorLocation[0] = GCM_LOCATION_RSX;
    sf.colorOffset[0]   = g_color_off[idx];
    sf.colorPitch[0]    = g_color_pitch;
    /* NV47 RSX hardware requires non-zero (>=64) pitch on unused MRT slots 1..3 */
    sf.colorLocation[1] = GCM_LOCATION_RSX;
    sf.colorLocation[2] = GCM_LOCATION_RSX;
    sf.colorLocation[3] = GCM_LOCATION_RSX;
    sf.colorPitch[1]    = 64u;
    sf.colorPitch[2]    = 64u;
    sf.colorPitch[3]    = 64u;
    sf.depthFormat      = GCM_SURFACE_ZETA_Z24S8;
    sf.depthLocation    = GCM_LOCATION_RSX;
    sf.depthOffset      = g_depth_off;
    sf.depthPitch       = g_depth_pitch;
    sf.type             = GCM_TF_TYPE_LINEAR;
    sf.antiAlias        = GCM_SURFACE_CENTER_1;
    sf.width            = RSX_WIDTH;
    sf.height           = RSX_HEIGHT;
    sf.x                = 0;
    sf.y                = 0;
    rsxSetSurface(g_ctx, &sf);

    const f32 scale[4]  = { (f32)RSX_WIDTH * 0.5f, -(f32)RSX_HEIGHT * 0.5f, 0.5f, 0.0f };
    const f32 offset[4] = { (f32)RSX_WIDTH * 0.5f,  (f32)RSX_HEIGHT * 0.5f, 0.5f, 0.0f };
    rsxSetViewport(g_ctx, 0, 0, RSX_WIDTH, RSX_HEIGHT, 0.0f, 1.0f, scale, offset);
    rsxSetScissor(g_ctx, 0, 0, RSX_WIDTH, RSX_HEIGHT);
    rsxSetColorMask(g_ctx, 0x01010101u); /* R|G|B|A */
    rsxSetFrontFace(g_ctx, 0x0900u);     /* GCM_FRONTFACE_CW (Direct3D CW front faces!) */
    rsxSetShadeModel(g_ctx, 0x1D01u);    /* GCM_SHADE_MODEL_SMOOTH */
    if (g_shaders_ready && g_vp && g_vp_ucode && g_fp) {
        rsxLoadVertexProgram(g_ctx, g_vp, g_vp_ucode);
        rsxLoadFragmentProgramLocation(g_ctx, g_fp, g_fp_offset, GCM_LOCATION_RSX);
        g_c_fp_mode = 0;
    }
    rsxInvalidateVertexCache(g_ctx);
    g_st_cache_valid = 0;
    g_c_tex0 = NULL;
    g_c_tex1 = NULL;
    g_c_min0 = g_c_mag0 = g_c_wu0 = g_c_wv0 = 0xFFu;
    g_c_min1 = g_c_mag1 = g_c_wu1 = g_c_wv1 = 0xFFu;
}

static void rsx_init_shaders_and_ring(void) {
    /* 1. 8 MB VRAM Vertex Ring Buffer */
    g_vring_ptr = rsxMemalign(128u, RSX_VRING_BYTES);
    if (g_vring_ptr) {
        rsxAddressToOffset(g_vring_ptr, &g_vring_off);
        g_vring_cursor = 0;
    }

    /* 2. 1x1 Pure-White Fallback Texture for untextured UI/3D draws */
    memset(&g_white_tex, 0, sizeof(g_white_tex));
    g_white_tex.vram_ptr = rsxMemalign(128u, 16u);
    if (g_white_tex.vram_ptr) {
        uint32_t *px = (uint32_t *)g_white_tex.vram_ptr;
        px[0] = 0xFFFFFFFFu;
        rsx_mem_barrier();
        rsxAddressToOffset(g_white_tex.vram_ptr, &g_white_tex.vram_offset);
        g_white_tex.gcm_tex.format    = (u8)(0x85u | 0x20u);
        g_white_tex.gcm_tex.mipmap    = 1u;
        g_white_tex.gcm_tex.dimension = 2u;
        g_white_tex.gcm_tex.cubemap   = GCM_FALSE;
        g_white_tex.gcm_tex.remap     = 0x0000AAE4u;
        g_white_tex.gcm_tex.width     = 1u;
        g_white_tex.gcm_tex.height    = 1u;
        g_white_tex.gcm_tex.depth     = 1u;
        g_white_tex.gcm_tex.location  = GCM_LOCATION_RSX;
        g_white_tex.gcm_tex.pitch     = 4u;
        g_white_tex.gcm_tex.offset    = g_white_tex.vram_offset;
        g_white_tex.used = 1;
    }

    /* 3. Load Cg Vertex & Fragment Shaders */
    u32 vp_size = 0, fp_size = 0;
    void *fp_ucode = NULL;
    g_vp = (rsxVertexProgram *)(void *)igi2_vp_vpo;
    g_fp = (rsxFragmentProgram *)(void *)igi2_fp_fpo;
    rsxVertexProgramGetUCode(g_vp, &g_vp_ucode, &vp_size);
    rsxFragmentProgramGetUCode(g_fp, &fp_ucode, &fp_size);

    if (g_vp_ucode && fp_ucode && fp_size > 0u) {
        g_fp_vram = rsxMemalign(64u, fp_size);
        if (g_fp_vram) {
            memcpy(g_fp_vram, fp_ucode, fp_size);
            rsx_mem_barrier();
            rsxAddressToOffset(g_fp_vram, &g_fp_offset);
            g_shaders_ready = 1;
            const u32 *fw = (const u32 *)fp_ucode;
            u32 w0 = (fp_size >= 4u)  ? fw[0] : 0u;
            u32 w1 = (fp_size >= 8u)  ? fw[1] : 0u;
            u32 w2 = (fp_size >= 12u) ? fw[2] : 0u;
            u32 w3 = (fp_size >= 16u) ? fw[3] : 0u;
            u32 w4 = (fp_size >= 20u) ? fw[4] : 0u;
            u32 w5 = (fp_size >= 24u) ? fw[5] : 0u;
            u32 w6 = (fp_size >= 28u) ? fw[6] : 0u;
            u32 w7 = (fp_size >= 32u) ? fw[7] : 0u;
            u32 fp2x_size = 0;
            void *fp2x_ucode = NULL;
            g_fp2x = (rsxFragmentProgram *)(void *)igi2_fp2x_fpo;
            rsxFragmentProgramGetUCode(g_fp2x, &fp2x_ucode, &fp2x_size);
            if (fp2x_ucode && fp2x_size > 0u) {
                g_fp2x_vram = rsxMemalign(64u, fp2x_size);
                if (g_fp2x_vram) {
                    memcpy(g_fp2x_vram, fp2x_ucode, fp2x_size);
                    rsx_mem_barrier();
                    rsxAddressToOffset(g_fp2x_vram, &g_fp2x_offset);
                    g_fp2x_is_real = (fp2x_size > fp_size) ? 1 : 0;
                } else {
                    g_fp2x = NULL;
                    g_fp2x_is_real = 0;
                }
            } else {
                g_fp2x = NULL;
            }
            u32 fp4x_size = 0;
            void *fp4x_ucode = NULL;
            g_fp4x = (rsxFragmentProgram *)(void *)igi2_fp4x_fpo;
            rsxFragmentProgramGetUCode(g_fp4x, &fp4x_ucode, &fp4x_size);
            if (fp4x_ucode && fp4x_size > 0u) {
                g_fp4x_vram = rsxMemalign(64u, fp4x_size);
                if (g_fp4x_vram) {
                    memcpy(g_fp4x_vram, fp4x_ucode, fp4x_size);
                    rsx_mem_barrier();
                    rsxAddressToOffset(g_fp4x_vram, &g_fp4x_offset);
                    g_fp4x_is_real = (fp4x_size > fp_size && (!fp2x_ucode || fp4x_size != fp2x_size || memcmp(fp4x_ucode, fp2x_ucode, fp4x_size) != 0)) ? 1 : 0;
                } else {
                    g_fp4x = NULL;
                    g_fp4x_is_real = 0;
                }
            } else {
                g_fp4x = NULL;
            }
            igi2_logf("RSX", "Shaders loaded OK (vp=%uB fp=%uB fp2x=%uB(r=%d) fp4x=%uB(r=%d) vring=8MB fp0=%08X %08X %08X %08X fp1=%08X %08X %08X %08X)",
                      (unsigned)vp_size, (unsigned)fp_size, (unsigned)(g_fp2x ? fp2x_size : 0u), g_fp2x_is_real,
                      (unsigned)(g_fp4x ? fp4x_size : 0u), g_fp4x_is_real,
                      (unsigned)w0, (unsigned)w1, (unsigned)w2, (unsigned)w3,
                      (unsigned)w4, (unsigned)w5, (unsigned)w6, (unsigned)w7);
        }
    }
}

/* ---- Vertex Pack (Hoisted per-draw context -> Clip-Space 36B RsxGpuVert) ---- */
typedef struct {
    const float *m;
    int      color_mode;
    int      lit_amb;
    int      use_u1_0;
    int      use_u1_1;
    uint32_t tf_rgba;
    uint32_t amb_rgba;
    uint32_t diff_floor;
    int      scale_2x;
} RsxPackCtx;

static inline uint32_t rgba_lift_floor(uint32_t rgba, uint32_t fl) {
    uint32_t inv = 255u - fl;
    uint32_t tr = ((rgba >> 24) & 0xFFu) * inv + 128u;
    uint32_t tg = ((rgba >> 16) & 0xFFu) * inv + 128u;
    uint32_t tb = ((rgba >>  8) & 0xFFu) * inv + 128u;
    uint32_t r = fl + ((tr + (tr >> 8)) >> 8);
    uint32_t g = fl + ((tg + (tg >> 8)) >> 8);
    uint32_t b = fl + ((tb + (tb >> 8)) >> 8);
    return (r << 24) | (g << 16) | (b << 8) | (rgba & 0xFFu);
}

static inline uint32_t argb_to_be_rgba(uint32_t d) {
    /* D3D8 ARGB8888 (0xAARRGGBB) -> BE memory [R,G,B,A] (0xRRGGBBAA) in 1 rotate */
    return (d << 8) | (d >> 24);
}

static inline uint32_t rgba_scale_2x(uint32_t rgba) {
    uint32_t r = ((rgba >> 24) & 0xFFu) << 1; if (r > 255u) r = 255u;
    uint32_t g = ((rgba >> 16) & 0xFFu) << 1; if (g > 255u) g = 255u;
    uint32_t b = ((rgba >>  8) & 0xFFu) << 1; if (b > 255u) b = 255u;
    return (r << 24) | (g << 16) | (b << 8) | (rgba & 0xFFu);
}

static inline void pack_ctx_init(RsxPackCtx *ctx, const D3D8StateSnapshot *st,
                                 int color_mode, int want_2x, int want_4x) {
    ctx->m          = st->mat_mvp;
    ctx->color_mode = color_mode;
    ctx->lit_amb    = (st->rs[D3DRS_LIGHTING] != 0u) ? 1 : 0;
    ctx->use_u1_0   = ((st->tss[0][11] & 0x0Fu) == 1u) ? 1 : 0;
    ctx->use_u1_1   = ((st->tss[1][11] & 0x0Fu) == 1u) ? 1 : 0;
    ctx->tf_rgba    = argb_to_be_rgba(st->rs[D3DRS_TEXTUREFACTOR]);
    uint32_t amb    = st->rs[D3DRS_AMBIENT];
    /* v81: Balanced night/warehouse dark-lift (56u amb, 52u diff_floor for non-additive 3D)
     * Fixes Mission 1 amb=0x000E192D (14,25,45) TV black-crush without v70's 140/104 white fog! */
    uint32_t ar     = 56u + ((((amb >> 16) & 0xFFu) * 199u + 127u) / 255u);
    uint32_t ag     = 56u + ((((amb >>  8) & 0xFFu) * 199u + 127u) / 255u);
    uint32_t ab     = 56u + ((( amb        & 0xFFu) * 199u + 127u) / 255u);
    ctx->amb_rgba   = (ar << 24) | (ag << 16) | (ab << 8) | 0xFFu;
    int is_add      = (st->rs[D3DRS_ALPHABLENDENABLE] != 0u && st->rs[D3DRS_DESTBLEND] == 2u);
    /* v83: Exclude multiplicative lightmap pass bl=1(9,3) from diff_floor (stops shadow wash-out & flash) */
    int is_mul      = (st->rs[D3DRS_ALPHABLENDENABLE] != 0u &&
                       (st->rs[D3DRS_SRCBLEND] == 9u || st->rs[D3DRS_DESTBLEND] == 3u));
    ctx->diff_floor = (!is_add && !is_mul) ? 52u : 0u;
    ctx->scale_2x   = ((want_2x && !g_fp2x_is_real) || (want_4x && !g_fp4x_is_real && g_fp2x_is_real)) ? 1 : 0;
}

static inline void pack_vertex(RsxGpuVert *dst, const D3D8Vert *src, const RsxPackCtx *ctx) {
    if (src->is_rhw == 2u) {
        dst->x = src->px;
        dst->y = src->py;
        dst->z = src->pz * 2.0f - src->rhw;
        dst->w = src->rhw;
    } else if (src->is_rhw == 0u) {
        const float *m = ctx->m;
        float x = src->px, y = src->py, z = src->pz;
        float cx = x * m[0] + y * m[4] + z * m[8]  + m[12];
        float cy = x * m[1] + y * m[5] + z * m[9]  + m[13];
        float cz = x * m[2] + y * m[6] + z * m[10] + m[14];
        float cw = x * m[3] + y * m[7] + z * m[11] + m[15];
        dst->x = cx;
        dst->y = cy;
        dst->z = cz * 2.0f - cw;
        dst->w = cw;
    } else {
        dst->x = src->px * (2.0f / (float)RSX_WIDTH) - 1.0f;
        dst->y = 1.0f - src->py * (2.0f / (float)RSX_HEIGHT);
        dst->z = src->pz * 2.0f - 1.0f;
        dst->w = 1.0f;
    }

    uint32_t rgba;
    if (ctx->color_mode == 1) {
        rgba = src->has_diffuse ? (0xFFFFFF00u | ((src->diffuse >> 24) & 0xFFu)) : 0xFFFFFFFFu;
    } else if (ctx->color_mode == 2) {
        rgba = ctx->tf_rgba;
    } else if (src->has_diffuse) {
        rgba = argb_to_be_rgba(src->diffuse);
        if (src->is_rhw != 1u && ctx->diff_floor) rgba = rgba_lift_floor(rgba, ctx->diff_floor);
    } else if (src->is_rhw != 1u && ctx->lit_amb) {
        rgba = ctx->amb_rgba;
    } else {
        rgba = 0xFFFFFFFFu;
    }
    if (ctx->scale_2x) rgba = rgba_scale_2x(rgba);
    dst->rgba = rgba;
    dst->u  = ctx->use_u1_0 ? src->u1 : src->u0;
    dst->v  = ctx->use_u1_0 ? src->v1 : src->v0;
    dst->u1 = ctx->use_u1_1 ? src->u1 : src->u0;
    dst->v1 = ctx->use_u1_1 ? src->v1 : src->v0;
}

/* ---- Backend Callbacks ---- */
static void rsx_on_init(uint32_t width, uint32_t height) {
    (void)width; (void)height;
    if (g_rsx_ready) return;
    memset(g_rsx_texs, 0, sizeof(g_rsx_texs));
    memset(g_defer_free, 0, sizeof(g_defer_free));

    /* Step 1: Initialize RSX context FIRST (PSL1GHT rsx.h init sequence) */
    g_host_mem = malloc(0x100000u + 0x100000u);
    if (!g_host_mem) {
        igi2_logf("RSX", "ERROR: malloc(2MB) for RSX host mem failed!");
        return;
    }
    uintptr_t aligned = ((uintptr_t)g_host_mem + 0xFFFFFu) & ~(uintptr_t)0xFFFFFu;
    if (rsxInit(&g_ctx, 0x10000u, 0x100000u, (void *)aligned) != 0 || !g_ctx) {
        igi2_logf("RSX", "ERROR: rsxInit failed!");
        return;
    }

    /* Step 2: Configure 720p XRGB video output */
    videoConfiguration vcfg;
    memset(&vcfg, 0, sizeof(vcfg));
    vcfg.resolution = VIDEO_RESOLUTION_720;
    vcfg.format     = VIDEO_BUFFER_FORMAT_XRGB;
    vcfg.aspect     = VIDEO_ASPECT_16_9;
    vcfg.pitch      = g_color_pitch;
    videoConfigure(0, &vcfg, NULL, 0);

    gcmSetFlipMode(GCM_FLIP_VSYNC);

    /* Step 3: Allocate triple-buffered color + depth buffers in VRAM */
    u32 color_sz = g_color_pitch * RSX_HEIGHT;
    for (u8 i = 0; i < RSX_NUM_BUFS; i++) {
        g_color_buf[i] = rsxMemalign(64u, color_sz);
        if (g_color_buf[i]) {
            memset(g_color_buf[i], 0, color_sz);
            rsx_mem_barrier();
            rsxAddressToOffset(g_color_buf[i], &g_color_off[i]);
            s32 drc = gcmSetDisplayBuffer(i, g_color_off[i], g_color_pitch, RSX_WIDTH, RSX_HEIGHT);
            if (drc != 0) {
                igi2_logf("RSX", "WARN: gcmSetDisplayBuffer(%u) rc=%d", (unsigned)i, (int)drc);
            }
        }
    }
    g_depth_buf = rsxMemalign(64u, g_depth_pitch * RSX_HEIGHT);
    rsxAddressToOffset(g_depth_buf, &g_depth_off);

    /* Step 4: Load shaders & ring, bind initial surface, reset flip status */
    rsx_init_shaders_and_ring();
    g_cur_buf = 0;
    rsx_bind_render_target(g_cur_buf);
    gcmResetFlipStatus();
    g_rsx_ready = 1;
    igi2_logf("RSX", "Initialized 1280x720 TripleBuf RSX backend (v93 NoFreeze-Drop581B/5506 + 2xKD-HLE-5BA0A0/5BA5A0 + 65ms + FireFixV2)");
}

/* v84: Defer gcmSetWaitFlip + RT bind until first clear/draw of next frame so PPU
 * game sim, input, and D3D8 vertex unpack overlap the pending VSync flip in parallel. */
static int g_need_wait_flip = 0;
static inline void rsx_ensure_frame_ready(void) {
    if (__builtin_expect(g_need_wait_flip, 0)) {
        gcmSetWaitFlip(g_ctx);
        rsx_bind_render_target(g_cur_buf);
        g_need_wait_flip = 0;
    }
}

static void rsx_on_clear(uint32_t flags, uint32_t argb, float z, uint32_t stencil) {
    if (!g_rsx_ready) return;
    rsx_ensure_frame_ready();
    u32 mask = 0;
    if (flags & 1u) {
        rsxSetClearColor(g_ctx, argb);
        mask |= GCM_CLEAR_R | GCM_CLEAR_G | GCM_CLEAR_B | GCM_CLEAR_A;
    }
    if (flags & 2u) {
        u32 zi = (u32)(z * 16777215.0f);
        if (zi > 0xFFFFFFu) zi = 0xFFFFFFu;
        rsxSetClearDepthStencil(g_ctx, (zi << 8) | (stencil & 0xFFu));
        mask |= GCM_CLEAR_Z;
    }
    if (flags & 4u) mask |= GCM_CLEAR_S;
    if (mask) {
        /* RSX ClearSurface respects DepthWriteEnable & ColorMask; force ON so 2D UI zwrite=0 never blocks Z clear! */
        rsxSetColorMask(g_ctx, 0x01010101u);
        if (mask & GCM_CLEAR_Z) {
            rsxSetDepthWriteEnable(g_ctx, GCM_TRUE);
            g_c_zwr = GCM_TRUE;
        }
        rsxClearSurface(g_ctx, mask);
    }
}

static uint64_t rsx_hash_bytes(const void *data, uint32_t n) {
    uint64_t h = 14695981039346656037ULL;
    const uint8_t *p = (const uint8_t *)data;
    uint32_t i = 0u;
    if ((((uintptr_t)p) & 3u) == 0u) {
        const uint32_t *w = (const uint32_t *)data;
        uint32_t nw = n >> 2;
        for (uint32_t k = 0u; k < nw; k++) {
            h ^= (uint64_t)w[k];
            h *= 1099511628211ULL;
        }
        i = nw << 2;
    }
    for (; i < n; i++) {
        h ^= (uint64_t)p[i];
        h *= 1099511628211ULL;
    }
    return h;
}

static void rsx_on_tex_upload(int32_t tex_id, uint32_t level, uint32_t w, uint32_t h,
                              uint32_t d3dfmt, const void *pixels, uint32_t byte_size, int is_argb8888) {
    (void)is_argb8888;
    if (!g_rsx_ready || tex_id < 0 || tex_id >= D3D8_MAX_TEXTURES || level != 0u) return;
    if (!pixels || byte_size == 0u) return;

    RsxTex *rt = &g_rsx_texs[tex_id];
    uint64_t h64 = 0ULL;
    if (rt->used && rt->vram_ptr && rt->width == w && rt->height == h &&
        rt->d3dfmt == d3dfmt && rt->byte_size == byte_size) {
        h64 = rsx_hash_bytes(pixels, byte_size);
        if (rt->last_hash != 0ULL && h64 == rt->last_hash) {
            g_diag_tex_skipped++;
            return;
        }
    }
    if (rt->used && rt->vram_ptr) {
        rsx_defer_vram_free(rt->vram_ptr);
        rt->vram_ptr = NULL;
    }

    int is_dxt = (d3dfmt == D3DFMT_DXT1 || d3dfmt == D3DFMT_DXT3 || d3dfmt == D3DFMT_DXT5);
    int use_16 = 0; /* v75: keep full 32-bit A8R8G8B8 (no 4-bit banding/blocky alpha) */
    u8 gcm_fmt = (u8)(0x85u | 0x20u);
    u32 pitch  = w * 4u;
    if (d3dfmt == D3DFMT_DXT1) {
        gcm_fmt = (u8)(0x86u | 0x20u);
        pitch = ((w + 3u) >> 2) * 8u;
    } else if (d3dfmt == D3DFMT_DXT3) {
        gcm_fmt = (u8)(0x87u | 0x20u);
        pitch = ((w + 3u) >> 2) * 16u;
    } else if (d3dfmt == D3DFMT_DXT5) {
        gcm_fmt = (u8)(0x88u | 0x20u);
        pitch = ((w + 3u) >> 2) * 16u;
    } else if (use_16) {
        gcm_fmt = (u8)(0x83u | 0x20u); /* GCM_TEXTURE_A4R4G4B4 linear: 50% VRAM! */
        pitch = w * 2u;
    }

    uint32_t alloc_sz = use_16 ? (w * h * 2u) : byte_size;
    rt->vram_ptr = rsxMemalign(128u, alloc_sz);
    if (!rt->vram_ptr) return;
    if (use_16) {
        const uint32_t *sp = (const uint32_t *)pixels;
        uint16_t *dp = (uint16_t *)rt->vram_ptr;
        uint32_t np = w * h;
        for (uint32_t i = 0u; i < np; i++) {
            uint32_t c = sp[i];
            uint32_t a = ((c >> 24) & 0xFFu) + 8u; if (a > 255u) a = 255u;
            uint32_t r = ((c >> 16) & 0xFFu) + 8u; if (r > 255u) r = 255u;
            uint32_t g = ((c >>  8) & 0xFFu) + 8u; if (g > 255u) g = 255u;
            uint32_t b = ( c        & 0xFFu) + 8u; if (b > 255u) b = 255u;
            dp[i] = (uint16_t)(((a & 0xF0u) << 8) | ((r & 0xF0u) << 4) |
                               (g & 0xF0u) | (b >> 4));
        }
    } else {
        memcpy(rt->vram_ptr, pixels, byte_size);
    }
    rsx_mem_barrier();
    rsxAddressToOffset(rt->vram_ptr, &rt->vram_offset);

    memset(&rt->gcm_tex, 0, sizeof(rt->gcm_tex));
    rt->gcm_tex.format    = gcm_fmt;
    rt->gcm_tex.mipmap    = 1u;
    rt->gcm_tex.dimension = 2u;
    rt->gcm_tex.cubemap   = GCM_FALSE;
    rt->gcm_tex.remap     = 0x0000AAE4u; /* Identity A,R,G,B remap */
    rt->gcm_tex.width     = (u16)w;
    rt->gcm_tex.height    = (u16)h;
    rt->gcm_tex.depth     = 1u;
    rt->gcm_tex.location  = GCM_LOCATION_RSX;
    rt->gcm_tex.pitch     = pitch;
    rt->gcm_tex.offset    = rt->vram_offset;
    rt->width  = w;
    rt->height = h;
    rt->pitch  = pitch;
    rt->d3dfmt    = d3dfmt;
    rt->byte_size = byte_size;
    rt->last_hash = (h64 != 0ULL) ? h64 : rsx_hash_bytes(pixels, byte_size);
    rt->used      = 1;
    rt->sample_argb = 0u;
    rt->alpha_nz = 256u;
    if (g_frame_count <= 300u && d3dfmt != D3DFMT_DXT1 && d3dfmt != D3DFMT_DXT3 && d3dfmt != D3DFMT_DXT5 && w > 0u && h > 0u) {
        const uint32_t *px = (const uint32_t *)pixels;
        uint32_t npix = w * h;
        rt->sample_argb = px[(h / 2u) * w + (w / 2u)];
        rt->alpha_nz = 0u;
        uint32_t step = (npix > 256u) ? (npix / 256u) : 1u;
        for (uint32_t i = 0; i < npix; i += step) {
            if ((px[i] >> 24) > 8u) rt->alpha_nz++;
        }
    }
    g_diag_tex_uploads++;
    if (g_diag_tex_uploads == 1u && w > 0u && h > 0u && d3dfmt != D3DFMT_DXT1 && d3dfmt != D3DFMT_DXT3 && d3dfmt != D3DFMT_DXT5) {
        const uint32_t *px = (const uint32_t *)pixels;
        uint32_t cpx = px[(h / 2u) * w + (w / 2u)];
        igi2_logf("RSX", "FIRST_TEX_UPLOAD: id=%d %ux%u fmt=0x%X pitch=%u center_argb=0x%08X",
                  (int)tex_id, (unsigned)w, (unsigned)h, (unsigned)d3dfmt, (unsigned)pitch, (unsigned)cpx);
    }
    g_tex_cache_dirty = 1;
    g_c_tex0 = NULL;
    g_c_tex1 = NULL;
    g_c_min0 = g_c_mag0 = g_c_wu0 = g_c_wv0 = 0xFFu;
    g_c_min1 = g_c_mag1 = g_c_wu1 = g_c_wv1 = 0xFFu;
}

static void rsx_on_tex_destroy(int32_t tex_id) {
    if (!g_rsx_ready || tex_id < 0 || tex_id >= D3D8_MAX_TEXTURES) return;
    RsxTex *rt = &g_rsx_texs[tex_id];
    if (rt->used && rt->vram_ptr) {
        rsx_defer_vram_free(rt->vram_ptr);
        rt->vram_ptr = NULL;
    }
    rt->used = 0;
}

static void rsx_on_draw(uint32_t prim_type, const D3D8Vert *verts, uint32_t num_verts,
                        const uint16_t *indices, uint32_t num_indices,
                        const D3D8StateSnapshot *st) {
    if (!g_rsx_ready || !verts || num_verts == 0u || !st) return;
    rsx_ensure_frame_ready();
    uint64_t draw_t0 = rsx_now_us();
    /* Skip mirrored planar water reflection pass (uses ClipPlane + CW culling without stencil mask) */
    if (!verts[0].is_rhw && st->rs[152u] != 0u && st->rs[D3DRS_CULLMODE] == 2u) return;

    u32 z_en = (st->rs[D3DRS_ZENABLE] != 0u) ? GCM_TRUE : GCM_FALSE;
    u32 z_wr = (st->rs[D3DRS_ZWRITEENABLE] != 0u) ? GCM_TRUE : GCM_FALSE;
    u32 z_fn = map_cmp_func(st->rs[D3DRS_ZFUNC]);
    /* v83: Per D3D8 spec, ZENABLE=0 disables both depth test AND depth write (fixes zfix=266 warehouse Z corruption!) */
    if (!z_en && z_wr) {
        z_wr = GCM_FALSE;
        g_err_zfix++;
    }
    int need_zbias = (!verts[0].is_rhw && z_en && !z_wr &&
                      (st->rs[D3DRS_ZFUNC] == 3u || st->rs[D3DRS_ZFUNC] == 4u)) ? 1 : 0;

    u32 bl_en = (st->rs[D3DRS_ALPHABLENDENABLE] != 0u) ? GCM_TRUE : GCM_FALSE;
    u32 sf = bl_en ? map_blend_factor(st->rs[D3DRS_SRCBLEND]) : 0u;
    u32 df = bl_en ? map_blend_factor(st->rs[D3DRS_DESTBLEND]) : 0u;

    u32 at_en = (st->rs[D3DRS_ALPHATESTENABLE] != 0u) ? GCM_TRUE : GCM_FALSE;
    u32 afn   = at_en ? map_cmp_func(st->rs[D3DRS_ALPHAFUNC]) : 0u;
    u32 aref  = at_en ? (st->rs[D3DRS_ALPHAREF] & 0xFFu) : 0u;

    uint32_t cull = st->rs[D3DRS_CULLMODE];
    u32 cull_en   = (verts[0].is_rhw == 1u || cull == 1u) ? GCM_FALSE : GCM_TRUE;
    u32 cull_face = (cull == 2u) ? 0x0404u : 0x0405u;

    if (!g_st_cache_valid || z_en != g_c_zen) { rsxSetDepthTestEnable(g_ctx, z_en); g_c_zen = z_en; }
    if (!g_st_cache_valid || z_wr != g_c_zwr) { rsxSetDepthWriteEnable(g_ctx, z_wr); g_c_zwr = z_wr; }
    if (!g_st_cache_valid || z_fn != g_c_zfn) { rsxSetDepthFunc(g_ctx, z_fn); g_c_zfn = z_fn; }
    static int g_c_zbias = -1;
    if (!g_st_cache_valid || need_zbias != g_c_zbias) {
        rsxSetPolygonOffsetFillEnable(g_ctx, need_zbias ? GCM_TRUE : GCM_FALSE);
        if (need_zbias) rsxSetPolygonOffset(g_ctx, -0.25f, -1.0f); /* v83: subtle bias stops wall poke-through */
        g_c_zbias = need_zbias;
    }

    if (!g_st_cache_valid || bl_en != g_c_blen) { rsxSetBlendEnable(g_ctx, bl_en); g_c_blen = bl_en; }
    if (bl_en && (!g_st_cache_valid || sf != g_c_sf || df != g_c_df)) {
        rsxSetBlendEquation(g_ctx, 0x8006u, 0x8006u); /* GCM_FUNC_ADD */
        rsxSetBlendFunc(g_ctx, sf, df, sf, df);
        g_c_sf = sf; g_c_df = df;
    }

    if (!g_st_cache_valid || at_en != g_c_aten) { rsxSetAlphaTestEnable(g_ctx, at_en); g_c_aten = at_en; }
    if (at_en && (!g_st_cache_valid || afn != g_c_afn || aref != g_c_aref)) {
        rsxSetAlphaFunc(g_ctx, afn, aref);
        g_c_afn = afn; g_c_aref = aref;
    }

    if (!g_st_cache_valid || cull_en != g_c_cull_en) { rsxSetCullFaceEnable(g_ctx, cull_en); g_c_cull_en = cull_en; }
    if (cull_en && (!g_st_cache_valid || cull_face != g_c_cull_face)) {
        rsxSetCullFace(g_ctx, cull_face);
        g_c_cull_face = cull_face;
    }
    g_st_cache_valid = 1;

    if (g_frame_count < 16u || (g_frame_draws & 63u) == 0u) {
        inspect_draw_glitches(prim_type, verts, num_verts, num_indices, st);
    } else {
        g_diag_draws++;
        g_frame_draws++;
        uint32_t cnt = num_indices ? num_indices : num_verts;
        if (prim_type == 4u) g_diag_tris += cnt / 3u;
        else if (prim_type == 5u || prim_type == 6u) g_diag_tris += (cnt >= 2u ? cnt - 2u : 0u);
    }

    if (verts[0].is_rhw == 1u) {
        for (uint32_t i = 0; i < num_verts; i++) {
            if (verts[i].rhw <= 0.0f) { g_negw_clips++; return; }
        }
    }

    if (!g_shaders_ready || !g_vring_ptr) return;

    /* Map D3D8 primitive type -> RSX primitive type */
    u32 rsx_prim = RSX_PRIM_TRIANGLES;
    if (prim_type == 5u)      rsx_prim = RSX_PRIM_TRI_STRIP;
    else if (prim_type == 6u) rsx_prim = RSX_PRIM_TRI_FAN;
    else if (prim_type != 4u) return;

    uint32_t draw_verts = indices ? num_indices : num_verts;
    if (draw_verts < 3u) return;

    int use_indexed = (indices != NULL && num_verts < draw_verts && num_verts <= 65535u) ? 1 : 0;
    u32 v_bytes = ((use_indexed ? num_verts : draw_verts) * (u32)sizeof(RsxGpuVert) + 15u) & ~15u;
    u32 i_bytes = use_indexed ? ((draw_verts * (u32)sizeof(uint16_t) + 15u) & ~15u) : 0u;
    u32 need_bytes = v_bytes + i_bytes;
    if (need_bytes >= RSX_VRING_SLICE) return;
    int ring_wrapped = 0;
    if (g_vring_cursor + need_bytes > RSX_VRING_SLICE) {
        g_vring_cursor = 0;
        ring_wrapped = 1;
    }

    u32 slice_off = (u32)g_cur_buf * RSX_VRING_SLICE;
    u32 base_off = g_vring_off + slice_off + g_vring_cursor;
    RsxGpuVert *out = (RsxGpuVert *)((uint8_t *)g_vring_ptr + slice_off + g_vring_cursor);
    uint16_t *idx_out = use_indexed ? (uint16_t *)((uint8_t *)out + v_bytes) : NULL;
    u32 idx_off = base_off + v_bytes;
    g_vring_cursor = (g_vring_cursor + need_bytes + 15u) & ~15u;

    /* Evaluate Stage 0 COLOROP/COLORARG1/COLORARG2/ALPHAOP + Stage 1 fallback */
    int32_t  t0    = st->bound_tex[0];
    int32_t  t1    = st->bound_tex[1];
    uint32_t cop0  = st->tss[0][1];
    uint32_t carg1 = st->tss[0][2] & 0x0Fu;
    uint32_t carg2 = st->tss[0][3] & 0x0Fu;
    uint32_t aop0  = st->tss[0][4];
    uint32_t aarg1 = st->tss[0][5] & 0x0Fu;
    uint32_t aarg2 = st->tss[0][6] & 0x0Fu;

    int tex_wanted = 0;
    if (cop0 == 2u)      tex_wanted = (carg1 == 2u);
    else if (cop0 == 3u) tex_wanted = (carg2 == 2u);
    else if (cop0 >= 4u) tex_wanted = (carg1 == 2u || carg2 == 2u);
    if (!tex_wanted) {
        if (aop0 == 2u)      tex_wanted = (aarg1 == 2u);
        else if (aop0 == 3u) tex_wanted = (aarg2 == 2u);
        else if (aop0 >= 4u) tex_wanted = (aarg1 == 2u || aarg2 == 2u);
    }

    int color_mode = 0; /* 0=diffuse/ambient, 1=pure white (SELECTARG texture), 2=TFACTOR */
    if ((cop0 == 2u && carg1 == 2u) || (cop0 == 3u && carg2 == 2u)) {
        color_mode = 1;
    } else if ((cop0 == 2u && carg1 == 3u) || (cop0 == 3u && carg2 == 3u) ||
               (cop0 >= 4u && ((carg1 == 3u && carg2 == 2u) || (carg2 == 3u && carg1 == 2u)))) {
        color_mode = 2;
    }

    uint32_t cop1  = st->tss[1][1];
    uint32_t carg1_1 = st->tss[1][2] & 0x0Fu;
    uint32_t carg2_1 = st->tss[1][3] & 0x0Fu;
    /* Only multiply TEX0 * TEX1 when Stage 1 is actually MODULATE (4/5/6) or SELECTARG(TEX).
     * For ADD (7..11) or BLEND*ALPHA (12..16), multiplying by TEX1 darkens/blacks out Stage 0. */
    int tex1_wanted = 0;
    if (cop1 == 4u || cop1 == 5u || cop1 == 6u) {
        tex1_wanted = (carg1_1 == 2u || carg2_1 == 2u);
    }

    int use_tex0 = (tex_wanted && t0 >= 0 && t0 < D3D8_MAX_TEXTURES && g_rsx_texs[t0].used);
    int use_tex1 = (tex1_wanted && t1 >= 0 && t1 < D3D8_MAX_TEXTURES && g_rsx_texs[t1].used);
    /* Keep Stage 0 base texture intact on BLEND*ALPHA (restores dark textured MP5 gun) */
    const gcmTexture *tex  = use_tex0 ? &g_rsx_texs[t0].gcm_tex : &g_white_tex.gcm_tex;
    const gcmTexture *tex1 = use_tex1 ? &g_rsx_texs[t1].gcm_tex : &g_white_tex.gcm_tex;

    int want_4x = (cop0 == 6u || cop1 == 6u) ? 1 : 0;
    int want_2x = (want_4x || cop0 == 5u || cop1 == 5u) ? 1 : 0;
    RsxPackCtx pctx;
    pack_ctx_init(&pctx, st, color_mode, want_2x, want_4x);

    /* Native indexed path: pack unique vertices ONCE directly to VRAM + stream 16-bit index buffer */
    if (use_indexed) {
        if (verts[0].is_rhw == 0u && !pctx.scale_2x && !pctx.use_u1_0) {
            const int u1_on = pctx.use_u1_1;
            const float *m = pctx.m;
            const float m0 = m[0],  m1 = m[1],  m3 = m[3],  mz0 = m[2]  * 2.0f - m3;
            const float m4 = m[4],  m5 = m[5],  m7 = m[7],  mz1 = m[6]  * 2.0f - m7;
            const float m8 = m[8],  m9 = m[9],  m11 = m[11], mz2 = m[10] * 2.0f - m11;
            const float m12 = m[12], m13 = m[13], m15 = m[15], mz3 = m[14] * 2.0f - m15;
            if (pctx.color_mode == 0 && verts[0].has_diffuse) {
                for (uint32_t v = 0; v < num_verts; v++) {
                    const D3D8Vert *sv = &verts[v];
                    RsxGpuVert *dv = &out[v];
                    float x = sv->px, y = sv->py, z = sv->pz;
                    uint32_t d = sv->diffuse;
                    uint32_t c = (d << 8) | (d >> 24);
                    if (pctx.diff_floor) c = rgba_lift_floor(c, pctx.diff_floor);
                    dv->x    = x * m0  + y * m4  + z * m8  + m12;
                    dv->y    = x * m1  + y * m5  + z * m9  + m13;
                    dv->z    = x * mz0 + y * mz1 + z * mz2 + mz3;
                    dv->w    = x * m3  + y * m7  + z * m11 + m15;
                    dv->rgba = c;
                    dv->u    = sv->u0; dv->v  = sv->v0;
                    dv->u1   = u1_on ? sv->u1 : sv->u0; dv->v1 = u1_on ? sv->v1 : sv->v0;
                }
            } else if (pctx.color_mode == 2 || !verts[0].has_diffuse) {
                uint32_t c_rgba;
                if (pctx.color_mode == 2) {
                    c_rgba = pctx.tf_rgba;
                } else if (pctx.color_mode == 0 && pctx.lit_amb) {
                    c_rgba = pctx.amb_rgba;
                } else {
                    c_rgba = 0xFFFFFFFFu;
                }
                for (uint32_t v = 0; v < num_verts; v++) {
                    const D3D8Vert *sv = &verts[v];
                    RsxGpuVert *dv = &out[v];
                    float x = sv->px, y = sv->py, z = sv->pz;
                    dv->x    = x * m0  + y * m4  + z * m8  + m12;
                    dv->y    = x * m1  + y * m5  + z * m9  + m13;
                    dv->z    = x * mz0 + y * mz1 + z * mz2 + mz3;
                    dv->w    = x * m3  + y * m7  + z * m11 + m15;
                    dv->rgba = c_rgba;
                    dv->u    = sv->u0; dv->v  = sv->v0;
                    dv->u1   = u1_on ? sv->u1 : sv->u0; dv->v1 = u1_on ? sv->v1 : sv->v0;
                }
            } else {
                for (uint32_t v = 0; v < num_verts; v++) {
                    pack_vertex(&out[v], &verts[v], &pctx);
                }
            }
        } else if (verts[0].is_rhw == 2u && !pctx.scale_2x && !pctx.use_u1_0) {
            const int u1_on = pctx.use_u1_1;
            /* v45 fast path for VS 1.1 terrain/world draws (is_rhw == 2) */
            if (pctx.color_mode == 0 && verts[0].has_diffuse) {
                for (uint32_t v = 0; v < num_verts; v++) {
                    const D3D8Vert *sv = &verts[v];
                    RsxGpuVert *dv = &out[v];
                    uint32_t d = sv->diffuse;
                    uint32_t c = (d << 8) | (d >> 24);
                    if (pctx.diff_floor) c = rgba_lift_floor(c, pctx.diff_floor);
                    dv->x    = sv->px;
                    dv->y    = sv->py;
                    dv->z    = sv->pz * 2.0f - sv->rhw;
                    dv->w    = sv->rhw;
                    dv->rgba = c;
                    dv->u    = sv->u0; dv->v  = sv->v0;
                    dv->u1   = u1_on ? sv->u1 : sv->u0; dv->v1 = u1_on ? sv->v1 : sv->v0;
                }
            } else if (pctx.color_mode == 0 && !verts[0].has_diffuse) {
                uint32_t c_rgba = pctx.lit_amb ? pctx.amb_rgba : 0xFFFFFFFFu;
                for (uint32_t v = 0; v < num_verts; v++) {
                    const D3D8Vert *sv = &verts[v];
                    RsxGpuVert *dv = &out[v];
                    dv->x    = sv->px;
                    dv->y    = sv->py;
                    dv->z    = sv->pz * 2.0f - sv->rhw;
                    dv->w    = sv->rhw;
                    dv->rgba = c_rgba;
                    dv->u    = sv->u0; dv->v  = sv->v0;
                    dv->u1   = u1_on ? sv->u1 : sv->u0; dv->v1 = u1_on ? sv->v1 : sv->v0;
                }
            } else {
                for (uint32_t v = 0; v < num_verts; v++) {
                    pack_vertex(&out[v], &verts[v], &pctx);
                }
            }
        } else {
            for (uint32_t v = 0; v < num_verts; v++) {
                pack_vertex(&out[v], &verts[v], &pctx);
            }
        }
        memcpy(idx_out, indices, (size_t)draw_verts * sizeof(uint16_t));
    } else if (indices) {
        for (uint32_t i = 0; i < draw_verts; i++) {
            uint16_t vi = indices[i];
            if (vi >= num_verts) vi = 0u;
            pack_vertex(&out[i], &verts[vi], &pctx);
        }
    } else {
        for (uint32_t i = 0; i < draw_verts; i++) {
            pack_vertex(&out[i], &verts[i], &pctx);
        }
    }

    /* v70: Switch between 1x, MODULATE2X, and MODULATE4X FP (fixes dark lightmapped interiors) */
    int fp_mode = 0;
    if (want_4x && g_fp4x && g_fp4x_is_real)      fp_mode = 2;
    else if (want_2x && g_fp2x && g_fp2x_is_real) fp_mode = 1;
    if (fp_mode != g_c_fp_mode) {
        g_c_fp_mode = fp_mode;
        if (fp_mode == 2) {
            rsxLoadFragmentProgramLocation(g_ctx, g_fp4x, g_fp4x_offset, GCM_LOCATION_RSX);
        } else if (fp_mode == 1) {
            rsxLoadFragmentProgramLocation(g_ctx, g_fp2x, g_fp2x_offset, GCM_LOCATION_RSX);
        } else {
            rsxLoadFragmentProgramLocation(g_ctx, g_fp, g_fp_offset, GCM_LOCATION_RSX);
        }
    }
    if (g_tex_cache_dirty) {
        rsxInvalidateTextureCache(g_ctx, RSX_INVALIDATE_TEX);
        g_tex_cache_dirty = 0;
    }
    if (tex != g_c_tex0) {
        if (!g_c_tex0) rsxTextureControl(g_ctx, 0u, GCM_TRUE, 0u, 0u, 0u);
        g_c_tex0 = tex;
        rsxLoadTexture(g_ctx, 0u, tex);
        u8 mag0 = (st->tss[0][16] == 1u) ? 1u : RSX_TEX_LINEAR;
        u8 min0 = (st->tss[0][17] == 1u) ? 1u : RSX_TEX_LINEAR;
        if (min0 != g_c_min0 || mag0 != g_c_mag0) {
            g_c_min0 = min0; g_c_mag0 = mag0;
            rsxTextureFilter(g_ctx, 0u, 0u, min0, mag0, RSX_TEX_CONV_QUINCUNX);
        }
        int npot0 = (tex->width == 0u || tex->height == 0u ||
                     (tex->width & (tex->width - 1u)) != 0u ||
                     (tex->height & (tex->height - 1u)) != 0u);
        u8 wu0 = npot0 ? RSX_TEX_WRAP_CLAMP : (st->tss[0][13] == 3u ? RSX_TEX_WRAP_CLAMP : RSX_TEX_WRAP_REPEAT);
        u8 wv0 = npot0 ? RSX_TEX_WRAP_CLAMP : (st->tss[0][14] == 3u ? RSX_TEX_WRAP_CLAMP : RSX_TEX_WRAP_REPEAT);
        if (wu0 != g_c_wu0 || wv0 != g_c_wv0) {
            g_c_wu0 = wu0; g_c_wv0 = wv0;
            rsxTextureWrapMode(g_ctx, 0u, wu0, wv0, RSX_TEX_WRAP_CLAMP, 0u, 0u, 0u);
        }
    }
    if (tex1 != g_c_tex1) {
        if (!g_c_tex1) rsxTextureControl(g_ctx, 1u, GCM_TRUE, 0u, 0u, 0u);
        g_c_tex1 = tex1;
        rsxLoadTexture(g_ctx, 1u, tex1);
        u8 mag1 = (st->tss[1][16] == 1u) ? 1u : RSX_TEX_LINEAR;
        u8 min1 = (st->tss[1][17] == 1u) ? 1u : RSX_TEX_LINEAR;
        if (min1 != g_c_min1 || mag1 != g_c_mag1) {
            g_c_min1 = min1; g_c_mag1 = mag1;
            rsxTextureFilter(g_ctx, 1u, 0u, min1, mag1, RSX_TEX_CONV_QUINCUNX);
        }
        int npot1 = (tex1->width == 0u || tex1->height == 0u ||
                     (tex1->width & (tex1->width - 1u)) != 0u ||
                     (tex1->height & (tex1->height - 1u)) != 0u);
        u8 wu1 = npot1 ? RSX_TEX_WRAP_CLAMP : (st->tss[1][13] == 3u ? RSX_TEX_WRAP_CLAMP : RSX_TEX_WRAP_REPEAT);
        u8 wv1 = npot1 ? RSX_TEX_WRAP_CLAMP : (st->tss[1][14] == 3u ? RSX_TEX_WRAP_CLAMP : RSX_TEX_WRAP_REPEAT);
        if (wu1 != g_c_wu1 || wv1 != g_c_wv1) {
            g_c_wu1 = wu1; g_c_wv1 = wv1;
            rsxTextureWrapMode(g_ctx, 1u, wu1, wv1, RSX_TEX_WRAP_CLAMP, 0u, 0u, 0u);
        }
    }

    {
        static int s_fdraw_logged = 0;
        if (!s_fdraw_logged) {
            s_fdraw_logged = 1;
            igi2_logf("RSX", "FIRST_DRAW: sh=%d prim=%u nv=%u rhw=%u tex0=%d(used=%d) v0=(%.2f,%.2f,%.2f) col=(%.2f,%.2f,%.2f,%.2f) uv=(%.2f,%.2f) cull=%u bl=%u",
                      g_shaders_ready, (unsigned)rsx_prim, (unsigned)draw_verts,
                      (unsigned)verts[0].is_rhw, (int)t0,
                      (t0 >= 0 && t0 < D3D8_MAX_TEXTURES) ? g_rsx_texs[t0].used : 0,
                      (double)out[0].x, (double)out[0].y, (double)out[0].z,
                      ((double)((out[0].rgba >> 24) & 0xFFu) / 255.0), ((double)((out[0].rgba >> 16) & 0xFFu) / 255.0), ((double)((out[0].rgba >> 8) & 0xFFu) / 255.0), ((double)(out[0].rgba & 0xFFu) / 255.0),
                      (double)out[0].u, (double)out[0].v, (unsigned)cull, (unsigned)bl_en);
        }
        if (g_frame_count == 300u && g_frame_draws <= 32u) {
            uint32_t tw = (t0 >= 0 && t0 < D3D8_MAX_TEXTURES && g_rsx_texs[t0].used) ? g_rsx_texs[t0].width : 0u;
            uint32_t th = (t0 >= 0 && t0 < D3D8_MAX_TEXTURES && g_rsx_texs[t0].used) ? g_rsx_texs[t0].height : 0u;
            uint32_t anz = (t0 >= 0 && t0 < D3D8_MAX_TEXTURES && g_rsx_texs[t0].used) ? g_rsx_texs[t0].alpha_nz : 0u;
            uint32_t sargb = (t0 >= 0 && t0 < D3D8_MAX_TEXTURES && g_rsx_texs[t0].used) ? g_rsx_texs[t0].sample_argb : 0u;
            igi2_logf("MENU_DRAW", "#%u nv=%u rhw=%u t0=%d(%ux%u anz=%u c=0x%08X) v0=(%.2f,%.2f,%.2f) col=(%.2f,%.2f,%.2f,%.2f) uv=(%.2f,%.2f) bl=%u(%u,%u) at=%u(%u,%u) cop=%u aop=%u",
                      (unsigned)g_frame_draws, (unsigned)draw_verts, (unsigned)verts[0].is_rhw,
                      (int)t0, (unsigned)tw, (unsigned)th, (unsigned)anz, (unsigned)sargb,
                      (double)out[0].x, (double)out[0].y, (double)out[0].z,
                      ((double)((out[0].rgba >> 24) & 0xFFu) / 255.0), ((double)((out[0].rgba >> 16) & 0xFFu) / 255.0), ((double)((out[0].rgba >> 8) & 0xFFu) / 255.0), ((double)(out[0].rgba & 0xFFu) / 255.0),
                      (double)out[0].u, (double)out[0].v,
                      (unsigned)bl_en, (unsigned)st->rs[D3DRS_SRCBLEND], (unsigned)st->rs[D3DRS_DESTBLEND],
                      (unsigned)at_en, (unsigned)st->rs[D3DRS_ALPHAFUNC], (unsigned)(st->rs[D3DRS_ALPHAREF] & 0xFFu),
                      (unsigned)cop0, (unsigned)aop0);
        }
    }

    /* Bind vertex streams: attr 0=POSITION(16B), 3=COLOR0(4B U8 norm), 8=TEX0(8B), 9=TEX1(8B) -> 36B */
    u8 stride = (u8)sizeof(RsxGpuVert);
    rsxBindVertexArrayAttrib(g_ctx, 0u, 0u, base_off + 0u,  stride, 4u, RSX_VTX_F32, GCM_LOCATION_RSX);
    rsxBindVertexArrayAttrib(g_ctx, 3u, 0u, base_off + 16u, stride, 4u, RSX_VTX_U8,  GCM_LOCATION_RSX);
    rsxBindVertexArrayAttrib(g_ctx, 8u, 0u, base_off + 20u, stride, 2u, RSX_VTX_F32, GCM_LOCATION_RSX);
    rsxBindVertexArrayAttrib(g_ctx, 9u, 0u, base_off + 28u, stride, 2u, RSX_VTX_F32, GCM_LOCATION_RSX);

    if (ring_wrapped) { rsx_mem_barrier(); rsxInvalidateVertexCache(g_ctx); }
    if (use_indexed) {
        rsxDrawIndexArray(g_ctx, (u8)rsx_prim, idx_off, draw_verts, GCM_INDEX_TYPE_16B, GCM_LOCATION_RSX);
    } else {
        rsxDrawVertexArray(g_ctx, rsx_prim, 0u, draw_verts);
    }

    /* Per-frame 3D vs 2D/RHW counters + 1-line [DIAG_3D] sample on first 3D frame & every 60 frames */
    uint32_t tri_add = (prim_type == 4u) ? (draw_verts / 3u) : ((draw_verts >= 2u) ? (draw_verts - 2u) : 0u);
    g_f_tris += tri_add;
    g_diag_draw_us += (rsx_now_us() - draw_t0);
    if (verts[0].is_rhw == 1u) {
        g_f_draws_2d++;
    } else {
        g_f_draws_3d++;
        {
            static uint32_t s_dark_log = 0u;
            if (s_dark_log < 8u && !bl_en && tri_add >= 8u && t0 >= 0 && cop0 >= 4u && g_frame_count > 1200u) {
                uint32_t c0 = out[0].rgba;
                uint32_t lum = ((c0 >> 24) & 0xFFu) + ((c0 >> 16) & 0xFFu) + ((c0 >> 8) & 0xFFu);
                uint32_t amb_v = st->rs[D3DRS_AMBIENT];
                uint32_t alum = ((amb_v >> 16) & 0xFFu) + ((amb_v >> 8) & 0xFFu) + (amb_v & 0xFFu);
                if (lum < 150u || (st->rs[D3DRS_LIGHTING] && alum < 150u)) {
                    s_dark_log++;
                    igi2_logf("DARK_3D", "#%u f=%u tris=%u rhw=%u hd=%u lgt=%u amb=0x%08X diff=0x%08X out=0x%08X cop0=%u cop1=%u t0=%d t1=%d u1=%d",
                              (unsigned)s_dark_log, (unsigned)g_frame_count, (unsigned)tri_add,
                              (unsigned)verts[0].is_rhw, (unsigned)verts[0].has_diffuse,
                              (unsigned)st->rs[D3DRS_LIGHTING], (unsigned)amb_v,
                              (unsigned)verts[0].diffuse, (unsigned)c0,
                              (unsigned)cop0, (unsigned)cop1, (int)t0, (int)t1, use_tex1);
                }
            }
        }
        if (use_tex1) g_f_st1_draws++;
        if (!use_tex0 && !use_tex1) g_f_notex_draws++;
        if ((g_frame_count % 60u) == 0u && tri_add >= 4u) {
            int slot = -1;
            if (g_top3d_n < TOP3D_MAX) {
                slot = (int)g_top3d_n++;
            } else {
                uint32_t min_t = g_top3d[0].tris;
                int min_i = 0;
                for (int k = 1; k < TOP3D_MAX; k++) {
                    if (g_top3d[k].tris < min_t) { min_t = g_top3d[k].tris; min_i = k; }
                }
                if (tri_add > min_t) slot = min_i;
            }
            if (slot >= 0) {
                Top3DRec *tr = &g_top3d[slot];
                tr->tris = tri_add; tr->prim = prim_type;
                tr->cop0 = cop0; tr->carg1 = carg1; tr->carg2 = carg2;
                tr->cop1 = cop1; tr->aop0 = aop0;
                tr->bl_en = bl_en; tr->sf = st->rs[D3DRS_SRCBLEND]; tr->df = st->rs[D3DRS_DESTBLEND];
                tr->at_en = at_en; tr->cull = cull; tr->z_en = z_en; tr->z_wr = z_wr;
                tr->lgt = st->rs[D3DRS_LIGHTING]; tr->hd = verts[0].has_diffuse; tr->cm = (uint32_t)color_mode;
                tr->t0 = t0; tr->t1 = t1; tr->use0 = use_tex0; tr->use1 = use_tex1;
                tr->r = (float)((out[0].rgba >> 24) & 0xFFu) / 255.0f; tr->g = (float)((out[0].rgba >> 16) & 0xFFu) / 255.0f; tr->b = (float)((out[0].rgba >> 8) & 0xFFu) / 255.0f; tr->a = (float)(out[0].rgba & 0xFFu) / 255.0f;
            }
        }
        if (!g_f_logged_3d_sample && (!g_seen_first_3d_frame || (g_frame_count % 60u) == 0u)) {
            g_f_logged_3d_sample = 1;
            g_seen_first_3d_frame = 1;
            uint16_t i0 = indices ? indices[0] : 0u;
            uint16_t i1 = indices ? indices[1] : 1u;
            uint16_t i2 = indices ? indices[2] : 2u;
            uint16_t v0i = (i0 < num_verts) ? i0 : 0u;
            uint16_t v1i = (i1 < num_verts) ? i1 : 0u;
            uint16_t v2i = (i2 < num_verts) ? i2 : 0u;
            igi2_logf("DIAG_3D",
                      "f=%u raw=(%.1f,%.1f,%.1f)|(%.1f,%.1f,%.1f)|(%.1f,%.1f,%.1f) clip0=(%.2f,%.2f,%.2f,%.2f) clip1=(%.2f,%.2f,%.2f,%.2f) clip2=(%.2f,%.2f,%.2f,%.2f) idx=(%u,%u,%u) mvp_d=(%.2f,%.2f,%.2f,%.2f,%.2f) z=%u/%u/%u cull=%u bl=%u(%u,%u) at=%u t0=%d cop=%u",
                      (unsigned)g_frame_count,
                      (double)verts[v0i].px, (double)verts[v0i].py, (double)verts[v0i].pz,
                      (double)verts[v1i].px, (double)verts[v1i].py, (double)verts[v1i].pz,
                      (double)verts[v2i].px, (double)verts[v2i].py, (double)verts[v2i].pz,
                      (double)out[0].x, (double)out[0].y, (double)out[0].z, (double)out[0].w,
                      (double)out[1].x, (double)out[1].y, (double)out[1].z, (double)out[1].w,
                      (double)out[2].x, (double)out[2].y, (double)out[2].z, (double)out[2].w,
                      (unsigned)i0, (unsigned)i1, (unsigned)i2,
                      (double)st->mat_mvp[0], (double)st->mat_mvp[5], (double)st->mat_mvp[10],
                      (double)st->mat_mvp[14], (double)st->mat_mvp[15],
                      (unsigned)z_en, (unsigned)z_wr, (unsigned)st->rs[D3DRS_ZFUNC],
                      (unsigned)cull, (unsigned)bl_en, (unsigned)st->rs[D3DRS_SRCBLEND], (unsigned)st->rs[D3DRS_DESTBLEND],
                      (unsigned)at_en, (int)t0, (unsigned)cop0);
        }
        {
            static uint32_t s_mat_logged = 0u;
            if (g_frame_count == 1200u && s_mat_logged < 12u && g_f_draws_3d >= 20u && (g_f_draws_3d % 15u) == 0u) {
                s_mat_logged++;
                igi2_logf("DIAG_MAT",
                          "#%u f=%u d3d=%u nv=%u t0=%d(u=%d) t1=%d(u=%d) cop0=%u(%u,%u) cop1=%u(%u,%u) tci=%u/%u cm=%d hd=%u lgt=%u amb=0x%08X bl=%u(%u,%u) col=(%.2f,%.2f,%.2f,%.2f)",
                          (unsigned)s_mat_logged, (unsigned)g_frame_count, (unsigned)g_f_draws_3d,
                          (unsigned)draw_verts, (int)t0, use_tex0, (int)t1, use_tex1,
                          (unsigned)cop0, (unsigned)carg1, (unsigned)carg2,
                          (unsigned)cop1, (unsigned)carg1_1, (unsigned)carg2_1,
                          (unsigned)(st->tss[0][11] & 0x0Fu), (unsigned)(st->tss[1][11] & 0x0Fu),
                          color_mode, (unsigned)verts[0].has_diffuse,
                          (unsigned)st->rs[D3DRS_LIGHTING], (unsigned)st->rs[D3DRS_AMBIENT],
                          (unsigned)bl_en, (unsigned)st->rs[D3DRS_SRCBLEND], (unsigned)st->rs[D3DRS_DESTBLEND],
                          ((double)((out[0].rgba >> 24) & 0xFFu) / 255.0), ((double)((out[0].rgba >> 16) & 0xFFu) / 255.0), ((double)((out[0].rgba >> 8) & 0xFFu) / 255.0), ((double)(out[0].rgba & 0xFFu) / 255.0));
            }
        }
    }
}

static void rsx_on_present(void) {
    if (!g_rsx_ready) return;
    uint64_t flip_t0 = rsx_now_us();
    if (g_need_wait_flip) {
        gcmSetWaitFlip(g_ctx);
        rsx_bind_render_target(g_cur_buf);
        g_need_wait_flip = 0;
    }
    u32 wait_loops = 0;
    if (!g_first_flip) {
        while (gcmGetFlipStatus() != 0 && wait_loops < 1000u) {
            usleep(100);
            wait_loops++;
        }
    }
    g_first_flip = 0;
    gcmResetFlipStatus();
    s32 frc = gcmSetFlip(g_ctx, g_cur_buf);
    rsxFlushBuffer(g_ctx);
    g_need_wait_flip = 1;
    g_diag_flip_us += (rsx_now_us() - flip_t0);

    if (g_frame_count < 3u) {
        igi2_logf("RSX", "FLIP #%u: buf=%u rc=%d wait=%u",
                  (unsigned)(g_frame_count + 1u), (unsigned)g_cur_buf,
                  (int)frc, (unsigned)wait_loops);
    }

    if (g_frame_draws > 0u) {
        if (g_prev_frame_draws >= 4u &&
            (g_frame_draws > g_prev_frame_draws * 3u || g_prev_frame_draws > g_frame_draws * 3u)) {
            g_err_draw_swing++;
            if (!(g_first_glitch_mask & 32u)) {
                g_first_glitch_mask |= 32u;
                igi2_logf("GLITCH", "FIRST draw_swing: prev=%u cur=%u frame=%u",
                          (unsigned)g_prev_frame_draws, (unsigned)g_frame_draws, (unsigned)g_frame_count);
            }
        }
        g_had_nonempty_frame = 1;
        g_prev_frame_draws = g_frame_draws;
    } else if (g_had_nonempty_frame) {
        g_err_blank_f++;
        if (!(g_first_glitch_mask & 64u)) {
            g_first_glitch_mask |= 64u;
            igi2_logf("GLITCH", "FIRST blank_f: 0 draws presented after active frame=%u",
                      (unsigned)g_frame_count);
        }
    }
    if (g_f_draws_3d > 0u && (g_f_logged_3d_sample || (g_frame_count % 600u) == 0u)) {
        igi2_logf("DIAG_3D_SUM", "f=%u draws_3d=%u draws_2d=%u st1=%u notex=%u tris=%u nan=%u neg_w=%u oob_idx=%u",
                  (unsigned)g_frame_count, (unsigned)g_f_draws_3d, (unsigned)g_f_draws_2d,
                  (unsigned)g_f_st1_draws, (unsigned)g_f_notex_draws,
                  (unsigned)g_f_tris, (unsigned)g_err_nan_vert, (unsigned)g_negw_clips, (unsigned)g_f_oob_idx);
        for (uint32_t k = 0; k < g_top3d_n; k++) {
            Top3DRec *tr = &g_top3d[k];
            uint32_t a0 = (tr->t0 >= 0 && tr->t0 < D3D8_MAX_TEXTURES && g_rsx_texs[tr->t0].used) ? g_rsx_texs[tr->t0].alpha_nz : 0u;
            uint32_t c0 = (tr->t0 >= 0 && tr->t0 < D3D8_MAX_TEXTURES && g_rsx_texs[tr->t0].used) ? g_rsx_texs[tr->t0].sample_argb : 0u;
            uint32_t a1 = (tr->t1 >= 0 && tr->t1 < D3D8_MAX_TEXTURES && g_rsx_texs[tr->t1].used) ? g_rsx_texs[tr->t1].alpha_nz : 0u;
            uint32_t c1 = (tr->t1 >= 0 && tr->t1 < D3D8_MAX_TEXTURES && g_rsx_texs[tr->t1].used) ? g_rsx_texs[tr->t1].sample_argb : 0u;
            igi2_logf("TOP3D", "#%u tris=%u p=%u t0=%d(u=%d,a=%u,%08X) t1=%d(u=%d,a=%u,%08X) cop=%u(%u,%u)/%u aop=%u bl=%u(%u,%u) at=%u cu=%u z=%u/%u hd=%u lg=%u cm=%u col=(%.2f,%.2f,%.2f,%.2f)",
                      (unsigned)k, (unsigned)tr->tris, (unsigned)tr->prim,
                      (int)tr->t0, tr->use0, (unsigned)a0, (unsigned)c0,
                      (int)tr->t1, tr->use1, (unsigned)a1, (unsigned)c1,
                      (unsigned)tr->cop0, (unsigned)tr->carg1, (unsigned)tr->carg2,
                      (unsigned)tr->cop1, (unsigned)tr->aop0,
                      (unsigned)tr->bl_en, (unsigned)tr->sf, (unsigned)tr->df,
                      (unsigned)tr->at_en, (unsigned)tr->cull, (unsigned)tr->z_en, (unsigned)tr->z_wr,
                      (unsigned)tr->hd, (unsigned)tr->lgt, (unsigned)tr->cm,
                      (double)tr->r, (double)tr->g, (double)tr->b, (double)tr->a);
        }
    }
    g_f_draws_3d = 0u; g_top3d_n = 0u; g_f_st1_draws = 0u; g_f_notex_draws = 0u; g_f_draws_2d = 0u; g_f_tris = 0u; g_f_oob_idx = 0u;
    g_f_logged_3d_sample = 0;
    g_frame_draws = 0u;

    g_cur_buf = (u8)((g_cur_buf + 1u) % RSX_NUM_BUFS);
    g_vring_cursor = 0;
    g_frame_count++;
    rsx_pump_deferred_frees();

    uint32_t now_ms = ps3_get_ticks_ms();
    if (g_diag_win_start_ms == 0u) {
        g_diag_win_start_ms = now_ms;
        g_diag_last_frame_ms = now_ms;
    } else {
        uint32_t dt = now_ms - g_diag_last_frame_ms;
        if (dt > g_diag_max_frame_ms) g_diag_max_frame_ms = dt;
        g_diag_last_frame_ms = now_ms;
    }
    g_diag_win_frames++;

    uint32_t win_ms = now_ms - g_diag_win_start_ms;
    if (win_ms >= 2000u) {
        uint32_t fps_x10 = (g_diag_win_frames * 10000u) / (win_ms ? win_ms : 1u);
        uint32_t avg_ms  = win_ms / (g_diag_win_frames ? g_diag_win_frames : 1u);
        uint32_t dpf     = g_diag_draws / (g_diag_win_frames ? g_diag_win_frames : 1u);
        uint32_t tpf     = g_diag_tris  / (g_diag_win_frames ? g_diag_win_frames : 1u);
        uint32_t fdiv    = g_diag_win_frames ? g_diag_win_frames : 1u;
#if defined(__powerpc__) || defined(__powerpc64__) || defined(__PPU__)
        uint32_t draw_ms = (uint32_t)((g_diag_draw_us / 79800ULL) / fdiv);
        uint32_t flip_ms = (uint32_t)((g_diag_flip_us / 79800ULL) / fdiv);
        uint32_t unp_ms  = (uint32_t)((g_d3d8_unp_us  / 79800ULL) / fdiv);
#else
        uint32_t draw_ms = (uint32_t)((g_diag_draw_us / 1000ULL) / fdiv);
        uint32_t flip_ms = (uint32_t)((g_diag_flip_us / 1000ULL) / fdiv);
        uint32_t unp_ms  = (uint32_t)((g_d3d8_unp_us  / 1000ULL) / fdiv);
#endif
        uint32_t mem_ms  = (uint32_t)((g_mem_stall_us / 1000ULL) / fdiv);
        igi2_logf("PERF",
                  "fps=%u.%u avg=%ums max=%ums draw=%ums flip=%ums unp=%ums mem=%ums(v=%u,h=%u) draws/f=%u tris/f=%u tex=%u(sk=%u) | GLITCH dark_tri=%u nan=%u zero_mvp=%u bad_tex=%u neg_w=%u zfix=%u blank_f=%u draw_swing=%u z_fight=%u",
                  (unsigned)(fps_x10 / 10u), (unsigned)(fps_x10 % 10u),
                  (unsigned)avg_ms, (unsigned)g_diag_max_frame_ms, (unsigned)draw_ms,
                  (unsigned)flip_ms, (unsigned)unp_ms, (unsigned)mem_ms,
                  (unsigned)g_mem_vram_in_win, (unsigned)g_mem_hdd_in_win,
                  (unsigned)dpf, (unsigned)tpf, (unsigned)g_diag_tex_uploads, (unsigned)g_diag_tex_skipped,
                  (unsigned)g_err_dark_tri, (unsigned)g_err_nan_vert,
                  (unsigned)g_err_zero_mvp, (unsigned)g_err_bad_tex,
                  (unsigned)g_negw_clips, (unsigned)g_err_zfix,
                  (unsigned)g_err_blank_f, (unsigned)g_err_draw_swing,
                  (unsigned)g_err_z_fight);
        g_diag_win_start_ms = now_ms;
        g_diag_win_frames = 0;
        g_diag_max_frame_ms = 0;
        g_diag_draws = 0;
        g_diag_draw_us = 0;
        g_diag_flip_us = 0;
        g_d3d8_unp_us = 0;
        g_mem_stall_us = 0;
        g_mem_vram_in_win = 0;
        g_mem_hdd_in_win = 0;
        g_diag_tris = 0;
        g_err_dark_tri = 0;
        g_err_nan_vert = 0;
        g_err_zero_mvp = 0;
        g_err_bad_tex = 0;
        g_negw_clips = 0;
        g_err_zfix = 0;
        g_err_blank_f = 0;
        g_err_draw_swing = 0;
        g_err_z_fight = 0;
    }

    dinput8_on_present();
    ps3_poll_input();
}

static const D3D8BackendOps g_ps3_rsx_ops = {
    .on_init        = rsx_on_init,
    .on_clear       = rsx_on_clear,
    .on_present     = rsx_on_present,
    .on_tex_upload  = rsx_on_tex_upload,
    .on_tex_destroy = rsx_on_tex_destroy,
    .on_draw        = rsx_on_draw
};

void ps3_rsx_register(void) {
    rsx_on_init(RSX_WIDTH, RSX_HEIGHT);
    d3d8_register_backend(&g_ps3_rsx_ops);
}
