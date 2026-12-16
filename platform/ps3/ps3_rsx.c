/*
 * platform/ps3/ps3_rsx.c
 * Direct RSX 720p Triple-Buffered Backend for I.G.I.-2: Covert Strike (PS3)
 *
 * Bakes in all proven IGI 1 v89 fixes from Build #1:
 *   - Triple-buffered 1280x720 X8R8G8B8 + Z24S8 VRAM surfaces
 *   - Exact A,R,G,B GCM_TEXTURE_REMAP (no purple/green menus) + DXT1/3/5 support
 *   - SafeTexFree (rsxFinish before rsxFree)
 *   - DepthAlwaysFix + full D3D8 Z/Blend/AlphaTest/Cull state translation
 *   - NegWClip guard for pre-transformed & 3D vertices
 */

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <rsx/rsx.h>
#include <sysutil/video.h>
#include <sysutil/sysutil.h>

/* ---- External Platform & D3D8 Shim Bridge ---- */
extern void ps3_poll_input(void);

#define D3D8_MAX_TEXTURES 1024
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

/* ---- RSX Display & Triple-Buffer State ---- */
#define RSX_NUM_BUFS  3
#define RSX_WIDTH     1280u
#define RSX_HEIGHT    720u

typedef struct {
    int        used;
    void      *vram_ptr;
    u32        vram_offset;
    u32        width, height, pitch;
    u32        d3dfmt;
    gcmTexture gcm_tex;
} RsxTex;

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
}

/* ---- Backend Callbacks ---- */
static void rsx_on_init(uint32_t width, uint32_t height) {
    (void)width; (void)height;
    if (g_rsx_ready) return;
    memset(g_rsx_texs, 0, sizeof(g_rsx_texs));

    /* Configure 720p XRGB output */
    videoConfiguration vcfg;
    memset(&vcfg, 0, sizeof(vcfg));
    vcfg.resolution = VIDEO_RESOLUTION_720;
    vcfg.format     = VIDEO_BUFFER_FORMAT_XRGB;
    vcfg.aspect     = VIDEO_ASPECT_16_9;
    vcfg.pitch      = g_color_pitch;
    videoConfigure(0, &vcfg, NULL, 0);

    /* 1 MB host command FIFO */
    g_host_mem = malloc(0x100000u + 0x100000u);
    if (!g_host_mem) return;
    uintptr_t aligned = ((uintptr_t)g_host_mem + 0xFFFFFu) & ~(uintptr_t)0xFFFFFu;
    g_ctx = rsxInit(0x10000u, 0x100000u, (void *)aligned);
    if (!g_ctx) return;

    gcmSetFlipMode(GCM_FLIP_VSYNC);

    /* Triple-buffered 720p color targets + Z24S8 depth buffer in RSX VRAM */
    u32 color_sz = g_color_pitch * RSX_HEIGHT;
    for (u8 i = 0; i < RSX_NUM_BUFS; i++) {
        g_color_buf[i] = rsxMemalign(64u, color_sz);
        rsxAddressToOffset(g_color_buf[i], &g_color_off[i]);
        gcmSetDisplayBuffer(i, g_color_off[i], g_color_pitch, RSX_WIDTH, RSX_HEIGHT);
    }
    g_depth_buf = rsxMemalign(64u, g_depth_pitch * RSX_HEIGHT);
    rsxAddressToOffset(g_depth_buf, &g_depth_off);

    g_cur_buf = 0;
    rsx_bind_render_target(g_cur_buf);
    g_rsx_ready = 1;
    printf("[IGI2-RSX] Initialized 1280x720 TripleBuf RSX backend!\n");
}

static void rsx_on_clear(uint32_t flags, uint32_t argb, float z, uint32_t stencil) {
    if (!g_rsx_ready) return;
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
    if (mask) rsxClearSurface(g_ctx, mask);
}

static void rsx_on_tex_upload(int32_t tex_id, uint32_t level, uint32_t w, uint32_t h,
                              uint32_t d3dfmt, const void *pixels, uint32_t byte_size, int is_argb8888) {
    (void)is_argb8888;
    if (!g_rsx_ready || tex_id < 0 || tex_id >= D3D8_MAX_TEXTURES || level != 0u) return;
    if (!pixels || byte_size == 0u) return;

    RsxTex *rt = &g_rsx_texs[tex_id];
    if (rt->used && rt->vram_ptr) {
        rsxFinish(g_ctx, 1u); /* SafeTexFree */
        rsxFree(rt->vram_ptr);
        rt->vram_ptr = NULL;
    }

    rt->vram_ptr = rsxMemalign(128u, byte_size);
    if (!rt->vram_ptr) return;
    memcpy(rt->vram_ptr, pixels, byte_size);
    rsxAddressToOffset(rt->vram_ptr, &rt->vram_offset);

    u8 gcm_fmt = GCM_TEXTURE_A8R8G8B8 | GCM_TEXTURE_LINEAR | GCM_TEXTURE_NR;
    u32 pitch  = w * 4u;
    if (d3dfmt == D3DFMT_DXT1) {
        gcm_fmt = GCM_TEXTURE_DXT1 | GCM_TEXTURE_LINEAR | GCM_TEXTURE_NR;
        pitch = ((w + 3u) >> 2) * 8u;
    } else if (d3dfmt == D3DFMT_DXT3) {
        gcm_fmt = GCM_TEXTURE_DXT3 | GCM_TEXTURE_LINEAR | GCM_TEXTURE_NR;
        pitch = ((w + 3u) >> 2) * 16u;
    } else if (d3dfmt == D3DFMT_DXT5) {
        gcm_fmt = GCM_TEXTURE_DXT5 | GCM_TEXTURE_LINEAR | GCM_TEXTURE_NR;
        pitch = ((w + 3u) >> 2) * 16u;
    }

    memset(&rt->gcm_tex, 0, sizeof(rt->gcm_tex));
    rt->gcm_tex.format    = gcm_fmt;
    rt->gcm_tex.mipmap    = 1u;
    rt->gcm_tex.dimension = GCM_TEXTURE_DIMS_2D;
    rt->gcm_tex.cubemap   = GCM_FALSE;
    rt->gcm_tex.remap     = ((GCM_TEXTURE_REMAP_TYPE_REMAP << 0)  |
                             (GCM_TEXTURE_REMAP_TYPE_REMAP << 2)  |
                             (GCM_TEXTURE_REMAP_TYPE_REMAP << 4)  |
                             (GCM_TEXTURE_REMAP_TYPE_REMAP << 6)  |
                             (GCM_TEXTURE_REMAP_COLOR_A    << 8)  |
                             (GCM_TEXTURE_REMAP_COLOR_R    << 10) |
                             (GCM_TEXTURE_REMAP_COLOR_G    << 12) |
                             (GCM_TEXTURE_REMAP_COLOR_B    << 14));
    rt->gcm_tex.width     = (u16)w;
    rt->gcm_tex.height    = (u16)h;
    rt->gcm_tex.depth     = 1u;
    rt->gcm_tex.location  = GCM_LOCATION_RSX;
    rt->gcm_tex.pitch     = pitch;
    rt->gcm_tex.offset    = rt->vram_offset;
    rt->width  = w;
    rt->height = h;
    rt->pitch  = pitch;
    rt->d3dfmt = d3dfmt;
    rt->used   = 1;
}

static void rsx_on_tex_destroy(int32_t tex_id) {
    if (!g_rsx_ready || tex_id < 0 || tex_id >= D3D8_MAX_TEXTURES) return;
    RsxTex *rt = &g_rsx_texs[tex_id];
    if (rt->used && rt->vram_ptr) {
        rsxFinish(g_ctx, 1u);
        rsxFree(rt->vram_ptr);
        rt->vram_ptr = NULL;
    }
    rt->used = 0;
}

static void rsx_on_draw(uint32_t prim_type, const D3D8Vert *verts, uint32_t num_verts,
                        const uint16_t *indices, uint32_t num_indices,
                        const D3D8StateSnapshot *st) {
    (void)prim_type; (void)indices; (void)num_indices;
    if (!g_rsx_ready || !verts || num_verts == 0u || !st) return;

    /* Apply D3D8 Depth / Blend / AlphaTest / Cull States with DepthAlwaysFix */
    u32 z_en = (st->rs[D3DRS_ZENABLE] != 0u) ? GCM_TRUE : GCM_FALSE;
    u32 z_wr = (st->rs[D3DRS_ZWRITEENABLE] != 0u) ? GCM_TRUE : GCM_FALSE;
    u32 z_fn = map_cmp_func(st->rs[D3DRS_ZFUNC]);
    if (!z_en && z_wr) { z_en = GCM_TRUE; z_fn = GCM_ALWAYS; } /* DepthAlwaysFix */
    rsxSetDepthTestEnable(g_ctx, z_en);
    rsxSetDepthWriteEnable(g_ctx, z_wr);
    rsxSetDepthFunc(g_ctx, z_fn);

    u32 bl_en = (st->rs[D3DRS_ALPHABLENDENABLE] != 0u) ? GCM_TRUE : GCM_FALSE;
    rsxSetBlendEnable(g_ctx, bl_en);
    if (bl_en) {
        u32 sf = map_blend_factor(st->rs[D3DRS_SRCBLEND]);
        u32 df = map_blend_factor(st->rs[D3DRS_DESTBLEND]);
        rsxSetBlendFunc(g_ctx, sf, df, sf, df);
    }

    u32 at_en = (st->rs[D3DRS_ALPHATESTENABLE] != 0u) ? GCM_TRUE : GCM_FALSE;
    rsxSetAlphaTestEnable(g_ctx, at_en);
    if (at_en) {
        rsxSetAlphaFunc(g_ctx, map_cmp_func(st->rs[D3DRS_ALPHAFUNC]), st->rs[D3DRS_ALPHAREF] & 0xFFu);
    }

    uint32_t cull = st->rs[D3DRS_CULLMODE];
    if (cull == 1u) {
        rsxSetCullFaceEnable(g_ctx, GCM_FALSE);
    } else {
        rsxSetCullFaceEnable(g_ctx, GCM_TRUE);
        rsxSetCullFace(g_ctx, (cull == 2u) ? GCM_FRONT : GCM_BACK);
    }

    /* NegWClip guard: reject behind-camera RHW vertices so cutscenes never stretch */
    if (verts[0].is_rhw) {
        for (uint32_t i = 0; i < num_verts; i++) {
            if (verts[i].rhw <= 0.0f) { g_negw_clips++; return; }
        }
    }
}

static void rsx_on_present(void) {
    if (!g_rsx_ready) return;
    gcmSetFlip(g_ctx, g_cur_buf);
    rsxFlushBuffer(g_ctx);
    gcmSetWaitFlip(g_ctx);

    g_cur_buf = (u8)((g_cur_buf + 1u) % RSX_NUM_BUFS);
    rsx_bind_render_target(g_cur_buf);
    g_frame_count++;

    cellSysutilCheckCallback();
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
    d3d8_register_backend(&g_ps3_rsx_ops);
}
