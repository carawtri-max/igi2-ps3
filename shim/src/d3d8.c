/*
 * shim/src/d3d8.c - Direct3D 8.1 COM Shim for I.G.I.-2: Covert Strike (PS3)
 *
 * Day-1 anti-glitch guarantees (lessons from IGI 1 v89):
 *   1. Explicit D3DFMT -> big-endian 0xAARRGGBB conversion (no purple/green menus)
 *   2. Explicit D3DCOLOR (0xAARRGGBB) unpack via RD32 (endian-safe on Cell PPU)
 *   3. Row-major World * View * Proj matrix stack with D3D [0,1] Z-range
 *   4. Full FVF decoder including D3DFVF_XYZRHW (exact 1280x720 HUD/cutscenes)
 *   5. BaseVertexIndex honored in SetIndices/DrawIndexedPrimitive (no missing gun/world)
 *   6. Fixed-function Caps (VS/PS 0.0) + full RenderState/TextureStageState/StateBlocks
 */

#include "recomp.h"
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <sys/time.h>

/* ---- External guest allocator (runtime/src/guest_mem.c & win32_stubs.c free-list) ---- */
extern uint8_t *g_guest_pages[];
extern uint32_t guest_virt_alloc(uint32_t size);
extern uint32_t igi2_heap_alloc(uint32_t size);
extern void     igi2_heap_free(uint32_t addr);
extern void     igi2_logf(const char *tag, const char *fmt, ...);
extern void     win32_on_present(uint32_t frame_draws);
extern void     recomp_rt_on_present(void);
extern uint32_t g_diag_tex_skipped;
extern uint32_t ps3_get_ticks_ms(void);

/* ---- Synthetic COM Thunk VA Range (0x7F100000 .. 0x7F1FFFFF) ---- */
#define D3D8_THUNK_BASE   0x7F100000u
#define D3D8_THUNK_END    0x7F1FFFFFu
#define D3D8_MAKE_THUNK(iface, slot) \
    (D3D8_THUNK_BASE | (((uint32_t)(iface) & 0xFu) << 12) | (((uint32_t)(slot) & 0xFFu) << 2))

enum {
    D3D8_IFACE_D3D     = 1,
    D3D8_IFACE_DEVICE  = 2,
    D3D8_IFACE_VB      = 3,
    D3D8_IFACE_IB      = 4,
    D3D8_IFACE_TEX     = 5,
    D3D8_IFACE_SURF    = 6
};

/* ---- D3D8 Constants ---- */
#define D3D_OK                      0x00000000u
#define D3DERR_INVALIDCALL          0x8876086Cu
#define D3DERR_OUTOFVIDEOMEMORY     0x8876017Cu
#define D3DERR_NOTAVAILABLE         0x8876086Au

#define D3DFMT_UNKNOWN              0u
#define D3DFMT_R8G8B8               20u
#define D3DFMT_A8R8G8B8             21u
#define D3DFMT_X8R8G8B8             22u
#define D3DFMT_R5G6B5               23u
#define D3DFMT_X1R5G5B5             24u
#define D3DFMT_A1R5G5B5             25u
#define D3DFMT_A4R4G4B4             26u
#define D3DFMT_A8                   28u
#define D3DFMT_X4R4G4B4             30u
#define D3DFMT_L8                   50u
#define D3DFMT_A8L8                 51u
#define D3DFMT_D16                  80u
#define D3DFMT_D24S8                75u
#define D3DFMT_D24X8                77u
#define D3DFMT_INDEX16              101u
#define D3DFMT_INDEX32              102u
#define D3DFMT_DXT1                 0x31545844u
#define D3DFMT_DXT3                 0x33545844u
#define D3DFMT_DXT5                 0x35545844u

#define D3DFVF_POSITION_MASK        0x00Eu
#define D3DFVF_XYZ                  0x002u
#define D3DFVF_XYZRHW               0x004u
#define D3DFVF_XYZB1                0x006u
#define D3DFVF_XYZB2                0x008u
#define D3DFVF_XYZB3                0x00Au
#define D3DFVF_XYZB4                0x00Cu
#define D3DFVF_XYZB5                0x00Eu
#define D3DFVF_NORMAL               0x010u
#define D3DFVF_PSIZE                0x020u
#define D3DFVF_DIFFUSE              0x040u
#define D3DFVF_SPECULAR             0x080u
#define D3DFVF_TEXCOUNT_MASK        0xF00u
#define D3DFVF_TEXCOUNT_SHIFT       8u

#define D3DTS_VIEW                  2u
#define D3DTS_PROJECTION            3u
#define D3DTS_TEXTURE0              16u
#define D3DTS_WORLD                 256u

#define D3DRS_ZENABLE               7u
#define D3DRS_FILLMODE              8u
#define D3DRS_SHADEMODE             9u
#define D3DRS_ZWRITEENABLE          14u
#define D3DRS_ALPHATESTENABLE       15u
#define D3DRS_SRCBLEND              19u
#define D3DRS_DESTBLEND             20u
#define D3DRS_CULLMODE              22u
#define D3DRS_ZFUNC                 23u
#define D3DRS_ALPHAREF              24u
#define D3DRS_ALPHAFUNC             25u
#define D3DRS_ALPHABLENDENABLE      27u
#define D3DRS_FOGENABLE             28u
#define D3DRS_FOGCOLOR              34u
#define D3DRS_FOGTABLEMODE          35u
#define D3DRS_FOGSTART              36u
#define D3DRS_FOGEND                37u
#define D3DRS_FOGDENSITY            38u
#define D3DRS_TEXTUREFACTOR         60u
#define D3DRS_LIGHTING              137u
#define D3DRS_AMBIENT               139u
#define D3DRS_FOGVERTEXMODE         140u
#define D3DRS_COLORVERTEX           141u

#define D3D8_MAX_TEXTURES           4096
#define D3D8_MAX_VBS                4096
#define D3D8_MAX_IBS                4096
#define D3D8_MAX_SURFACES           4096
#define D3D8_OBJ_MAGIC              0x44334438u
#define D3D8_MAX_STATEBLOCKS        64
#define D3D8_MAX_STAGES             8
#define D3D8_MAX_RS                 256
#define D3D8_MAX_TSS                32

/* ---- Unpacked Vertex & Backend Bridge Interface (plugs into ps3_gl.c v89) ---- */
typedef struct D3D8Vert {
    float    px, py, pz, rhw;
    float    nx, ny, nz;
    uint32_t diffuse;   /* Native 0xAARRGGBB */
    uint32_t specular;  /* Native 0xAARRGGBB */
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

static D3D8BackendOps g_backend = {0};

void d3d8_register_backend(const D3D8BackendOps *ops) {
    if (ops) g_backend = *ops;
}

/* ---- Resource Tables ---- */
typedef struct {
    int       used;
    uint32_t  guest_obj;
    uint32_t  length;
    uint32_t  usage;
    uint32_t  fvf;
    uint32_t  guest_data;
    int       refcount;
    uint8_t   vb_dirty;
    uint8_t   vb_dynamic;
    uint32_t  vb_locks;
    uint32_t  vb_last_lock_frame;
    uint32_t  cache_fvf;
    uint32_t  cache_stride;
    uint32_t  cache_count;
    uint32_t  cache_bb_w;
    uint32_t  cache_bb_h;
    D3D8Vert *cache_verts;
} D3D8VB;

typedef struct {
    int       used;
    uint32_t  guest_obj;
    uint32_t  length;
    uint32_t  usage;
    uint32_t  format; /* D3DFMT_INDEX16 or D3DFMT_INDEX32 */
    uint32_t  guest_data;
    int       refcount;
    uint8_t   ib_dirty;
    uint8_t   ib_dynamic;
    uint32_t  ib_locks;
    uint32_t  cache_count;
    uint16_t *cache_idx;
} D3D8IB;

typedef struct {
    int      used;
    uint32_t guest_obj;
    uint32_t width, height;
    uint32_t levels;
    uint32_t usage;
    uint32_t format;
    uint32_t pool;
    uint32_t guest_mips[12];
    uint32_t mip_pitch[12];
    uint32_t mip_size[12];
    uint32_t surf_guest[12];
    uint8_t  mip_keep[12];
    uint64_t raw_hash[12];
    uint32_t raw_span[12];
    int      refcount;
} D3D8Tex;

typedef struct {
    int      used;
    uint32_t guest_obj;
    uint32_t width, height;
    uint32_t format;
    int32_t  parent_tex;
    uint32_t parent_level;
    uint32_t guest_data;
    uint32_t pitch;
    uint32_t lr_ret;
    uint32_t lr_rect;
    uint32_t lr_flags;
    uint8_t  has_sentinel;
    int      refcount;
} D3D8Surf;

typedef struct {
    int      used;
    uint32_t rs[D3D8_MAX_RS];
    uint32_t tss[D3D8_MAX_STAGES][D3D8_MAX_TSS];
    uint8_t  rs_mask[D3D8_MAX_RS];
    uint8_t  tss_mask[D3D8_MAX_STAGES][D3D8_MAX_TSS];
} D3D8StateBlock;

static D3D8VB         g_vbs[D3D8_MAX_VBS];
static D3D8IB         g_ibs[D3D8_MAX_IBS];
static D3D8Tex        g_texs[D3D8_MAX_TEXTURES];
static D3D8Surf       g_surfs[D3D8_MAX_SURFACES];
static D3D8StateBlock g_sblocks[D3D8_MAX_STATEBLOCKS];

static uint32_t g_vtbl_d3d    = 0;
static uint32_t g_vtbl_device = 0;
static uint32_t g_vtbl_vb     = 0;
static uint32_t g_vtbl_ib     = 0;
static uint32_t g_vtbl_tex    = 0;
static uint32_t g_vtbl_surf   = 0;

static uint32_t g_d3d_obj     = 0;
static uint32_t g_device_obj  = 0;
static uint32_t g_backbuf_surf = 0;
static int      g_offscreen_rt = 0;
static uint32_t g_st_dp = 0, g_st_dip = 0, g_st_dpup = 0, g_st_dipup = 0;
static uint32_t g_st_vs = 0, g_st_vb1 = 0, g_st_clip = 0, g_st_stenc = 0, g_st_offrt = 0;
static int      g_cur_is_vs = 0;
static uint32_t g_depth_surf   = 0;
static int      g_initialized  = 0;

static D3D8StateSnapshot g_st;

/* v78: Real D3D8 Fixed-Function Lighting (Material + up to 8 Directional/Point/Spot Lights) */
typedef struct { float r, g, b, a; } D3D8ColorF;
typedef struct { D3D8ColorF Diffuse, Ambient, Specular, Emissive; float Power; } D3D8Material;
typedef struct {
    uint32_t   Type; /* 1=POINT, 2=SPOT, 3=DIRECTIONAL */
    D3D8ColorF Diffuse, Specular, Ambient;
    float      Position[3], Direction[3];
    float      Range, Falloff, Attenuation0, Attenuation1, Attenuation2, Theta, Phi;
} D3D8Light;
#define D3D8_MAX_LIGHTS 8u
static D3D8Material g_material = { {1.0f,1.0f,1.0f,1.0f}, {1.0f,1.0f,1.0f,1.0f}, {0.0f,0.0f,0.0f,1.0f}, {0.0f,0.0f,0.0f,1.0f}, 0.0f };
static D3D8Light    g_lights[D3D8_MAX_LIGHTS];
static uint8_t      g_light_en[D3D8_MAX_LIGHTS];
static int      g_mvp_dirty    = 1;
static int      g_vp_dirty     = 1;
static float    g_mat_vp[16];
static uint32_t g_cur_fvf      = 0;
#define D3D8_MAX_VS 64u
typedef struct {
    uint8_t  used;
    uint8_t  stream;
    uint8_t  dtype;
    uint16_t off;
} D3D8VSReg;
#define D3D8_VS_MAX_INSNS 64u
typedef struct {
    uint8_t op;
    uint8_t dst_type;
    uint8_t dst_reg;
    uint8_t dst_mask;
    uint8_t src_type[3];
    uint8_t src_reg[3];
    uint8_t src_sw[3];
    uint8_t src_flags[3]; /* bit0=neg, bit1=rel(a0) */
} D3D8VSInsn;
typedef struct {
    uint8_t   valid;
    uint8_t   num_streams;
    uint8_t   has_pos,  pos_stream,  pos_dtype;  uint16_t pos_off;
    uint8_t   has_norm, norm_stream, norm_dtype; uint16_t norm_off;
    uint8_t   has_diff, diff_stream, diff_dtype; uint16_t diff_off;
    uint8_t   has_uv0,  uv0_stream,  uv0_dtype;  uint16_t uv0_off;
    uint8_t   has_uv1,  uv1_stream,  uv1_dtype;  uint16_t uv1_off;
    uint32_t  fvf;
    uint32_t  pfunc;
    uint32_t  raw_toks[12];
    uint8_t   raw_ntok;
    D3D8VSReg regs[16];
    uint32_t  code[256];
    uint16_t  code_len;
    uint8_t   n_insns;
    uint8_t   max_r;
    uint8_t   insns_ok;
    D3D8VSInsn insns[D3D8_VS_MAX_INSNS];
} D3D8VSDecl;
static D3D8VSDecl g_vs_decls[D3D8_MAX_VS];
static float      g_vs_const[96][4];
static uint32_t   g_vs_out_log_mask = 0u;
uint64_t          g_d3d8_unp_us = 0;
#define D3D8_VB_CACHE_MAX_BYTES (16u * 1024u * 1024u)
static uint32_t   g_d3d8_frame_num = 10u;
static uint32_t   g_vb_cache_bytes = 0u;
static uint32_t   g_vb_cache_hits  = 0u;
static uint32_t   g_vb_cache_fills = 0u;
static uint32_t   g_vb_cache_miss  = 0u;
static uint32_t   g_unp_vsa_verts  = 0u;
static uint32_t   g_unp_vsb_verts  = 0u;
static uint32_t   g_unp_vsi_verts  = 0u;
static uint32_t   g_unp_vsi_calls  = 0u;
static uint32_t   g_unp_vbm_verts  = 0u;

#define D3D8_IB_CACHE_MAX_BYTES (4u * 1024u * 1024u)
static uint32_t   g_ib_cache_bytes = 0u;

static void d3d8_vb_free_cache(D3D8VB *vb) {
    if (vb && vb->cache_verts) {
        uint32_t sz = vb->cache_count * (uint32_t)sizeof(D3D8Vert);
        if (g_vb_cache_bytes >= sz) g_vb_cache_bytes -= sz;
        else g_vb_cache_bytes = 0u;
        free(vb->cache_verts);
        vb->cache_verts = NULL;
        vb->cache_count = 0u;
    }
}
static void d3d8_ib_free_cache(D3D8IB *ib) {
    if (ib && ib->cache_idx) {
        uint32_t sz = ib->cache_count * (uint32_t)sizeof(uint16_t);
        if (g_ib_cache_bytes >= sz) g_ib_cache_bytes -= sz;
        else g_ib_cache_bytes = 0u;
        free(ib->cache_idx);
        ib->cache_idx = NULL;
        ib->cache_count = 0u;
    }
}
static inline uint16_t fast_le16(const uint8_t *p);
static inline uint32_t fast_le32(const uint8_t *p);
static const uint16_t *d3d8_ib_get_cache(D3D8IB *ib) {
    if (!ib || ib->ib_dynamic || !ib->guest_data || ib->length < 2u) return NULL;
    int is32 = (ib->format == D3DFMT_INDEX32);
    uint32_t count = ib->length / (is32 ? 4u : 2u);
    if (count == 0u || count > 262144u) return NULL;
    if (!ib->ib_dirty && ib->cache_idx && ib->cache_count == count) {
        return ib->cache_idx;
    }
    uint32_t need_bytes = count * (uint32_t)sizeof(uint16_t);
    if (ib->cache_idx && ib->cache_count != count) {
        d3d8_ib_free_cache(ib);
    }
    if (!ib->cache_idx) {
        if (g_ib_cache_bytes + need_bytes > D3D8_IB_CACHE_MAX_BYTES) return NULL;
        ib->cache_idx = (uint16_t *)malloc(need_bytes);
        if (!ib->cache_idx) return NULL;
        ib->cache_count = count;
        g_ib_cache_bytes += need_bytes;
    }
    uint32_t va = ib->guest_data;
    uint32_t pg = (va >> GUEST_PAGE_SHIFT) & (GUEST_NUM_PAGES - 1u);
    uint32_t off = va & GUEST_PAGE_MASK;
    uint8_t *ptr = g_guest_pages[pg];
    if (ptr && (off + ib->length) <= GUEST_PAGE_SIZE) {
        const uint8_t *ip = ptr + off;
        if (is32) {
            for (uint32_t i = 0; i < count; i++, ip += 4u)
                ib->cache_idx[i] = (uint16_t)fast_le32(ip);
        } else {
            for (uint32_t i = 0; i < count; i++, ip += 2u)
                ib->cache_idx[i] = fast_le16(ip);
        }
    } else {
        for (uint32_t i = 0; i < count; i++) {
            ib->cache_idx[i] = is32 ? (uint16_t)RD32(va + i * 4u)
                                    : RD16(va + i * 2u);
        }
    }
    ib->ib_dirty = 0u;
    return ib->cache_idx;
}
/* v16: Return raw PPC timebase ticks (zero 64-bit divisions per draw!); ps3_rsx converts once per 2s window */
static inline uint64_t d3d8_now_us(void) {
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
static int32_t    g_cur_vs_idx = -1;
static int32_t  g_stream_vb[4] = {-1, -1, -1, -1};
static uint32_t g_stream_stride[4] = {0, 0, 0, 0};
static int32_t  g_cur_ib       = -1;
static uint32_t g_base_vidx    = 0;
static int32_t  g_recording_sb = -1;

/* Reusable scratch buffers for vertex/index unpacking (avoids per-draw malloc) */
static D3D8Vert *g_vert_scratch = NULL;
static uint32_t  g_vert_cap     = 0;
static uint16_t *g_idx_scratch  = NULL;
static uint32_t  g_idx_cap      = 0;
static uint32_t *g_tex_scratch  = NULL;
static uint32_t  g_tex_cap      = 0;

/* ---- Endian-safe Float / Guest Memory Helpers ---- */
static inline float u32_to_f32(uint32_t u) {
    float f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

static inline uint32_t f32_to_u32(float f) {
    uint32_t u;
    memcpy(&u, &f, sizeof(u));
    return u;
}

static inline float rd_f32(uint32_t addr) {
    return u32_to_f32(RD32(addr));
}

static inline void wr_f32(uint32_t addr, float v) {
    WR32(addr, f32_to_u32(v));
}

static void guest_zero(uint32_t addr, uint32_t len) {
    for (uint32_t i = 0; i < len; i++) WR8(addr + i, 0);
}

static void guest_write_str(uint32_t addr, const char *s, uint32_t max_len) {
    uint32_t i = 0;
    while (i + 1 < max_len && s[i]) {
        WR8(addr + i, (uint8_t)s[i]);
        i++;
    }
    if (max_len > 0) WR8(addr + i, 0);
}

/* ---- Row-Major 4x4 Matrix Math (Direct3D convention: v' = v * W * V * P) ---- */
static void mat4_identity(float m[16]) {
    memset(m, 0, 16 * sizeof(float));
    m[0] = m[5] = m[10] = m[15] = 1.0f;
}

static void mat4_mul(float out[16], const float a[16], const float b[16]) {
    float r[16];
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            r[i * 4 + j] = a[i * 4 + 0] * b[0 * 4 + j]
                         + a[i * 4 + 1] * b[1 * 4 + j]
                         + a[i * 4 + 2] * b[2 * 4 + j]
                         + a[i * 4 + 3] * b[3 * 4 + j];
        }
    }
    memcpy(out, r, sizeof(r));
}

static void update_mvp(void) {
    if (!g_mvp_dirty) return;
    /* v83: Cache V*P so world-only SetTransform does 1 mat4_mul instead of 2 */
    if (g_vp_dirty) {
        mat4_mul(g_mat_vp, g_st.mat_view, g_st.mat_proj);
        g_vp_dirty = 0;
    }
    mat4_mul(g_st.mat_mvp, g_st.mat_world, g_mat_vp);
    g_mvp_dirty = 0;
}

/* ---- D3D8 Default Render & Texture Stage States ---- */
static void d3d8_reset_states(void) {
    memset(&g_st, 0, sizeof(g_st));
    mat4_identity(g_st.mat_world);
    mat4_identity(g_st.mat_view);
    mat4_identity(g_st.mat_proj);
    mat4_identity(g_st.mat_mvp);
    mat4_identity(g_mat_vp);
    g_mvp_dirty = 0;
    g_vp_dirty = 0;

    g_st.backbuf_w = 1280;
    g_st.backbuf_h = 720;
    g_st.vp_x = 0; g_st.vp_y = 0;
    g_st.vp_w = 1280; g_st.vp_h = 720;
    g_st.vp_minz = 0.0f; g_st.vp_maxz = 1.0f;

    g_st.rs[D3DRS_ZENABLE]          = 1; /* D3DZB_TRUE */
    g_st.rs[D3DRS_FILLMODE]         = 3; /* D3DFILL_SOLID */
    g_st.rs[D3DRS_SHADEMODE]        = 2; /* D3DSHADE_GOURAUD */
    g_st.rs[D3DRS_ZWRITEENABLE]     = 1;
    g_st.rs[D3DRS_ALPHATESTENABLE]  = 0;
    g_st.rs[D3DRS_SRCBLEND]         = 2; /* D3DBLEND_ONE */
    g_st.rs[D3DRS_DESTBLEND]        = 1; /* D3DBLEND_ZERO */
    g_st.rs[D3DRS_CULLMODE]         = 3; /* D3DCULL_CCW */
    g_st.rs[D3DRS_ZFUNC]            = 4; /* D3DCMP_LESSEQUAL */
    g_st.rs[D3DRS_ALPHAREF]         = 0;
    g_st.rs[D3DRS_ALPHAFUNC]        = 8; /* D3DCMP_ALWAYS */
    g_st.rs[D3DRS_ALPHABLENDENABLE] = 0;
    g_st.rs[D3DRS_FOGENABLE]        = 0;
    g_st.rs[D3DRS_FOGCOLOR]         = 0;
    g_st.rs[D3DRS_FOGSTART]         = f32_to_u32(0.0f);
    g_st.rs[D3DRS_FOGEND]           = f32_to_u32(1.0f);
    g_st.rs[D3DRS_FOGDENSITY]       = f32_to_u32(1.0f);
    g_st.rs[D3DRS_TEXTUREFACTOR]    = 0xFFFFFFFFu;
    g_st.rs[D3DRS_LIGHTING]         = 1;
    g_st.rs[D3DRS_COLORVERTEX]      = 1;

    for (int s = 0; s < D3D8_MAX_STAGES; s++) {
        g_st.bound_tex[s] = -1;
        g_st.tss[s][1]  = (s == 0) ? 4u : 1u; /* COLOROP: MODULATE / DISABLE */
        g_st.tss[s][2]  = 2u;                 /* COLORARG1: TEXTURE */
        g_st.tss[s][3]  = 1u;                 /* COLORARG2: CURRENT */
        g_st.tss[s][4]  = (s == 0) ? 2u : 1u; /* ALPHAOP: SELECTARG1 / DISABLE */
        g_st.tss[s][5]  = 2u;                 /* ALPHAARG1: TEXTURE */
        g_st.tss[s][6]  = 1u;                 /* ALPHAARG2: CURRENT */
        g_st.tss[s][13] = 1u;                 /* ADDRESSU: WRAP */
        g_st.tss[s][14] = 1u;                 /* ADDRESSV: WRAP */
        g_st.tss[s][16] = 2u;                 /* MAGFILTER: LINEAR */
        g_st.tss[s][17] = 2u;                 /* MINFILTER: LINEAR */
        g_st.tss[s][18] = 0u;                 /* MIPFILTER: NONE */
    }
}

/* ---- Texture Format Metrics & Endian-Safe ARGB8888 Converter ---- */
static void d3d8_calc_surface_layout(uint32_t fmt, uint32_t w, uint32_t h,
                                     uint32_t *out_pitch, uint32_t *out_size) {
    if (w == 0) w = 1;
    if (h == 0) h = 1;
    if (fmt == D3DFMT_DXT1) {
        uint32_t bw = (w + 3u) >> 2, bh = (h + 3u) >> 2;
        if (bw == 0) bw = 1;
        if (bh == 0) bh = 1;
        *out_pitch = bw * 8u;
        *out_size  = bw * bh * 8u;
    } else if (fmt == D3DFMT_DXT3 || fmt == D3DFMT_DXT5) {
        uint32_t bw = (w + 3u) >> 2, bh = (h + 3u) >> 2;
        if (bw == 0) bw = 1;
        if (bh == 0) bh = 1;
        *out_pitch = bw * 16u;
        *out_size  = bw * bh * 16u;
    } else {
        uint32_t bpp = 4u;
        switch (fmt) {
            case D3DFMT_A8:
            case D3DFMT_L8:       bpp = 1u; break;
            case D3DFMT_R5G6B5:
            case D3DFMT_X1R5G5B5:
            case D3DFMT_A1R5G5B5:
            case D3DFMT_A4R4G4B4:
            case D3DFMT_X4R4G4B4:
            case D3DFMT_A8L8:
            case D3DFMT_D16:      bpp = 2u; break;
            case D3DFMT_R8G8B8:   bpp = 3u; break;
            default:              bpp = 4u; break;
        }
        *out_pitch = w * bpp;
        *out_size  = w * h * bpp;
    }
}

static int d3d8_fmt_supported(uint32_t fmt) {
    switch (fmt) {
        case D3DFMT_R8G8B8:
        case D3DFMT_A8R8G8B8:
        case D3DFMT_X8R8G8B8:
        case D3DFMT_R5G6B5:
        case D3DFMT_X1R5G5B5:
        case D3DFMT_A1R5G5B5:
        case D3DFMT_A4R4G4B4:
        case D3DFMT_X4R4G4B4:
        case D3DFMT_A8:
        case D3DFMT_L8:
        case D3DFMT_A8L8:
        case D3DFMT_D16:
        case D3DFMT_D24S8:
        case D3DFMT_D24X8:
        case D3DFMT_DXT1:
        case D3DFMT_DXT3:
        case D3DFMT_DXT5:
            return 1;
        default:
            return 0;
    }
}

static uint32_t d3d8_rect_byte_offset(uint32_t fmt, uint32_t pitch, uint32_t pRect) {
    if (!pRect) return 0u;
    int32_t left = (int32_t)RD32(pRect + 0u);
    int32_t top  = (int32_t)RD32(pRect + 4u);
    if (left < 0) left = 0;
    if (top  < 0) top  = 0;
    if (fmt == D3DFMT_DXT1) {
        return ((uint32_t)top >> 2) * pitch + ((uint32_t)left >> 2) * 8u;
    }
    if (fmt == D3DFMT_DXT3 || fmt == D3DFMT_DXT5) {
        return ((uint32_t)top >> 2) * pitch + ((uint32_t)left >> 2) * 16u;
    }
    uint32_t bpp = 4u;
    switch (fmt) {
        case D3DFMT_A8:
        case D3DFMT_L8:       bpp = 1u; break;
        case D3DFMT_R5G6B5:
        case D3DFMT_X1R5G5B5:
        case D3DFMT_A1R5G5B5:
        case D3DFMT_A4R4G4B4:
        case D3DFMT_X4R4G4B4:
        case D3DFMT_A8L8:
        case D3DFMT_D16:      bpp = 2u; break;
        case D3DFMT_R8G8B8:   bpp = 3u; break;
        default:              bpp = 4u; break;
    }
    return (uint32_t)top * pitch + (uint32_t)left * bpp;
}

static void d3d8_log_tex_diag(const char *via, int32_t tid, uint32_t lv,
                              uint32_t gaddr, uint32_t pitch, uint32_t extra_fmt,
                              uint32_t cr_ret, int32_t src_sid) {
    static uint32_t s_diag_n = 0u;
    if (lv != 0u || tid < 0 || tid >= D3D8_MAX_TEXTURES) return;
    if (s_diag_n >= 16u && tid != 0 && tid != 6 && tid != 50) return;
    if (s_diag_n >= 24u) return;
    s_diag_n++;
    D3D8Tex *t = &g_texs[tid];
    uint32_t sz = t->mip_size[0];
    uint32_t w0 = gaddr ? RD32(gaddr) : 0u;
    uint32_t mid = (gaddr && sz >= 8u) ? RD32(gaddr + (sz / 2u)) : 0u;
    int touched = -1;
    uint32_t lr_ret = 0u, lr_rect = 0u, lr_fl = 0u;
    if (src_sid >= 0 && src_sid < D3D8_MAX_SURFACES) {
        D3D8Surf *ss = &g_surfs[src_sid];
        lr_ret = ss->lr_ret;
        lr_rect = ss->lr_rect;
        lr_fl = ss->lr_flags;
        if (ss->has_sentinel) {
            touched = (w0 != 0xCAFEBABEu || mid != 0xCAFEBABEu) ? 1 : 0;
            if (w0 == 0xCAFEBABEu) { WR32(gaddr, 0u); w0 = 0u; }
            if (mid == 0xCAFEBABEu && sz >= 8u) { WR32(gaddr + (sz / 2u), 0u); mid = 0u; }
            ss->has_sentinel = 0;
        }
    }
    uint32_t nz = 0u;
    uint32_t scan = (sz < 256u) ? sz : 256u;
    for (uint32_t i = 0; i < scan; i++) {
        if (RD8(gaddr + i) != 0u) nz++;
    }
    igi2_logf("TEX_DIAG", "#%u ms=%u via=%s tid=%d %ux%u fmt=0x%X nz256=%u w0=0x%08X mid=0x%08X tch=%d cr=0x%08X lr=0x%08X rect=0x%X fl=0x%X",
              (unsigned)s_diag_n, (unsigned)ps3_get_ticks_ms(), via, (int)tid,
              (unsigned)t->width, (unsigned)t->height, (unsigned)t->format,
              (unsigned)nz, (unsigned)w0, (unsigned)mid, touched,
              (unsigned)cr_ret, (unsigned)lr_ret, (unsigned)lr_rect, (unsigned)lr_fl);
    (void)pitch; (void)extra_fmt;
}

static inline uint16_t d3d8_tex_le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
static inline uint32_t d3d8_tex_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void d3d8_upload_texture_from_addr(int32_t tid, uint32_t level, uint32_t gaddr, uint32_t pitch) {
    if (tid < 0 || tid >= D3D8_MAX_TEXTURES || !g_texs[tid].used) return;
    if (!g_backend.on_tex_upload || level >= 12 || !gaddr) return;
    D3D8Tex *t = &g_texs[tid];
    uint32_t w = t->width >> level;  if (w == 0) w = 1;
    uint32_t h = t->height >> level; if (h == 0) h = 1;

    /* v40: DXT1/3/5 zero-copy single-page fast path (eliminates byte-by-byte RD8!) */
    if (t->format == D3DFMT_DXT1 || t->format == D3DFMT_DXT3 || t->format == D3DFMT_DXT5) {
        uint32_t sz = t->mip_size[level];
        uint32_t pg = (gaddr >> GUEST_PAGE_SHIFT) & (GUEST_NUM_PAGES - 1u);
        uint32_t off = gaddr & GUEST_PAGE_MASK;
        uint8_t *page_ptr = g_guest_pages[pg];
        if (page_ptr && sz > 0u && (off + sz) <= GUEST_PAGE_SIZE) {
            g_backend.on_tex_upload(tid, level, w, h, t->format, page_ptr + off, sz, 0);
            return;
        }
        uint32_t words = (sz + 3u) >> 2;
        if (words > g_tex_cap) {
            uint32_t *nb = (uint32_t *)realloc(g_tex_scratch, (size_t)words * 4u);
            if (!nb) return;
            g_tex_scratch = nb;
            g_tex_cap = words;
        }
        uint8_t *dst = (uint8_t *)g_tex_scratch;
        for (uint32_t i = 0; i < sz; i++) dst[i] = RD8(gaddr + i);
        g_backend.on_tex_upload(tid, level, w, h, t->format, dst, sz, 0);
        return;
    }

    /* Uncompressed formats: convert endian-safely to native 0xAARRGGBB */
    uint32_t npix = w * h;
    if (npix > g_tex_cap) {
        uint32_t *nb = (uint32_t *)realloc(g_tex_scratch, (size_t)npix * 4u);
        if (!nb) return;
        g_tex_scratch = nb;
        g_tex_cap = npix;
    }
    if (pitch == 0u) pitch = t->mip_pitch[level];
    uint32_t bpp = 4u;
    if (t->format == D3DFMT_R8G8B8) bpp = 3u;
    else if (t->format == D3DFMT_R5G6B5 || t->format == D3DFMT_A1R5G5B5 || t->format == D3DFMT_X1R5G5B5 ||
             t->format == D3DFMT_A4R4G4B4 || t->format == D3DFMT_X4R4G4B4 || t->format == D3DFMT_A8L8) bpp = 2u;
    else if (t->format == D3DFMT_A8 || t->format == D3DFMT_L8) bpp = 1u;
    uint32_t span = (h > 0u) ? ((h - 1u) * pitch + w * bpp) : 0u;
    uint32_t pg = (gaddr >> GUEST_PAGE_SHIFT) & (GUEST_NUM_PAGES - 1u);
    uint32_t off = gaddr & GUEST_PAGE_MASK;
    uint8_t *page_ptr = g_guest_pages[pg];
    const uint8_t *fp = (page_ptr && span > 0u && (off + span) <= GUEST_PAGE_SIZE) ? (page_ptr + off) : NULL;

    /* v74: 4-byte word-stride raw guest hash + g_diag_tex_skipped telemetry */
    if (fp && span >= 4u) {
        uint64_t rh = 14695981039346656037ULL ^ ((uint64_t)t->format << 32) ^ ((uint64_t)w << 16) ^ (uint64_t)h;
        uint32_t step = (span > 4096u) ? ((span >> 8) & ~3u) : 4u;
        if (step < 4u) step = 4u;
        for (uint32_t b = 0u; b + 4u <= span; b += step) {
            uint32_t wv;
            memcpy(&wv, fp + b, 4u);
            rh ^= (uint64_t)wv;
            rh *= 1099511628211ULL;
        }
        uint32_t tail_wv;
        memcpy(&tail_wv, fp + span - 4u, 4u);
        rh ^= (uint64_t)tail_wv;
        rh *= 1099511628211ULL;
        if (rh == 0ULL) rh = 1ULL;
        if (t->raw_hash[level] == rh && t->raw_span[level] == span) {
            g_diag_tex_skipped++;
            return;
        }
        t->raw_hash[level] = rh;
        t->raw_span[level] = span;
    } else {
        t->raw_hash[level] = 0ULL;
        t->raw_span[level] = 0u;
    }

    if (fp) {
        for (uint32_t y = 0; y < h; y++) {
            const uint8_t *rp = fp + y * pitch;
            uint32_t *out = g_tex_scratch + y * w;
            switch (t->format) {
                case D3DFMT_A8R8G8B8:
                    for (uint32_t x = 0; x < w; x++) out[x] = d3d8_tex_le32(rp + x * 4u);
                    break;
                case D3DFMT_X8R8G8B8:
                    for (uint32_t x = 0; x < w; x++) out[x] = 0xFF000000u | d3d8_tex_le32(rp + x * 4u);
                    break;
                case D3DFMT_R8G8B8:
                    for (uint32_t x = 0; x < w; x++) {
                        uint32_t b = rp[x * 3u + 0u];
                        uint32_t g = rp[x * 3u + 1u];
                        uint32_t r = rp[x * 3u + 2u];
                        out[x] = 0xFF000000u | (r << 16) | (g << 8) | b;
                    }
                    break;
                case D3DFMT_R5G6B5:
                    for (uint32_t x = 0; x < w; x++) {
                        uint16_t p = d3d8_tex_le16(rp + x * 2u);
                        uint32_t r = ((p >> 11) & 0x1Fu); r = (r << 3) | (r >> 2);
                        uint32_t g = ((p >>  5) & 0x3Fu); g = (g << 2) | (g >> 4);
                        uint32_t b = ( p        & 0x1Fu); b = (b << 3) | (b >> 2);
                        out[x] = 0xFF000000u | (r << 16) | (g << 8) | b;
                    }
                    break;
                case D3DFMT_A1R5G5B5:
                case D3DFMT_X1R5G5B5:
                    for (uint32_t x = 0; x < w; x++) {
                        uint16_t p = d3d8_tex_le16(rp + x * 2u);
                        uint32_t a = (t->format == D3DFMT_X1R5G5B5) ? 0xFFu : ((p & 0x8000u) ? 0xFFu : 0u);
                        uint32_t r = ((p >> 10) & 0x1Fu); r = (r << 3) | (r >> 2);
                        uint32_t g = ((p >>  5) & 0x1Fu); g = (g << 3) | (g >> 2);
                        uint32_t b = ( p        & 0x1Fu); b = (b << 3) | (b >> 2);
                        out[x] = (a << 24) | (r << 16) | (g << 8) | b;
                    }
                    break;
                case D3DFMT_A4R4G4B4:
                case D3DFMT_X4R4G4B4:
                    for (uint32_t x = 0; x < w; x++) {
                        uint16_t p = d3d8_tex_le16(rp + x * 2u);
                        uint32_t a = (t->format == D3DFMT_X4R4G4B4) ? 0xFFu : (((p >> 12) & 0xFu) * 17u);
                        uint32_t r = ((p >>  8) & 0xFu) * 17u;
                        uint32_t g = ((p >>  4) & 0xFu) * 17u;
                        uint32_t b = ( p        & 0xFu) * 17u;
                        out[x] = (a << 24) | (r << 16) | (g << 8) | b;
                    }
                    break;
                case D3DFMT_A8:
                    for (uint32_t x = 0; x < w; x++) {
                        uint32_t a = rp[x];
                        out[x] = (a << 24) | 0x00FFFFFFu;
                    }
                    break;
                case D3DFMT_L8:
                    for (uint32_t x = 0; x < w; x++) {
                        uint32_t l = rp[x];
                        out[x] = 0xFF000000u | (l << 16) | (l << 8) | l;
                    }
                    break;
                case D3DFMT_A8L8:
                    for (uint32_t x = 0; x < w; x++) {
                        uint16_t p = d3d8_tex_le16(rp + x * 2u);
                        uint32_t l = p & 0xFFu;
                        uint32_t a = (p >> 8) & 0xFFu;
                        out[x] = (a << 24) | (l << 16) | (l << 8) | l;
                    }
                    break;
                default:
                    for (uint32_t x = 0; x < w; x++) out[x] = 0xFFFFFFFFu;
                    break;
            }
        }
        g_backend.on_tex_upload(tid, level, w, h, D3DFMT_A8R8G8B8, g_tex_scratch, npix * 4u, 1);
        return;
    }

    for (uint32_t y = 0; y < h; y++) {
        uint32_t row = gaddr + y * pitch;
        uint32_t *out = g_tex_scratch + y * w;
        switch (t->format) {
            case D3DFMT_A8R8G8B8:
                for (uint32_t x = 0; x < w; x++) out[x] = RD32(row + x * 4u);
                break;
            case D3DFMT_X8R8G8B8:
                for (uint32_t x = 0; x < w; x++) out[x] = 0xFF000000u | RD32(row + x * 4u);
                break;
            case D3DFMT_R8G8B8:
                for (uint32_t x = 0; x < w; x++) {
                    uint32_t b = RD8(row + x * 3u + 0u);
                    uint32_t g = RD8(row + x * 3u + 1u);
                    uint32_t r = RD8(row + x * 3u + 2u);
                    out[x] = 0xFF000000u | (r << 16) | (g << 8) | b;
                }
                break;
            case D3DFMT_R5G6B5:
                for (uint32_t x = 0; x < w; x++) {
                    uint16_t p = RD16(row + x * 2u);
                    uint32_t r = ((p >> 11) & 0x1Fu); r = (r << 3) | (r >> 2);
                    uint32_t g = ((p >>  5) & 0x3Fu); g = (g << 2) | (g >> 4);
                    uint32_t b = ( p        & 0x1Fu); b = (b << 3) | (b >> 2);
                    out[x] = 0xFF000000u | (r << 16) | (g << 8) | b;
                }
                break;
            case D3DFMT_A1R5G5B5:
            case D3DFMT_X1R5G5B5:
                for (uint32_t x = 0; x < w; x++) {
                    uint16_t p = RD16(row + x * 2u);
                    uint32_t a = (t->format == D3DFMT_X1R5G5B5) ? 0xFFu : ((p & 0x8000u) ? 0xFFu : 0u);
                    uint32_t r = ((p >> 10) & 0x1Fu); r = (r << 3) | (r >> 2);
                    uint32_t g = ((p >>  5) & 0x1Fu); g = (g << 3) | (g >> 2);
                    uint32_t b = ( p        & 0x1Fu); b = (b << 3) | (b >> 2);
                    out[x] = (a << 24) | (r << 16) | (g << 8) | b;
                }
                break;
            case D3DFMT_A4R4G4B4:
            case D3DFMT_X4R4G4B4:
                for (uint32_t x = 0; x < w; x++) {
                    uint16_t p = RD16(row + x * 2u);
                    uint32_t a = (t->format == D3DFMT_X4R4G4B4) ? 0xFFu : (((p >> 12) & 0xFu) * 17u);
                    uint32_t r = ((p >>  8) & 0xFu) * 17u;
                    uint32_t g = ((p >>  4) & 0xFu) * 17u;
                    uint32_t b = ( p        & 0xFu) * 17u;
                    out[x] = (a << 24) | (r << 16) | (g << 8) | b;
                }
                break;
            case D3DFMT_A8:
                for (uint32_t x = 0; x < w; x++) {
                    uint32_t a = RD8(row + x);
                    out[x] = (a << 24) | 0x00FFFFFFu;
                }
                break;
            case D3DFMT_L8:
                for (uint32_t x = 0; x < w; x++) {
                    uint32_t l = RD8(row + x);
                    out[x] = 0xFF000000u | (l << 16) | (l << 8) | l;
                }
                break;
            case D3DFMT_A8L8:
                for (uint32_t x = 0; x < w; x++) {
                    uint16_t p = RD16(row + x * 2u);
                    uint32_t l = p & 0xFFu;
                    uint32_t a = (p >> 8) & 0xFFu;
                    out[x] = (a << 24) | (l << 16) | (l << 8) | l;
                }
                break;
            default:
                for (uint32_t x = 0; x < w; x++) out[x] = 0xFFFFFFFFu;
                break;
        }
    }
    g_backend.on_tex_upload(tid, level, w, h, D3DFMT_A8R8G8B8, g_tex_scratch, npix * 4u, 1);
}

static void d3d8_upload_texture_level(int32_t tid, uint32_t level) {
    if (tid < 0 || tid >= D3D8_MAX_TEXTURES || !g_texs[tid].used || level >= 12) return;
    d3d8_upload_texture_from_addr(tid, level, g_texs[tid].guest_mips[level], g_texs[tid].mip_pitch[level]);
}

/* ---- FVF Vertex Unpacker ---- */
static uint32_t d3d8_prim_to_verts(uint32_t prim_type, uint32_t prim_count) {
    switch (prim_type) {
        case 1: return prim_count;          /* POINTLIST */
        case 2: return prim_count * 2u;     /* LINELIST */
        case 3: return prim_count + 1u;     /* LINESTRIP */
        case 4: return prim_count * 3u;     /* TRIANGLELIST */
        case 5: return prim_count + 2u;     /* TRIANGLESTRIP */
        case 6: return prim_count + 2u;     /* TRIANGLEFAN */
        default: return 0;
    }
}

static uint32_t d3d8_fvf_tex_floats(uint32_t fvf, uint32_t stage) {
    uint32_t bits = (fvf >> (16u + stage * 2u)) & 3u;
    switch (bits) {
        case 0: return 2u; /* D3DFVF_TEXCOORDSIZE2 */
        case 1: return 3u; /* D3DFVF_TEXCOORDSIZE3 */
        case 2: return 4u; /* D3DFVF_TEXCOORDSIZE4 */
        case 3: return 1u; /* D3DFVF_TEXCOORDSIZE1 */
        default: return 2u;
    }
}

static uint32_t d3d8_fvf_stride(uint32_t fvf) {
    uint32_t s = 0;
    uint32_t pos = fvf & D3DFVF_POSITION_MASK;
    if (pos == D3DFVF_XYZ)         s += 12u;
    else if (pos == D3DFVF_XYZRHW) s += 16u;
    else if (pos == D3DFVF_XYZB1)  s += 16u;
    else if (pos == D3DFVF_XYZB2)  s += 20u;
    else if (pos == D3DFVF_XYZB3)  s += 24u;
    else if (pos == D3DFVF_XYZB4)  s += 28u;
    else if (pos == D3DFVF_XYZB5)  s += 32u;
    if (fvf & D3DFVF_NORMAL)   s += 12u;
    if (fvf & D3DFVF_PSIZE)    s += 4u;
    if (fvf & D3DFVF_DIFFUSE)  s += 4u;
    if (fvf & D3DFVF_SPECULAR) s += 4u;
    uint32_t tc = (fvf & D3DFVF_TEXCOUNT_MASK) >> D3DFVF_TEXCOUNT_SHIFT;
    for (uint32_t i = 0; i < tc; i++) s += d3d8_fvf_tex_floats(fvf, i) * 4u;
    return s;
}

static inline uint16_t fast_le16(const uint8_t *p) {
    uint16_t v;
    memcpy(&v, p, 2u);
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    return __builtin_bswap16(v);
#else
    return v;
#endif
}
typedef uint32_t __attribute__((may_alias)) d3d8_u32_a;
static inline uint32_t fast_le32(const uint8_t *p) {
#if defined(__lv2ppu__) || defined(__powerpc64__)
    uint32_t v;
    __asm__ ("lwbrx %0, 0, %1" : "=r"(v) : "r"(p), "m"(*(const d3d8_u32_a *)p));
    return v;
#elif defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    uint32_t v;
    memcpy(&v, p, 4u);
    return __builtin_bswap32(v);
#else
    uint32_t v;
    memcpy(&v, p, 4u);
    return v;
#endif
}
static inline float fast_f32(const uint8_t *p) {
    return u32_to_f32(fast_le32(p));
}

static int d3d8_unpack_verts_to(D3D8Vert *dst, uint32_t guest_vptr, uint32_t stride, uint32_t fvf, uint32_t count) {
    if (!dst || count == 0) return 0;
    if (stride == 0) stride = d3d8_fvf_stride(fvf);
    if (stride == 0) return 0;

    uint32_t pos_type = fvf & D3DFVF_POSITION_MASK;
    uint32_t tc = (fvf & D3DFVF_TEXCOUNT_MASK) >> D3DFVF_TEXCOUNT_SHIFT;
    uint8_t  tc_clamp = (uint8_t)(tc > 2u ? 2u : tc);
    float sx = (g_st.backbuf_w > 0) ? (1280.0f / (float)g_st.backbuf_w) : 1.0f;
    float sy = (g_st.backbuf_h > 0) ? (720.0f  / (float)g_st.backbuf_h) : 1.0f;

    /* Precompute FVF field offsets once per draw call instead of per vertex */
    uint32_t off_pos = 0u;
    uint32_t cur = 0u;
    if (pos_type == D3DFVF_XYZRHW) cur = 16u;
    else if (pos_type != 0u) {
        cur = 12u;
        if (pos_type >= D3DFVF_XYZB1) cur += ((pos_type - D3DFVF_XYZB1) / 2u + 1u) * 4u;
    }
    int has_norm = (fvf & D3DFVF_NORMAL) != 0u;
    uint32_t off_norm = cur;
    if (has_norm) cur += 12u;
    if (fvf & D3DFVF_PSIZE) cur += 4u;
    int has_diff = (fvf & D3DFVF_DIFFUSE) != 0u;
    uint32_t off_diff = cur;
    if (has_diff) cur += 4u;
    if (fvf & D3DFVF_SPECULAR) cur += 4u;
    uint32_t off_uv0 = cur;
    uint32_t nf0 = (tc >= 1u) ? d3d8_fvf_tex_floats(fvf, 0u) : 0u;
    uint32_t off_uv1 = off_uv0 + nf0 * 4u;
    uint32_t nf1 = (tc >= 2u) ? d3d8_fvf_tex_floats(fvf, 1u) : 0u;
    (void)off_pos;

    /* Direct single-page fast path (99.9% of all draws) */
    uint32_t total_bytes = count * stride;
    uint32_t pg_idx = (guest_vptr >> GUEST_PAGE_SHIFT) & (GUEST_NUM_PAGES - 1u);
    uint32_t pg_off = guest_vptr & GUEST_PAGE_MASK;
    uint8_t *page_ptr = g_guest_pages[pg_idx];
    if (page_ptr && total_bytes >= count && (pg_off + total_bytes) <= GUEST_PAGE_SIZE) {
        const uint8_t *src = page_ptr + pg_off;
        uint8_t hn = (uint8_t)has_norm;
        uint8_t hd = (uint8_t)has_diff;

        /* v18 Fast Path A: zero-LHS integer-only lwbrx->stw copies (bypasses GPR->stack->FPR stalls on Cell PPU) */
        if (pos_type != 0u && pos_type != D3DFVF_XYZRHW && tc >= 1u && nf0 >= 2u && (tc == 1u || nf1 >= 2u)) {
            const uint32_t k_one_f = 0x3F800000u; /* 1.0f bit pattern */
            uint32_t flags_w;
            {
                uint8_t fl[4] = { 0u, hn, hd, (tc == 1u) ? 1u : tc_clamp };
                memcpy(&flags_w, fl, 4u);
            }
            if (tc == 1u) {
                if (has_diff) {
                    for (uint32_t i = 0; i < count; i++, src += stride) {
                        D3D8Vert *v = &dst[i];
                        uint32_t px = fast_le32(src + 0u);
                        uint32_t py = fast_le32(src + 4u);
                        uint32_t pz = fast_le32(src + 8u);
                        uint32_t df = fast_le32(src + off_diff);
                        uint32_t u0 = fast_le32(src + off_uv0);
                        uint32_t v0 = fast_le32(src + off_uv0 + 4u);
                        *(d3d8_u32_a *)&v->px = px;
                        *(d3d8_u32_a *)&v->py = py;
                        *(d3d8_u32_a *)&v->pz = pz;
                        *(d3d8_u32_a *)&v->rhw = k_one_f;
                        if (has_norm) {
                            *(d3d8_u32_a *)&v->nx = fast_le32(src + off_norm + 0u);
                            *(d3d8_u32_a *)&v->ny = fast_le32(src + off_norm + 4u);
                            *(d3d8_u32_a *)&v->nz = fast_le32(src + off_norm + 8u);
                        }
                        v->diffuse = df;
                        *(d3d8_u32_a *)&v->u0 = u0;
                        *(d3d8_u32_a *)&v->v0 = v0;
                        *(d3d8_u32_a *)&v->u1 = u0;
                        *(d3d8_u32_a *)&v->v1 = v0;
                        *(d3d8_u32_a *)&v->is_rhw = flags_w;
                    }
                } else {
                    for (uint32_t i = 0; i < count; i++, src += stride) {
                        D3D8Vert *v = &dst[i];
                        uint32_t px = fast_le32(src + 0u);
                        uint32_t py = fast_le32(src + 4u);
                        uint32_t pz = fast_le32(src + 8u);
                        uint32_t u0 = fast_le32(src + off_uv0);
                        uint32_t v0 = fast_le32(src + off_uv0 + 4u);
                        *(d3d8_u32_a *)&v->px = px;
                        *(d3d8_u32_a *)&v->py = py;
                        *(d3d8_u32_a *)&v->pz = pz;
                        *(d3d8_u32_a *)&v->rhw = k_one_f;
                        if (has_norm) {
                            *(d3d8_u32_a *)&v->nx = fast_le32(src + off_norm + 0u);
                            *(d3d8_u32_a *)&v->ny = fast_le32(src + off_norm + 4u);
                            *(d3d8_u32_a *)&v->nz = fast_le32(src + off_norm + 8u);
                        }
                        v->diffuse = 0xFFFFFFFFu;
                        *(d3d8_u32_a *)&v->u0 = u0;
                        *(d3d8_u32_a *)&v->v0 = v0;
                        *(d3d8_u32_a *)&v->u1 = u0;
                        *(d3d8_u32_a *)&v->v1 = v0;
                        *(d3d8_u32_a *)&v->is_rhw = flags_w;
                    }
                }
            } else {
                if (has_diff) {
                    for (uint32_t i = 0; i < count; i++, src += stride) {
                        D3D8Vert *v = &dst[i];
                        uint32_t px = fast_le32(src + 0u);
                        uint32_t py = fast_le32(src + 4u);
                        uint32_t pz = fast_le32(src + 8u);
                        uint32_t df = fast_le32(src + off_diff);
                        uint32_t u0 = fast_le32(src + off_uv0);
                        uint32_t v0 = fast_le32(src + off_uv0 + 4u);
                        uint32_t u1 = fast_le32(src + off_uv1);
                        uint32_t v1 = fast_le32(src + off_uv1 + 4u);
                        *(d3d8_u32_a *)&v->px = px;
                        *(d3d8_u32_a *)&v->py = py;
                        *(d3d8_u32_a *)&v->pz = pz;
                        *(d3d8_u32_a *)&v->rhw = k_one_f;
                        if (has_norm) {
                            *(d3d8_u32_a *)&v->nx = fast_le32(src + off_norm + 0u);
                            *(d3d8_u32_a *)&v->ny = fast_le32(src + off_norm + 4u);
                            *(d3d8_u32_a *)&v->nz = fast_le32(src + off_norm + 8u);
                        }
                        v->diffuse = df;
                        *(d3d8_u32_a *)&v->u0 = u0;
                        *(d3d8_u32_a *)&v->v0 = v0;
                        *(d3d8_u32_a *)&v->u1 = u1;
                        *(d3d8_u32_a *)&v->v1 = v1;
                        *(d3d8_u32_a *)&v->is_rhw = flags_w;
                    }
                } else {
                    for (uint32_t i = 0; i < count; i++, src += stride) {
                        D3D8Vert *v = &dst[i];
                        uint32_t px = fast_le32(src + 0u);
                        uint32_t py = fast_le32(src + 4u);
                        uint32_t pz = fast_le32(src + 8u);
                        uint32_t u0 = fast_le32(src + off_uv0);
                        uint32_t v0 = fast_le32(src + off_uv0 + 4u);
                        uint32_t u1 = fast_le32(src + off_uv1);
                        uint32_t v1 = fast_le32(src + off_uv1 + 4u);
                        *(d3d8_u32_a *)&v->px = px;
                        *(d3d8_u32_a *)&v->py = py;
                        *(d3d8_u32_a *)&v->pz = pz;
                        *(d3d8_u32_a *)&v->rhw = k_one_f;
                        if (has_norm) {
                            *(d3d8_u32_a *)&v->nx = fast_le32(src + off_norm + 0u);
                            *(d3d8_u32_a *)&v->ny = fast_le32(src + off_norm + 4u);
                            *(d3d8_u32_a *)&v->nz = fast_le32(src + off_norm + 8u);
                        }
                        v->diffuse = 0xFFFFFFFFu;
                        *(d3d8_u32_a *)&v->u0 = u0;
                        *(d3d8_u32_a *)&v->v0 = v0;
                        *(d3d8_u32_a *)&v->u1 = u1;
                        *(d3d8_u32_a *)&v->v1 = v1;
                        *(d3d8_u32_a *)&v->is_rhw = flags_w;
                    }
                }
            }
            return 1;
        }

        /* v14 Fast Path B: 2D XYZRHW HUD/UI draws */
        if (pos_type == D3DFVF_XYZRHW && tc <= 1u && (tc == 0u || nf0 >= 2u)) {
            for (uint32_t i = 0; i < count; i++, src += stride) {
                D3D8Vert *v = &dst[i];
                v->px = fast_f32(src + 0u) * sx;
                v->py = fast_f32(src + 4u) * sy;
                v->pz = fast_f32(src + 8u);
                v->rhw = fast_f32(src + 12u);
                v->diffuse = has_diff ? fast_le32(src + off_diff) : 0xFFFFFFFFu;
                float u0 = (tc == 1u) ? fast_f32(src + off_uv0) : 0.0f;
                float v0 = (tc == 1u) ? fast_f32(src + off_uv0 + 4u) : 0.0f;
                v->u0 = u0; v->v0 = v0;
                v->u1 = u0; v->v1 = v0;
                v->tex_count = tc_clamp;
                v->is_rhw = 1u;
                v->has_normal = hn;
                v->has_diffuse = hd;
            }
            return 1;
        }

        /* General single-page fallback */
        for (uint32_t i = 0; i < count; i++, src += stride) {
            D3D8Vert *v = &dst[i];
            if (pos_type == D3DFVF_XYZRHW) {
                v->px = fast_f32(src + 0u) * sx;
                v->py = fast_f32(src + 4u) * sy;
                v->pz = fast_f32(src + 8u);
                v->rhw = fast_f32(src + 12u);
                v->is_rhw = 1u;
            } else if (pos_type != 0u) {
                v->px = fast_f32(src + 0u);
                v->py = fast_f32(src + 4u);
                v->pz = fast_f32(src + 8u);
                v->rhw = 1.0f;
                v->is_rhw = 0u;
            } else {
                v->px = v->py = v->pz = 0.0f;
                v->rhw = 1.0f;
                v->is_rhw = 0u;
            }
            v->has_normal = hn;
            if (has_norm) {
                v->nx = fast_f32(src + off_norm + 0u);
                v->ny = fast_f32(src + off_norm + 4u);
                v->nz = fast_f32(src + off_norm + 8u);
            }
            if (has_diff) {
                v->diffuse = fast_le32(src + off_diff);
                v->has_diffuse = 1u;
            } else {
                v->diffuse = 0xFFFFFFFFu;
                v->has_diffuse = 0u;
            }
            v->tex_count = tc_clamp;
            if (tc >= 1u) {
                v->u0 = fast_f32(src + off_uv0);
                v->v0 = (nf0 >= 2u) ? fast_f32(src + off_uv0 + 4u) : 0.0f;
            } else {
                v->u0 = 0.0f; v->v0 = 0.0f;
            }
            if (tc >= 2u) {
                v->u1 = fast_f32(src + off_uv1);
                v->v1 = (nf1 >= 2u) ? fast_f32(src + off_uv1 + 4u) : 0.0f;
            } else {
                v->u1 = v->u0; v->v1 = v->v0;
            }
        }
        return 1;
    }

    /* Cross-page fallback path */
    for (uint32_t i = 0; i < count; i++) {
        uint32_t p = guest_vptr + i * stride;
        D3D8Vert *v = &dst[i];
        v->rhw = 1.0f;
        v->diffuse = 0xFFFFFFFFu;
        v->specular = 0x00000000u;
        v->tex_count = tc_clamp;
        v->is_rhw = 0u;
        v->has_normal = (uint8_t)has_norm;
        v->has_diffuse = (uint8_t)has_diff;

        if (pos_type == D3DFVF_XYZRHW) {
            v->px = rd_f32(p + 0u) * sx;
            v->py = rd_f32(p + 4u) * sy;
            v->pz = rd_f32(p + 8u);
            v->rhw = rd_f32(p + 12u);
            v->is_rhw = 1u;
        } else if (pos_type != 0u) {
            v->px = rd_f32(p + 0u);
            v->py = rd_f32(p + 4u);
            v->pz = rd_f32(p + 8u);
        } else {
            v->px = v->py = v->pz = 0.0f;
        }
        if (has_norm) {
            v->nx = rd_f32(p + off_norm + 0u);
            v->ny = rd_f32(p + off_norm + 4u);
            v->nz = rd_f32(p + off_norm + 8u);
        }
        if (has_diff) v->diffuse = RD32(p + off_diff);
        if (tc >= 1u) {
            v->u0 = rd_f32(p + off_uv0);
            v->v0 = (nf0 >= 2u) ? rd_f32(p + off_uv0 + 4u) : 0.0f;
        } else {
            v->u0 = 0.0f; v->v0 = 0.0f;
        }
        if (tc >= 2u) {
            v->u1 = rd_f32(p + off_uv1);
            v->v1 = (nf1 >= 2u) ? rd_f32(p + off_uv1 + 4u) : 0.0f;
        } else {
            v->u1 = v->u0; v->v1 = v->v0;
        }
    }
    return 1;
}

static int d3d8_unpack_verts(uint32_t guest_vptr, uint32_t stride, uint32_t fvf, uint32_t count) {
    if (count == 0) return 0;
    if (stride == 0) stride = d3d8_fvf_stride(fvf);
    if (stride == 0) return 0;
    if (count > g_vert_cap) {
        D3D8Vert *nb = (D3D8Vert *)realloc(g_vert_scratch, (size_t)count * sizeof(D3D8Vert));
        if (!nb) return 0;
        g_vert_scratch = nb;
        g_vert_cap = count;
    }
    return d3d8_unpack_verts_to(g_vert_scratch, guest_vptr, stride, fvf, count);
}

static const D3D8Vert *d3d8_vb_get_verts(int32_t vbid, uint32_t vbase, uint32_t count,
                                         uint32_t stride, uint32_t fvf) {
    if (vbid < 0 || vbid >= D3D8_MAX_VBS || !g_vbs[vbid].used || count == 0u) return NULL;
    D3D8VB *vb = &g_vbs[vbid];
    if (stride == 0u) stride = d3d8_fvf_stride(fvf);
    if (stride == 0u) return NULL;

    /* v76: never freeze dynamic VBs (e.g. viewmodel weapon/skinned buffers) in static cache */
    if (!vb->vb_dynamic && vb->length >= stride && (g_d3d8_frame_num - vb->vb_last_lock_frame) >= 2u) {
        uint32_t total_v = vb->length / stride;
        if (!vb->vb_dirty && vb->cache_verts &&
            vb->cache_fvf == fvf && vb->cache_stride == stride &&
            vb->cache_bb_w == g_st.backbuf_w && vb->cache_bb_h == g_st.backbuf_h &&
            vbase <= vb->cache_count && count <= (vb->cache_count - vbase)) {
            g_vb_cache_hits++;
            return &vb->cache_verts[vbase];
        }
        if (total_v > 0u && total_v <= 65536u &&
            vbase <= total_v && count <= (total_v - vbase)) {
            uint32_t need = total_v * (uint32_t)sizeof(D3D8Vert);
            uint32_t cur_sz = vb->cache_verts ? (vb->cache_count * (uint32_t)sizeof(D3D8Vert)) : 0u;
            if ((g_vb_cache_bytes - cur_sz + need) <= D3D8_VB_CACHE_MAX_BYTES) {
                d3d8_vb_free_cache(vb);
                D3D8Vert *buf = (D3D8Vert *)malloc((size_t)need);
                if (buf) {
                    if (d3d8_unpack_verts_to(buf, vb->guest_data, stride, fvf, total_v)) {
                        vb->cache_verts  = buf;
                        vb->cache_count  = total_v;
                        vb->cache_fvf    = fvf;
                        vb->cache_stride = stride;
                        vb->cache_bb_w   = g_st.backbuf_w;
                        vb->cache_bb_h   = g_st.backbuf_h;
                        vb->vb_dirty     = 0u;
                        g_vb_cache_bytes += need;
                        g_vb_cache_fills++;
                        return &vb->cache_verts[vbase];
                    }
                    free(buf);
                }
            }
        }
    }
    g_vb_cache_miss++;
    g_unp_vbm_verts += count;
    if (d3d8_unpack_verts(vb->guest_data + vbase * stride, stride, fvf, count)) {
        return g_vert_scratch;
    }
    return NULL;
}

/* v78: Evaluate D3D8 fixed-function lighting for lit normal-bearing vertices (hd=0, lg=1) */
static const D3D8Vert *d3d8_apply_ff_lighting(const D3D8Vert *in_verts, uint32_t count) {
    if (!in_verts || count == 0u) return in_verts;
    if (!g_st.rs[137u] || in_verts[0].is_rhw || in_verts[0].has_diffuse || !in_verts[0].has_normal) {
        return in_verts;
    }
    uint32_t en_idx[D3D8_MAX_LIGHTS];
    uint32_t n_en = 0u;
    for (uint32_t i = 0u; i < D3D8_MAX_LIGHTS; i++) {
        if (g_light_en[i] && g_lights[i].Type >= 1u && g_lights[i].Type <= 3u) en_idx[n_en++] = i;
    }
    /* v81: Fast bailout when 0 lights enabled (ps3_rsx.c applies amb_rgba on GPU at 0ms CPU!) */
    if (n_en == 0u) return in_verts;

    D3D8Vert *dst = g_vert_scratch;
    if (in_verts != g_vert_scratch) {
        if (count > g_vert_cap) {
            uint32_t nc = (count + 255u) & ~255u;
            D3D8Vert *nb = (D3D8Vert *)realloc(g_vert_scratch, (size_t)nc * sizeof(D3D8Vert));
            if (!nb) return in_verts;
            g_vert_scratch = nb;
            g_vert_cap = nc;
        }
        dst = g_vert_scratch;
        memcpy(dst, in_verts, (size_t)count * sizeof(D3D8Vert));
    }

    uint32_t amb = g_st.rs[139u];
    uint32_t ar = (amb >> 16) & 0xFFu;
    uint32_t ag = (amb >>  8) & 0xFFu;
    uint32_t ab = (amb >>  0) & 0xFFu;
    /* v83: Match ps3_rsx.c 56u ambient floor uniformly (stops brightness popping when n_en toggles 0<->1) */
    ar = 56u + ((ar * 199u + 127u) / 255u);
    ag = 56u + ((ag * 199u + 127u) / 255u);
    ab = 56u + ((ab * 199u + 127u) / 255u);
    float ga_r = (float)ar * (1.0f / 255.0f);
    float ga_g = (float)ag * (1.0f / 255.0f);
    float ga_b = (float)ab * (1.0f / 255.0f);
    float base_r = g_material.Emissive.r + g_material.Ambient.r * ga_r;
    float base_g = g_material.Emissive.g + g_material.Ambient.g * ga_g;
    float base_b = g_material.Emissive.b + g_material.Ambient.b * ga_b;
    float mat_a  = g_material.Diffuse.a;
    if (mat_a < 0.0f) mat_a = 0.0f; else if (mat_a > 1.0f) mat_a = 1.0f;
    uint32_t a_byte = ((uint32_t)(mat_a * 255.0f + 0.5f)) << 24;

    const float *m = g_st.mat_world;
    float ldir[D3D8_MAX_LIGHTS][3];
    float lcos_phi[D3D8_MAX_LIGHTS];
    float lcos_th[D3D8_MAX_LIGHTS];
    for (uint32_t k = 0u; k < n_en; k++) {
        const D3D8Light *L = &g_lights[en_idx[k]];
        float dx = -L->Direction[0], dy = -L->Direction[1], dz = -L->Direction[2];
        float len2 = dx * dx + dy * dy + dz * dz;
        float inv = (len2 > 1e-12f) ? (1.0f / sqrtf(len2)) : 0.0f;
        ldir[k][0] = dx * inv; ldir[k][1] = dy * inv; ldir[k][2] = dz * inv;
        if (L->Type == 2u) {
            lcos_phi[k] = cosf(L->Phi * 0.5f);
            lcos_th[k]  = cosf(L->Theta * 0.5f);
        } else {
            lcos_phi[k] = 0.0f;
            lcos_th[k]  = 0.0f;
        }
    }

    for (uint32_t vi = 0u; vi < count; vi++) {
        D3D8Vert *v = &dst[vi];
        float wx = v->px * m[0] + v->py * m[4] + v->pz * m[8]  + m[12];
        float wy = v->px * m[1] + v->py * m[5] + v->pz * m[9]  + m[13];
        float wz = v->px * m[2] + v->py * m[6] + v->pz * m[10] + m[14];
        float nx = v->nx * m[0] + v->ny * m[4] + v->nz * m[8];
        float ny = v->nx * m[1] + v->ny * m[5] + v->nz * m[9];
        float nz = v->nx * m[2] + v->ny * m[6] + v->nz * m[10];
        float nlen2 = nx * nx + ny * ny + nz * nz;
        if (nlen2 > 1e-12f && (nlen2 < 0.98f || nlen2 > 1.02f)) {
            float ninv = 1.0f / sqrtf(nlen2);
            nx *= ninv; ny *= ninv; nz *= ninv;
        }
        float rr = base_r, gg = base_g, bb = base_b;
        for (uint32_t k = 0u; k < n_en; k++) {
            const D3D8Light *L = &g_lights[en_idx[k]];
            if (L->Type == 3u) { /* DIRECTIONAL */
                float ndl = nx * ldir[k][0] + ny * ldir[k][1] + nz * ldir[k][2];
                if (ndl < 0.0f) ndl = 0.0f;
                rr += g_material.Ambient.r * L->Ambient.r + g_material.Diffuse.r * L->Diffuse.r * ndl;
                gg += g_material.Ambient.g * L->Ambient.g + g_material.Diffuse.g * L->Diffuse.g * ndl;
                bb += g_material.Ambient.b * L->Ambient.b + g_material.Diffuse.b * L->Diffuse.b * ndl;
            } else { /* POINT (1) or SPOT (2) */
                float vx = L->Position[0] - wx;
                float vy = L->Position[1] - wy;
                float vz = L->Position[2] - wz;
                float d2 = vx * vx + vy * vy + vz * vz;
                float rng = (L->Range > 0.0f) ? L->Range : 1e9f;
                if (d2 <= rng * rng && d2 > 1e-12f) {
                    float d = sqrtf(d2);
                    float invd = 1.0f / d;
                    float lx = vx * invd, ly = vy * invd, lz = vz * invd;
                    float denom = L->Attenuation0 + L->Attenuation1 * d + L->Attenuation2 * d2;
                    float att = (denom > 1e-6f) ? (1.0f / denom) : 1.0f;
                    if (att > 1.0f) att = 1.0f;
                    if (L->Type == 2u) {
                        float rho = -(lx * (-ldir[k][0]) + ly * (-ldir[k][1]) + lz * (-ldir[k][2]));
                        float cos_phi = lcos_phi[k];
                        float cos_th  = lcos_th[k];
                        if (rho <= cos_phi) { att = 0.0f; }
                        else if (rho < cos_th && (cos_th - cos_phi) > 1e-5f) {
                            att *= (rho - cos_phi) / (cos_th - cos_phi);
                        }
                    }
                    if (att > 0.0f) {
                        float ndl = nx * lx + ny * ly + nz * lz;
                        if (ndl < 0.0f) ndl = 0.0f;
                        rr += att * (g_material.Ambient.r * L->Ambient.r + g_material.Diffuse.r * L->Diffuse.r * ndl);
                        gg += att * (g_material.Ambient.g * L->Ambient.g + g_material.Diffuse.g * L->Diffuse.g * ndl);
                        bb += att * (g_material.Ambient.b * L->Ambient.b + g_material.Diffuse.b * L->Diffuse.b * ndl);
                    }
                }
            }
        }
        if (rr < 0.0f) rr = 0.0f; else if (rr > 1.0f) rr = 1.0f;
        if (gg < 0.0f) gg = 0.0f; else if (gg > 1.0f) gg = 1.0f;
        if (bb < 0.0f) bb = 0.0f; else if (bb > 1.0f) bb = 1.0f;
        v->diffuse = a_byte
                   | ((uint32_t)(rr * 255.0f + 0.5f) << 16)
                   | ((uint32_t)(gg * 255.0f + 0.5f) << 8)
                   | ((uint32_t)(bb * 255.0f + 0.5f));
        v->has_diffuse = 1u;
    }
    return dst;
}

static inline uint32_t vsd_dtype_bytes(uint32_t dtype) {
    switch (dtype) {
        case 0u: return 4u;  /* FLOAT1 */
        case 1u: return 8u;  /* FLOAT2 */
        case 2u: return 12u; /* FLOAT3 */
        case 3u: return 16u; /* FLOAT4 */
        case 4u: return 4u;  /* D3DCOLOR */
        case 5u: return 4u;  /* UBYTE4 */
        case 6u: return 4u;  /* SHORT2 */
        case 7u: return 8u;  /* SHORT4 */
        default: return 4u;
    }
}

static inline void vs11_read_src(uint32_t tok, const float r[12][4], const float v[16][4], int a0, float out[4]) {
    uint32_t type = (tok >> 28) & 0x7u;
    uint32_t reg  = tok & 0x7FFu;
    const float *src = NULL;
    static const float zero4[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    if (type == 0u) {
        src = (reg < 12u) ? r[reg] : zero4;
    } else if (type == 1u) {
        src = (reg < 16u) ? v[reg] : zero4;
    } else if (type == 2u) {
        int idx = (int)reg + ((tok & (1u << 13)) ? a0 : 0);
        src = (idx >= 0 && idx < 96) ? g_vs_const[idx] : zero4;
    } else {
        src = zero4;
    }
    uint32_t sw = (tok >> 16) & 0xFFu;
    out[0] = src[sw & 3u];
    out[1] = src[(sw >> 2) & 3u];
    out[2] = src[(sw >> 4) & 3u];
    out[3] = src[(sw >> 6) & 3u];
    uint32_t mod = (tok >> 24) & 0xFu;
    if (mod == 1u) {
        out[0] = -out[0]; out[1] = -out[1]; out[2] = -out[2]; out[3] = -out[3];
    }
}

static inline void vs11_write_dst(uint32_t tok, const float val[4],
                                  float r[12][4], int *a0,
                                  float oPos[4], float oD0[4], int *wrote_od0,
                                  float oT0[4], float oT1[4]) {
    uint32_t type  = (tok >> 28) & 0x7u;
    uint32_t reg   = tok & 0x7FFu;
    uint32_t wmask = (tok >> 16) & 0xFu;
    if (type == 3u) { /* a0.x */
        if (wmask & 1u) *a0 = (int)floorf(val[0] + 0.5f);
        return;
    }
    float *dst = NULL;
    if (type == 0u) {
        if (reg < 12u) dst = r[reg];
    } else if (type == 4u) {
        if (reg == 0u) dst = oPos;
    } else if (type == 5u) {
        if (reg == 0u) { dst = oD0; *wrote_od0 = 1; }
    } else if (type == 6u) {
        if (reg == 0u) dst = oT0;
        else if (reg == 1u) dst = oT1;
    }
    if (!dst) return;
    if (wmask & 1u) dst[0] = val[0];
    if (wmask & 2u) dst[1] = val[1];
    if (wmask & 4u) dst[2] = val[2];
    if (wmask & 8u) dst[3] = val[3];
}

static inline uint8_t f32_to_u8_clamped(float f) {
    if (f <= 0.0f) return 0u;
    if (f >= 1.0f) return 255u;
    return (uint8_t)(f * 255.0f + 0.5f);
}

/* v40: Pre-decode VS 1.1 bytecode once at CreateVertexShader time */
static void vs11_compile_decl(D3D8VSDecl *d) {
    d->n_insns = 0u;
    d->max_r = 0u;
    d->insns_ok = 0u;
    if (!d || d->code_len <= 1u || (d->code[0] & 0xFFFF0000u) != 0xFFFE0000u) return;
    uint32_t pc = 1u;
    uint32_t len = (uint32_t)d->code_len;
    while (pc < len) {
        uint32_t tok = d->code[pc++];
        uint32_t op = tok & 0xFFFFu;
        if (op == 0xFFFFu) { d->insns_ok = 1u; return; }
        if (op == 0xFFFEu) { pc += (tok >> 16) & 0x7FFFu; continue; }
        if (op == 0u) continue;
        if (pc >= len || d->n_insns >= D3D8_VS_MAX_INSNS) return;
        uint8_t nsrc = 0u;
        switch (op) {
            case 1u: case 6u: case 7u: case 14u: case 32u: case 78u:
            case 15u: case 33u: case 79u: case 16u: case 19u:
                nsrc = 1u; break;
            case 2u: case 3u: case 5u: case 8u: case 9u: case 10u:
            case 11u: case 12u: case 13u: case 17u:
            case 20u: case 21u: case 22u: case 23u: case 24u:
                nsrc = 2u; break;
            case 4u: case 18u:
                nsrc = 3u; break;
            default:
                d->insns_ok = 1u;
                return;
        }
        if (pc + 1u + nsrc > len) return;
        D3D8VSInsn *in = &d->insns[d->n_insns++];
        in->op = (uint8_t)op;
        uint32_t dst = d->code[pc++];
        in->dst_type = (uint8_t)((dst >> 28) & 0x7u);
        in->dst_reg  = (uint8_t)(dst & 0xFFu);
        in->dst_mask = (uint8_t)((dst >> 16) & 0xFu);
        if (in->dst_type == 0u && (uint32_t)in->dst_reg + 1u > (uint32_t)d->max_r) {
            uint32_t mr = (uint32_t)in->dst_reg + 1u;
            d->max_r = (uint8_t)(mr <= 12u ? mr : 12u);
        }
        for (uint8_t s = 0u; s < nsrc; s++) {
            uint32_t st = d->code[pc++];
            uint8_t stype = (uint8_t)((st >> 28) & 0x7u);
            uint8_t sreg  = (uint8_t)(st & 0xFFu);
            in->src_type[s]  = stype;
            in->src_reg[s]   = sreg;
            in->src_sw[s]    = (uint8_t)((st >> 16) & 0xFFu);
            in->src_flags[s] = (uint8_t)((((st >> 24) & 0xFu) == 1u ? 1u : 0u) | ((st & (1u << 13)) ? 2u : 0u));
            if (stype == 0u && (uint32_t)sreg + 1u > (uint32_t)d->max_r) {
                uint32_t mr = (uint32_t)sreg + 1u;
                d->max_r = (uint8_t)(mr <= 12u ? mr : 12u);
            }
        }
        for (uint8_t s = nsrc; s < 3u; s++) {
            in->src_type[s] = 7u; in->src_reg[s] = 0u; in->src_sw[s] = 0xE4u; in->src_flags[s] = 0u;
        }
    }
    d->insns_ok = 1u;
}

static inline void vs11_read_fast(uint8_t type, uint8_t reg, uint8_t sw, uint8_t flags,
                                  const float r[12][4], const float v[16][4], int a0, float out[4]) {
    static const float zero4[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    const float *src;
    if (type == 0u) {
        src = (reg < 12u) ? r[reg] : zero4;
    } else if (type == 1u) {
        src = (reg < 16u) ? v[reg] : zero4;
    } else if (type == 2u) {
        int idx = (int)reg + ((flags & 2u) ? a0 : 0);
        src = (idx >= 0 && idx < 96) ? g_vs_const[idx] : zero4;
    } else {
        src = zero4;
    }
    if (sw == 0xE4u) {
        if (!(flags & 1u)) {
            out[0] = src[0]; out[1] = src[1]; out[2] = src[2]; out[3] = src[3];
        } else {
            out[0] = -src[0]; out[1] = -src[1]; out[2] = -src[2]; out[3] = -src[3];
        }
    } else {
        float x0 = src[sw & 3u], x1 = src[(sw >> 2) & 3u], x2 = src[(sw >> 4) & 3u], x3 = src[(sw >> 6) & 3u];
        if (flags & 1u) { x0 = -x0; x1 = -x1; x2 = -x2; x3 = -x3; }
        out[0] = x0; out[1] = x1; out[2] = x2; out[3] = x3;
    }
}

static inline void vs11_write_fast(uint8_t type, uint8_t reg, uint8_t wmask, const float val[4],
                                   float r[12][4], int *a0,
                                   float oPos[4], float oD0[4], int *wrote_od0,
                                   float oT0[4], float oT1[4]) {
    if (type == 3u) {
        if (wmask & 1u) *a0 = (int)floorf(val[0] + 0.5f);
        return;
    }
    float *dst = NULL;
    if (type == 0u) {
        if (reg < 12u) dst = r[reg];
    } else if (type == 4u) {
        if (reg == 0u) dst = oPos;
    } else if (type == 5u) {
        if (reg == 0u) { dst = oD0; *wrote_od0 = 1; }
    } else if (type == 6u) {
        if (reg == 0u) dst = oT0;
        else if (reg == 1u) dst = oT1;
    }
    if (!dst) return;
    if (wmask == 0xFu) {
        dst[0] = val[0]; dst[1] = val[1]; dst[2] = val[2]; dst[3] = val[3];
    } else {
        if (wmask & 1u) dst[0] = val[0];
        if (wmask & 2u) dst[1] = val[1];
        if (wmask & 4u) dst[2] = val[2];
        if (wmask & 8u) dst[3] = val[3];
    }
}

static void vs11_exec_vertex_fast(const D3D8VSDecl *d, const float vreg[16][4], D3D8Vert *outv) {
    float r[12][4];
    if (d->max_r > 0u) memset(r, 0, (size_t)d->max_r * 16u);
    int a0 = 0;
    float oPos[4] = {0.0f, 0.0f, 0.0f, 1.0f};
    float oD0[4]  = {1.0f, 1.0f, 1.0f, 1.0f};
    float oT0[4]  = {0.0f, 0.0f, 0.0f, 0.0f};
    float oT1[4]  = {0.0f, 0.0f, 0.0f, 0.0f};
    int wrote_od0 = 0;
    uint32_t n = d->n_insns;
    const D3D8VSInsn *insns = d->insns;
    for (uint32_t ii = 0u; ii < n; ii++) {
        const D3D8VSInsn *in = &insns[ii];
        float s0[4], s1[4], s2[4], res[4];
        switch (in->op) {
            case 1u: /* MOV */
                vs11_read_fast(in->src_type[0], in->src_reg[0], in->src_sw[0], in->src_flags[0], r, vreg, a0, res);
                vs11_write_fast(in->dst_type, in->dst_reg, in->dst_mask, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 2u: /* ADD */
                vs11_read_fast(in->src_type[0], in->src_reg[0], in->src_sw[0], in->src_flags[0], r, vreg, a0, s0);
                vs11_read_fast(in->src_type[1], in->src_reg[1], in->src_sw[1], in->src_flags[1], r, vreg, a0, s1);
                res[0] = s0[0] + s1[0]; res[1] = s0[1] + s1[1]; res[2] = s0[2] + s1[2]; res[3] = s0[3] + s1[3];
                vs11_write_fast(in->dst_type, in->dst_reg, in->dst_mask, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 3u: /* SUB */
                vs11_read_fast(in->src_type[0], in->src_reg[0], in->src_sw[0], in->src_flags[0], r, vreg, a0, s0);
                vs11_read_fast(in->src_type[1], in->src_reg[1], in->src_sw[1], in->src_flags[1], r, vreg, a0, s1);
                res[0] = s0[0] - s1[0]; res[1] = s0[1] - s1[1]; res[2] = s0[2] - s1[2]; res[3] = s0[3] - s1[3];
                vs11_write_fast(in->dst_type, in->dst_reg, in->dst_mask, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 4u: /* MAD */
                vs11_read_fast(in->src_type[0], in->src_reg[0], in->src_sw[0], in->src_flags[0], r, vreg, a0, s0);
                vs11_read_fast(in->src_type[1], in->src_reg[1], in->src_sw[1], in->src_flags[1], r, vreg, a0, s1);
                vs11_read_fast(in->src_type[2], in->src_reg[2], in->src_sw[2], in->src_flags[2], r, vreg, a0, s2);
                res[0] = s0[0]*s1[0] + s2[0]; res[1] = s0[1]*s1[1] + s2[1];
                res[2] = s0[2]*s1[2] + s2[2]; res[3] = s0[3]*s1[3] + s2[3];
                vs11_write_fast(in->dst_type, in->dst_reg, in->dst_mask, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 5u: /* MUL */
                vs11_read_fast(in->src_type[0], in->src_reg[0], in->src_sw[0], in->src_flags[0], r, vreg, a0, s0);
                vs11_read_fast(in->src_type[1], in->src_reg[1], in->src_sw[1], in->src_flags[1], r, vreg, a0, s1);
                res[0] = s0[0]*s1[0]; res[1] = s0[1]*s1[1]; res[2] = s0[2]*s1[2]; res[3] = s0[3]*s1[3];
                vs11_write_fast(in->dst_type, in->dst_reg, in->dst_mask, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 6u: { /* RCP */
                vs11_read_fast(in->src_type[0], in->src_reg[0], in->src_sw[0], in->src_flags[0], r, vreg, a0, s0);
                float q = (fabsf(s0[0]) > 1e-12f) ? (1.0f / s0[0]) : 1e12f;
                res[0] = res[1] = res[2] = res[3] = q;
                vs11_write_fast(in->dst_type, in->dst_reg, in->dst_mask, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            }
            case 7u: { /* RSQ */
                vs11_read_fast(in->src_type[0], in->src_reg[0], in->src_sw[0], in->src_flags[0], r, vreg, a0, s0);
                float a = fabsf(s0[0]);
                float q = (a > 1e-12f) ? (1.0f / sqrtf(a)) : 1e12f;
                res[0] = res[1] = res[2] = res[3] = q;
                vs11_write_fast(in->dst_type, in->dst_reg, in->dst_mask, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            }
            case 8u: { /* DP3 */
                vs11_read_fast(in->src_type[0], in->src_reg[0], in->src_sw[0], in->src_flags[0], r, vreg, a0, s0);
                vs11_read_fast(in->src_type[1], in->src_reg[1], in->src_sw[1], in->src_flags[1], r, vreg, a0, s1);
                float dp = s0[0]*s1[0] + s0[1]*s1[1] + s0[2]*s1[2];
                res[0] = res[1] = res[2] = res[3] = dp;
                vs11_write_fast(in->dst_type, in->dst_reg, in->dst_mask, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            }
            case 9u: { /* DP4 */
                vs11_read_fast(in->src_type[0], in->src_reg[0], in->src_sw[0], in->src_flags[0], r, vreg, a0, s0);
                vs11_read_fast(in->src_type[1], in->src_reg[1], in->src_sw[1], in->src_flags[1], r, vreg, a0, s1);
                float dp = s0[0]*s1[0] + s0[1]*s1[1] + s0[2]*s1[2] + s0[3]*s1[3];
                res[0] = res[1] = res[2] = res[3] = dp;
                vs11_write_fast(in->dst_type, in->dst_reg, in->dst_mask, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            }
            case 10u: /* MIN */
                vs11_read_fast(in->src_type[0], in->src_reg[0], in->src_sw[0], in->src_flags[0], r, vreg, a0, s0);
                vs11_read_fast(in->src_type[1], in->src_reg[1], in->src_sw[1], in->src_flags[1], r, vreg, a0, s1);
                for (int k = 0; k < 4; k++) res[k] = (s0[k] < s1[k]) ? s0[k] : s1[k];
                vs11_write_fast(in->dst_type, in->dst_reg, in->dst_mask, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 11u: /* MAX */
                vs11_read_fast(in->src_type[0], in->src_reg[0], in->src_sw[0], in->src_flags[0], r, vreg, a0, s0);
                vs11_read_fast(in->src_type[1], in->src_reg[1], in->src_sw[1], in->src_flags[1], r, vreg, a0, s1);
                for (int k = 0; k < 4; k++) res[k] = (s0[k] > s1[k]) ? s0[k] : s1[k];
                vs11_write_fast(in->dst_type, in->dst_reg, in->dst_mask, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 12u: /* SLT */
                vs11_read_fast(in->src_type[0], in->src_reg[0], in->src_sw[0], in->src_flags[0], r, vreg, a0, s0);
                vs11_read_fast(in->src_type[1], in->src_reg[1], in->src_sw[1], in->src_flags[1], r, vreg, a0, s1);
                for (int k = 0; k < 4; k++) res[k] = (s0[k] < s1[k]) ? 1.0f : 0.0f;
                vs11_write_fast(in->dst_type, in->dst_reg, in->dst_mask, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 13u: /* SGE */
                vs11_read_fast(in->src_type[0], in->src_reg[0], in->src_sw[0], in->src_flags[0], r, vreg, a0, s0);
                vs11_read_fast(in->src_type[1], in->src_reg[1], in->src_sw[1], in->src_flags[1], r, vreg, a0, s1);
                for (int k = 0; k < 4; k++) res[k] = (s0[k] >= s1[k]) ? 1.0f : 0.0f;
                vs11_write_fast(in->dst_type, in->dst_reg, in->dst_mask, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 14u: case 32u: case 78u: {
                vs11_read_fast(in->src_type[0], in->src_reg[0], in->src_sw[0], in->src_flags[0], r, vreg, a0, s0);
                float fl = floorf(s0[0]);
                res[0] = powf(2.0f, fl); res[1] = s0[0] - fl; res[2] = powf(2.0f, s0[0]); res[3] = 1.0f;
                vs11_write_fast(in->dst_type, in->dst_reg, in->dst_mask, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            }
            case 15u: case 33u: case 79u: {
                vs11_read_fast(in->src_type[0], in->src_reg[0], in->src_sw[0], in->src_flags[0], r, vreg, a0, s0);
                float a = fabsf(s0[0]);
                float lg = (a > 1e-12f) ? (logf(a) * 1.44269504f) : -128.0f;
                res[0] = floorf(lg); res[1] = a / powf(2.0f, res[0]); res[2] = lg; res[3] = 1.0f;
                vs11_write_fast(in->dst_type, in->dst_reg, in->dst_mask, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            }
            case 16u: {
                vs11_read_fast(in->src_type[0], in->src_reg[0], in->src_sw[0], in->src_flags[0], r, vreg, a0, s0);
                float p = s0[3]; if (p < -127.99f) p = -127.99f; if (p > 127.99f) p = 127.99f;
                res[0] = 1.0f; res[1] = (s0[0] > 0.0f) ? s0[0] : 0.0f;
                res[2] = (s0[0] > 0.0f && s0[1] > 0.0f) ? powf(s0[1], p) : 0.0f; res[3] = 1.0f;
                vs11_write_fast(in->dst_type, in->dst_reg, in->dst_mask, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            }
            case 17u:
                vs11_read_fast(in->src_type[0], in->src_reg[0], in->src_sw[0], in->src_flags[0], r, vreg, a0, s0);
                vs11_read_fast(in->src_type[1], in->src_reg[1], in->src_sw[1], in->src_flags[1], r, vreg, a0, s1);
                res[0] = 1.0f; res[1] = s0[1] * s1[1]; res[2] = s0[2]; res[3] = s1[3];
                vs11_write_fast(in->dst_type, in->dst_reg, in->dst_mask, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 18u:
                vs11_read_fast(in->src_type[0], in->src_reg[0], in->src_sw[0], in->src_flags[0], r, vreg, a0, s0);
                vs11_read_fast(in->src_type[1], in->src_reg[1], in->src_sw[1], in->src_flags[1], r, vreg, a0, s1);
                vs11_read_fast(in->src_type[2], in->src_reg[2], in->src_sw[2], in->src_flags[2], r, vreg, a0, s2);
                for (int k = 0; k < 4; k++) res[k] = s0[k] * (s1[k] - s2[k]) + s2[k];
                vs11_write_fast(in->dst_type, in->dst_reg, in->dst_mask, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 19u:
                vs11_read_fast(in->src_type[0], in->src_reg[0], in->src_sw[0], in->src_flags[0], r, vreg, a0, s0);
                for (int k = 0; k < 4; k++) res[k] = s0[k] - floorf(s0[k]);
                vs11_write_fast(in->dst_type, in->dst_reg, in->dst_mask, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 20u: case 21u: case 22u: case 23u: case 24u: {
                vs11_read_fast(in->src_type[0], in->src_reg[0], in->src_sw[0], in->src_flags[0], r, vreg, a0, s0);
                int rows = (in->op == 20u || in->op == 22u) ? 4 : ((in->op == 24u) ? 2 : 3);
                int cols = (in->op == 20u || in->op == 21u) ? 4 : 3;
                res[0] = res[1] = res[2] = res[3] = 0.0f;
                for (int k = 0; k < rows; k++) {
                    vs11_read_fast(in->src_type[1], (uint8_t)(in->src_reg[1] + (uint8_t)k), in->src_sw[1], in->src_flags[1], r, vreg, a0, s1);
                    res[k] = s0[0]*s1[0] + s0[1]*s1[1] + s0[2]*s1[2] + (cols == 4 ? s0[3]*s1[3] : 0.0f);
                }
                vs11_write_fast(in->dst_type, in->dst_reg, in->dst_mask, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            }
            default: break;
        }
    }
    outv->px = oPos[0]; outv->py = oPos[1]; outv->pz = oPos[2]; outv->rhw = oPos[3];
    outv->is_rhw = 2u;
    outv->nx = 0.0f; outv->ny = 0.0f; outv->nz = 0.0f; outv->has_normal = 0u;
    outv->specular = 0u;
    outv->u0 = oT0[0]; outv->v0 = oT0[1];
    outv->u1 = oT1[0]; outv->v1 = oT1[1];
    outv->tex_count = 2u;
    if (wrote_od0) {
        uint32_t ca = f32_to_u8_clamped(oD0[3]);
        uint32_t cr = f32_to_u8_clamped(oD0[0]);
        uint32_t cg = f32_to_u8_clamped(oD0[1]);
        uint32_t cb = f32_to_u8_clamped(oD0[2]);
        outv->diffuse = (ca << 24) | (cr << 16) | (cg << 8) | cb;
        outv->has_diffuse = 1u;
    } else {
        outv->diffuse = 0xFFFFFFFFu;
        outv->has_diffuse = 0u;
    }
}

static void vs11_exec_vertex(const D3D8VSDecl *d, const float vreg[16][4], D3D8Vert *outv) {
    float r[12][4];
    memset(r, 0, sizeof(r));
    int a0 = 0;
    float oPos[4] = {0.0f, 0.0f, 0.0f, 1.0f};
    float oD0[4]  = {1.0f, 1.0f, 1.0f, 1.0f};
    float oT0[4]  = {0.0f, 0.0f, 0.0f, 0.0f};
    float oT1[4]  = {0.0f, 0.0f, 0.0f, 0.0f};
    int wrote_od0 = 0;

    uint32_t pc = 1u;
    uint32_t len = (uint32_t)d->code_len;
    while (pc < len) {
        uint32_t tok = d->code[pc++];
        uint32_t op  = tok & 0xFFFFu;
        if (op == 0xFFFFu) break; /* D3DVS_END */
        if (op == 0xFFFEu) { /* COMMENT */
            uint32_t csz = (tok >> 16) & 0x7FFFu;
            pc += csz;
            continue;
        }
        if (op == 0u) continue; /* NOP */
        if (pc >= len) break;
        uint32_t dst = d->code[pc++];
        float s0[4], s1[4], s2[4], res[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        switch (op) {
            case 1u: /* MOV */
                if (pc >= len) break;
                vs11_read_src(d->code[pc++], r, vreg, a0, s0);
                res[0] = s0[0]; res[1] = s0[1]; res[2] = s0[2]; res[3] = s0[3];
                vs11_write_dst(dst, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 2u: /* ADD */
                if (pc + 1u >= len) break;
                vs11_read_src(d->code[pc++], r, vreg, a0, s0);
                vs11_read_src(d->code[pc++], r, vreg, a0, s1);
                for (int k = 0; k < 4; k++) res[k] = s0[k] + s1[k];
                vs11_write_dst(dst, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 3u: /* SUB */
                if (pc + 1u >= len) break;
                vs11_read_src(d->code[pc++], r, vreg, a0, s0);
                vs11_read_src(d->code[pc++], r, vreg, a0, s1);
                for (int k = 0; k < 4; k++) res[k] = s0[k] - s1[k];
                vs11_write_dst(dst, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 4u: /* MAD */
                if (pc + 2u >= len) break;
                vs11_read_src(d->code[pc++], r, vreg, a0, s0);
                vs11_read_src(d->code[pc++], r, vreg, a0, s1);
                vs11_read_src(d->code[pc++], r, vreg, a0, s2);
                for (int k = 0; k < 4; k++) res[k] = s0[k] * s1[k] + s2[k];
                vs11_write_dst(dst, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 5u: /* MUL */
                if (pc + 1u >= len) break;
                vs11_read_src(d->code[pc++], r, vreg, a0, s0);
                vs11_read_src(d->code[pc++], r, vreg, a0, s1);
                for (int k = 0; k < 4; k++) res[k] = s0[k] * s1[k];
                vs11_write_dst(dst, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 6u: { /* RCP */
                if (pc >= len) break;
                vs11_read_src(d->code[pc++], r, vreg, a0, s0);
                float q = (fabsf(s0[0]) > 1e-12f) ? (1.0f / s0[0]) : 1e12f;
                res[0] = res[1] = res[2] = res[3] = q;
                vs11_write_dst(dst, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            }
            case 7u: { /* RSQ */
                if (pc >= len) break;
                vs11_read_src(d->code[pc++], r, vreg, a0, s0);
                float a = fabsf(s0[0]);
                float q = (a > 1e-12f) ? (1.0f / sqrtf(a)) : 1e12f;
                res[0] = res[1] = res[2] = res[3] = q;
                vs11_write_dst(dst, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            }
            case 8u: { /* DP3 */
                if (pc + 1u >= len) break;
                vs11_read_src(d->code[pc++], r, vreg, a0, s0);
                vs11_read_src(d->code[pc++], r, vreg, a0, s1);
                float dp = s0[0]*s1[0] + s0[1]*s1[1] + s0[2]*s1[2];
                res[0] = res[1] = res[2] = res[3] = dp;
                vs11_write_dst(dst, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            }
            case 9u: { /* DP4 */
                if (pc + 1u >= len) break;
                vs11_read_src(d->code[pc++], r, vreg, a0, s0);
                vs11_read_src(d->code[pc++], r, vreg, a0, s1);
                float dp = s0[0]*s1[0] + s0[1]*s1[1] + s0[2]*s1[2] + s0[3]*s1[3];
                res[0] = res[1] = res[2] = res[3] = dp;
                vs11_write_dst(dst, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            }
            case 10u: /* MIN */
                if (pc + 1u >= len) break;
                vs11_read_src(d->code[pc++], r, vreg, a0, s0);
                vs11_read_src(d->code[pc++], r, vreg, a0, s1);
                for (int k = 0; k < 4; k++) res[k] = (s0[k] < s1[k]) ? s0[k] : s1[k];
                vs11_write_dst(dst, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 11u: /* MAX */
                if (pc + 1u >= len) break;
                vs11_read_src(d->code[pc++], r, vreg, a0, s0);
                vs11_read_src(d->code[pc++], r, vreg, a0, s1);
                for (int k = 0; k < 4; k++) res[k] = (s0[k] > s1[k]) ? s0[k] : s1[k];
                vs11_write_dst(dst, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 12u: /* SLT */
                if (pc + 1u >= len) break;
                vs11_read_src(d->code[pc++], r, vreg, a0, s0);
                vs11_read_src(d->code[pc++], r, vreg, a0, s1);
                for (int k = 0; k < 4; k++) res[k] = (s0[k] < s1[k]) ? 1.0f : 0.0f;
                vs11_write_dst(dst, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 13u: /* SGE */
                if (pc + 1u >= len) break;
                vs11_read_src(d->code[pc++], r, vreg, a0, s0);
                vs11_read_src(d->code[pc++], r, vreg, a0, s1);
                for (int k = 0; k < 4; k++) res[k] = (s0[k] >= s1[k]) ? 1.0f : 0.0f;
                vs11_write_dst(dst, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 14u: case 32u: case 78u: { /* EXP / EXPP (D3DSIO_EXPP=78) */
                if (pc >= len) break;
                vs11_read_src(d->code[pc++], r, vreg, a0, s0);
                float fl = floorf(s0[0]);
                res[0] = powf(2.0f, fl);
                res[1] = s0[0] - fl;
                res[2] = powf(2.0f, s0[0]);
                res[3] = 1.0f;
                vs11_write_dst(dst, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            }
            case 15u: case 33u: case 79u: { /* LOG / LOGP (D3DSIO_LOGP=79) */
                if (pc >= len) break;
                vs11_read_src(d->code[pc++], r, vreg, a0, s0);
                float a = fabsf(s0[0]);
                float lg = (a > 1e-12f) ? (logf(a) * 1.44269504f) : -128.0f;
                res[0] = floorf(lg); res[1] = a / powf(2.0f, res[0]); res[2] = lg; res[3] = 1.0f;
                vs11_write_dst(dst, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            }
            case 16u: { /* LIT */
                if (pc >= len) break;
                vs11_read_src(d->code[pc++], r, vreg, a0, s0);
                float p = s0[3]; if (p < -127.99f) p = -127.99f; if (p > 127.99f) p = 127.99f;
                res[0] = 1.0f;
                res[1] = (s0[0] > 0.0f) ? s0[0] : 0.0f;
                res[2] = (s0[0] > 0.0f && s0[1] > 0.0f) ? powf(s0[1], p) : 0.0f;
                res[3] = 1.0f;
                vs11_write_dst(dst, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            }
            case 17u: /* DST */
                if (pc + 1u >= len) break;
                vs11_read_src(d->code[pc++], r, vreg, a0, s0);
                vs11_read_src(d->code[pc++], r, vreg, a0, s1);
                res[0] = 1.0f; res[1] = s0[1] * s1[1]; res[2] = s0[2]; res[3] = s1[3];
                vs11_write_dst(dst, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 18u: /* LRP */
                if (pc + 2u >= len) break;
                vs11_read_src(d->code[pc++], r, vreg, a0, s0);
                vs11_read_src(d->code[pc++], r, vreg, a0, s1);
                vs11_read_src(d->code[pc++], r, vreg, a0, s2);
                for (int k = 0; k < 4; k++) res[k] = s0[k] * (s1[k] - s2[k]) + s2[k];
                vs11_write_dst(dst, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 19u: /* FRC */
                if (pc >= len) break;
                vs11_read_src(d->code[pc++], r, vreg, a0, s0);
                for (int k = 0; k < 4; k++) res[k] = s0[k] - floorf(s0[k]);
                vs11_write_dst(dst, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            case 20u: case 21u: case 22u: case 23u: case 24u: { /* M4x4, M4x3, M3x4, M3x3, M3x2 */
                if (pc + 1u >= len) break;
                uint32_t st0 = d->code[pc++];
                uint32_t st1 = d->code[pc++];
                vs11_read_src(st0, r, vreg, a0, s0);
                int rows = (op == 20u || op == 22u) ? 4 : ((op == 24u) ? 2 : 3);
                int cols = (op == 20u || op == 21u) ? 4 : 3;
                for (int k = 0; k < rows; k++) {
                    vs11_read_src(st1 + (uint32_t)k, r, vreg, a0, s1);
                    float dp = s0[0]*s1[0] + s0[1]*s1[1] + s0[2]*s1[2] + (cols == 4 ? s0[3]*s1[3] : 0.0f);
                    res[k] = dp;
                }
                vs11_write_dst(dst, res, r, &a0, oPos, oD0, &wrote_od0, oT0, oT1);
                break;
            }
            default:
                /* Unknown opcode: stop safely */
                pc = len;
                break;
        }
    }

    outv->px = oPos[0]; outv->py = oPos[1]; outv->pz = oPos[2]; outv->rhw = oPos[3];
    outv->is_rhw = 2u;
    outv->nx = 0.0f; outv->ny = 0.0f; outv->nz = 0.0f; outv->has_normal = 0u;
    outv->specular = 0u;
    outv->u0 = oT0[0]; outv->v0 = oT0[1];
    outv->u1 = oT1[0]; outv->v1 = oT1[1];
    outv->tex_count = 2u;
    if (wrote_od0) {
        uint32_t ca = f32_to_u8_clamped(oD0[3]);
        uint32_t cr = f32_to_u8_clamped(oD0[0]);
        uint32_t cg = f32_to_u8_clamped(oD0[1]);
        uint32_t cb = f32_to_u8_clamped(oD0[2]);
        outv->diffuse = (ca << 24) | (cr << 16) | (cg << 8) | cb;
        outv->has_diffuse = 1u;
    } else {
        outv->diffuse = 0xFFFFFFFFu;
        outv->has_diffuse = 0u;
    }
}

static int d3d8_unpack_verts_decl(const D3D8VSDecl *d, uint32_t vbase, uint32_t count) {
    if (!d || !d->valid || count == 0u) return 0;
    if (count > g_vert_cap) {
        D3D8Vert *nb = (D3D8Vert *)realloc(g_vert_scratch, (size_t)count * sizeof(D3D8Vert));
        if (!nb) return 0;
        g_vert_scratch = nb;
        g_vert_cap = count;
    }
    uint32_t sbase[4] = {0, 0, 0, 0};
    uint32_t sstr[4]  = {0, 0, 0, 0};
    const uint8_t *sptr[4] = {NULL, NULL, NULL, NULL};
    for (uint32_t st = 0u; st < 4u; st++) {
        int32_t vbid = g_stream_vb[st];
        if (vbid >= 0 && vbid < D3D8_MAX_VBS && g_vbs[vbid].used) {
            sstr[st]  = g_stream_stride[st];
            sbase[st] = g_vbs[vbid].guest_data + vbase * sstr[st];
            uint32_t tot = count * sstr[st];
            uint32_t pg  = (sbase[st] >> GUEST_PAGE_SHIFT) & (GUEST_NUM_PAGES - 1u);
            uint32_t off = sbase[st] & GUEST_PAGE_MASK;
            uint8_t *p   = g_guest_pages[pg];
            if (p && tot >= count && (off + tot) <= GUEST_PAGE_SIZE) {
                sptr[st] = p + off;
            }
        }
    }
    float sx = (g_st.backbuf_w > 0) ? (1280.0f / (float)g_st.backbuf_w) : 1.0f;
    float sy = (g_st.backbuf_h > 0) ? (720.0f  / (float)g_st.backbuf_h) : 1.0f;
    if (d->code_len > 1u && (d->code[0] & 0xFFFF0000u) == 0xFFFE0000u) {
        /* Skip leading comment blocks to inspect first real VS 1.1 opcode */
        uint32_t pc0 = 1u;
        while (pc0 < d->code_len && (d->code[pc0] & 0xFFFFu) == 0xFFFEu) {
            pc0 += 1u + ((d->code[pc0] >> 16) & 0x7FFFu);
        }
        /* Fast-path A: IGI2 5-insn world/terrain VS (id=16):
         * MOV oFog, v0.w; ADD r0, v0, -c11; MUL oT0.xy, r0, c12; M3x4 r1, v0, c0; ADD oPos, r1, c14; END */
        if (pc0 + 19u < d->code_len &&
            d->code[pc0 + 0u] == 0x00000001u && d->code[pc0 + 1u] == 0xC00F0001u && d->code[pc0 + 2u] == 0x90FF0000u &&
            d->code[pc0 + 3u] == 0x00000002u && d->code[pc0 + 4u] == 0x800F0000u && d->code[pc0 + 5u] == 0x90E40000u && d->code[pc0 + 6u] == 0xA1E4000Bu &&
            d->code[pc0 + 7u] == 0x00000005u && d->code[pc0 + 8u] == 0xE0030000u && d->code[pc0 + 9u] == 0x80E40000u && d->code[pc0 + 10u] == 0xA0E4000Cu &&
            d->code[pc0 + 11u] == 0x00000016u && d->code[pc0 + 12u] == 0x800F0001u && d->code[pc0 + 13u] == 0x90E40000u && d->code[pc0 + 14u] == 0xA0E40000u &&
            d->code[pc0 + 15u] == 0x00000002u && d->code[pc0 + 16u] == 0xC00F0000u && d->code[pc0 + 17u] == 0x80E40001u && d->code[pc0 + 18u] == 0xA0E4000Eu &&
            d->code[pc0 + 19u] == 0x0000FFFFu &&
            d->regs[0].used && d->regs[0].stream < 4u && sbase[d->regs[0].stream] &&
            (d->regs[0].dtype == 2u || d->regs[0].dtype == 3u)) {
            uint32_t st0 = d->regs[0].stream;
            uint32_t off0 = d->regs[0].off;
            uint32_t str0 = sstr[st0];
            const uint8_t *fp0 = sptr[st0] ? (sptr[st0] + off0) : NULL;
            uint32_t ga0 = sbase[st0] + off0;
            const float *c0 = g_vs_const[0], *c1 = g_vs_const[1], *c2 = g_vs_const[2], *c3 = g_vs_const[3];
            float c11x = g_vs_const[11][0], c11y = g_vs_const[11][1];
            float c12x = g_vs_const[12][0], c12y = g_vs_const[12][1];
            float c14x = g_vs_const[14][0], c14y = g_vs_const[14][1], c14z = g_vs_const[14][2], c14w = g_vs_const[14][3];
            g_unp_vsa_verts += count;
            const float c00 = c0[0], c01 = c0[1], c02 = c0[2];
            const float c10 = c1[0], c11_ = c1[1], c12_ = c1[2];
            const float c20 = c2[0], c21 = c2[1], c22 = c2[2];
            const float c30 = c3[0], c31 = c3[1], c32 = c3[2];
            if (fp0) {
                const uint8_t *vp = fp0;
                for (uint32_t i = 0u; i < count; i++, vp += str0) {
                    float x = fast_f32(vp), y = fast_f32(vp + 4u), z = fast_f32(vp + 8u);
                    D3D8Vert *outv = &g_vert_scratch[i];
                    outv->px  = x * c00 + y * c01 + z * c02 + c14x;
                    outv->py  = x * c10 + y * c11_ + z * c12_ + c14y;
                    outv->pz  = x * c20 + y * c21 + z * c22 + c14z;
                    outv->rhw = x * c30 + y * c31 + z * c32 + c14w;
                    outv->is_rhw = 2u;
                    outv->has_normal = 0u;
                    outv->diffuse = 0xFFFFFFFFu;
                    outv->has_diffuse = 0u;
                    outv->u0 = (x - c11x) * c12x;
                    outv->v0 = (y - c11y) * c12y;
                    outv->u1 = 0.0f; outv->v1 = 0.0f;
                    outv->tex_count = 2u;
                }
            } else {
                for (uint32_t i = 0u; i < count; i++) {
                    uint32_t vp = ga0 + i * str0;
                    float x = rd_f32(vp), y = rd_f32(vp + 4u), z = rd_f32(vp + 8u);
                    D3D8Vert *outv = &g_vert_scratch[i];
                    outv->px  = x * c00 + y * c01 + z * c02 + c14x;
                    outv->py  = x * c10 + y * c11_ + z * c12_ + c14y;
                    outv->pz  = x * c20 + y * c21 + z * c22 + c14z;
                    outv->rhw = x * c30 + y * c31 + z * c32 + c14w;
                    outv->is_rhw = 2u;
                    outv->has_normal = 0u;
                    outv->diffuse = 0xFFFFFFFFu;
                    outv->has_diffuse = 0u;
                    outv->u0 = (x - c11x) * c12x;
                    outv->v0 = (y - c11y) * c12y;
                    outv->u1 = 0.0f; outv->v1 = 0.0f;
                    outv->tex_count = 2u;
                }
            }
            return 1;
        }
        /* Fast-path B: IGI2 6-insn 2-UV VS (id=10):
         * MOV oD0, v4.wwwx; MOV oFog, v0.w; MUL oT0.xy, v0.xyyy, c11; MUL oT1.xy, v0.xyyy, c12; M3x4 r1, v0, c0; ADD oPos, r1, c<K>; END */
        if (pc0 + 22u < d->code_len &&
            d->code[pc0 + 0u] == 0x00000001u && d->code[pc0 + 1u] == 0xD00F0000u && d->code[pc0 + 2u] == 0x903F0004u &&
            d->code[pc0 + 3u] == 0x00000001u && d->code[pc0 + 4u] == 0xC00F0001u && d->code[pc0 + 5u] == 0x90FF0000u &&
            d->code[pc0 + 6u] == 0x00000005u && d->code[pc0 + 7u] == 0xE0030000u && d->code[pc0 + 8u] == 0x90540000u && d->code[pc0 + 9u] == 0xA0E4000Bu &&
            d->code[pc0 + 10u] == 0x00000005u && d->code[pc0 + 11u] == 0xE0030001u && d->code[pc0 + 12u] == 0x90540000u && d->code[pc0 + 13u] == 0xA0E4000Cu &&
            d->code[pc0 + 14u] == 0x00000016u && d->code[pc0 + 15u] == 0x800F0001u && d->code[pc0 + 16u] == 0x90E40000u && d->code[pc0 + 17u] == 0xA0E40000u &&
            d->code[pc0 + 18u] == 0x00000002u && d->code[pc0 + 19u] == 0xC00F0000u && d->code[pc0 + 20u] == 0x80E40001u &&
            (d->code[pc0 + 21u] & 0xFFFFF800u) == 0xA0E40000u && (d->code[pc0 + 21u] & 0x7FFu) < 96u &&
            d->code[pc0 + 22u] == 0x0000FFFFu &&
            d->regs[0].used && d->regs[0].stream < 4u && sbase[d->regs[0].stream] &&
            (d->regs[0].dtype == 2u || d->regs[0].dtype == 3u)) {
            uint32_t st0 = d->regs[0].stream, off0 = d->regs[0].off, str0 = sstr[st0];
            const uint8_t *fp0 = sptr[st0] ? (sptr[st0] + off0) : NULL;
            uint32_t ga0 = sbase[st0] + off0;
            uint32_t has_v4 = (d->regs[4].used && d->regs[4].stream < 4u && sbase[d->regs[4].stream]) ? 1u : 0u;
            uint32_t st4 = has_v4 ? d->regs[4].stream : 0u;
            uint32_t off4 = has_v4 ? d->regs[4].off : 0u;
            uint32_t str4 = has_v4 ? sstr[st4] : 0u;
            uint8_t dt4 = has_v4 ? d->regs[4].dtype : 255u;
            const uint8_t *fp4 = (has_v4 && sptr[st4]) ? (sptr[st4] + off4) : NULL;
            uint32_t ga4 = has_v4 ? (sbase[st4] + off4) : 0u;
            uint32_t cpos_idx = d->code[pc0 + 21u] & 0x7FFu;
            const float *c0 = g_vs_const[0], *c1 = g_vs_const[1], *c2 = g_vs_const[2], *c3 = g_vs_const[3];
            float c11x = g_vs_const[11][0], c11y = g_vs_const[11][1];
            float c12x = g_vs_const[12][0], c12y = g_vs_const[12][1];
            float cpx = g_vs_const[cpos_idx][0], cpy = g_vs_const[cpos_idx][1];
            float cpz = g_vs_const[cpos_idx][2], cpw = g_vs_const[cpos_idx][3];
            g_unp_vsb_verts += count;
            const float c00 = c0[0], c01 = c0[1], c02 = c0[2];
            const float c10 = c1[0], c11_ = c1[1], c12_ = c1[2];
            const float c20 = c2[0], c21 = c2[1], c22 = c2[2];
            const float c30 = c3[0], c31 = c3[1], c32 = c3[2];
            if (fp0 && fp4 && dt4 == 4u) {
                const uint8_t *vp = fp0, *dp = fp4;
                for (uint32_t i = 0u; i < count; i++, vp += str0, dp += str4) {
                    float x = fast_f32(vp), y = fast_f32(vp + 4u), z = fast_f32(vp + 8u);
                    uint32_t dc = fast_le32(dp);
                    uint32_t ca = (dc >> 16) & 0xFFu;
                    uint32_t cw = (dc >> 24) & 0xFFu;
                    D3D8Vert *outv = &g_vert_scratch[i];
                    outv->px  = x * c00 + y * c01 + z * c02 + cpx;
                    outv->py  = x * c10 + y * c11_ + z * c12_ + cpy;
                    outv->pz  = x * c20 + y * c21 + z * c22 + cpz;
                    outv->rhw = x * c30 + y * c31 + z * c32 + cpw;
                    outv->is_rhw = 2u;
                    outv->has_normal = 0u;
                    outv->diffuse = (ca << 24) | (cw << 16) | (cw << 8) | cw;
                    outv->has_diffuse = 1u;
                    outv->u0 = x * c11x;
                    outv->v0 = y * c11y;
                    outv->u1 = x * c12x;
                    outv->v1 = y * c12y;
                    outv->tex_count = 2u;
                }
            } else {
                for (uint32_t i = 0u; i < count; i++) {
                    float x, y, z;
                    if (fp0) {
                        const uint8_t *vp = fp0 + i * str0;
                        x = fast_f32(vp); y = fast_f32(vp + 4u); z = fast_f32(vp + 8u);
                    } else {
                        uint32_t vp = ga0 + i * str0;
                        x = rd_f32(vp); y = rd_f32(vp + 4u); z = rd_f32(vp + 8u);
                    }
                    uint32_t diff = 0x00FFFFFFu;
                    if (has_v4) {
                        if (dt4 == 4u) {
                            uint32_t dc = fp4 ? fast_le32(fp4 + i * str4) : RD32(ga4 + i * str4);
                            uint32_t ca = (dc >> 16) & 0xFFu;
                            uint32_t cw = (dc >> 24) & 0xFFu;
                            diff = (ca << 24) | (cw << 16) | (cw << 8) | cw;
                        } else if (dt4 == 3u) {
                            float vx = fp4 ? fast_f32(fp4 + i * str4) : rd_f32(ga4 + i * str4);
                            float vw = fp4 ? fast_f32(fp4 + i * str4 + 12u) : rd_f32(ga4 + i * str4 + 12u);
                            uint32_t ca = f32_to_u8_clamped(vx);
                            uint32_t cw = f32_to_u8_clamped(vw);
                            diff = (ca << 24) | (cw << 16) | (cw << 8) | cw;
                        } else if (dt4 <= 2u) {
                            float vx = fp4 ? fast_f32(fp4 + i * str4) : rd_f32(ga4 + i * str4);
                            uint32_t ca = f32_to_u8_clamped(vx);
                            diff = (ca << 24) | 0x00FFFFFFu;
                        } else if (dt4 == 6u) {
                            float vx = (float)(int16_t)(fp4 ? fast_le16(fp4 + i * str4) : RD16(ga4 + i * str4));
                            uint32_t ca = f32_to_u8_clamped(vx);
                            diff = (ca << 24) | 0x00FFFFFFu;
                        } else if (dt4 == 7u) {
                            float vx = (float)(int16_t)(fp4 ? fast_le16(fp4 + i * str4) : RD16(ga4 + i * str4));
                            float vw = (float)(int16_t)(fp4 ? fast_le16(fp4 + i * str4 + 6u) : RD16(ga4 + i * str4 + 6u));
                            uint32_t ca = f32_to_u8_clamped(vx);
                            uint32_t cw = f32_to_u8_clamped(vw);
                            diff = (ca << 24) | (cw << 16) | (cw << 8) | cw;
                        } else {
                            uint32_t dc = fp4 ? fast_le32(fp4 + i * str4) : RD32(ga4 + i * str4);
                            uint32_t ca = (dc & 0xFFu) ? 255u : 0u;
                            uint32_t cw = ((dc >> 24) & 0xFFu) ? 255u : 0u;
                            diff = (ca << 24) | (cw << 16) | (cw << 8) | cw;
                        }
                    }
                    D3D8Vert *outv = &g_vert_scratch[i];
                    outv->px  = x * c00 + y * c01 + z * c02 + cpx;
                    outv->py  = x * c10 + y * c11_ + z * c12_ + cpy;
                    outv->pz  = x * c20 + y * c21 + z * c22 + cpz;
                    outv->rhw = x * c30 + y * c31 + z * c32 + cpw;
                    outv->is_rhw = 2u;
                    outv->has_normal = 0u;
                    outv->diffuse = diff;
                    outv->has_diffuse = 1u;
                    outv->u0 = x * c11x;
                    outv->v0 = y * c11y;
                    outv->u1 = x * c12x;
                    outv->v1 = y * c12y;
                    outv->tex_count = 2u;
                }
            }
            return 1;
        }
        g_unp_vsi_calls++;
        g_unp_vsi_verts += count;
        uint8_t act_regs[16];
        uint32_t n_act = 0u;
        for (uint32_t ri = 0u; ri < 16u; ri++) {
            if (d->regs[ri].used) act_regs[n_act++] = (uint8_t)ri;
        }
        for (uint32_t i = 0u; i < count; i++) {
            float vreg[16][4];
            for (uint32_t ai = 0u; ai < n_act; ai++) {
                uint32_t ri = act_regs[ai];
                uint32_t st = d->regs[ri].stream;
                if (st >= 4u || !sbase[st]) {
                    vreg[ri][0] = 0.0f; vreg[ri][1] = 0.0f; vreg[ri][2] = 0.0f; vreg[ri][3] = 1.0f;
                    continue;
                }
                const uint8_t *fp = sptr[st] ? (sptr[st] + i * sstr[st] + d->regs[ri].off) : NULL;
                uint32_t p = sbase[st] + i * sstr[st] + d->regs[ri].off;
                uint8_t dt = d->regs[ri].dtype;
                if (fp) {
                    if (dt == 0u) {
                        vreg[ri][0] = fast_f32(fp); vreg[ri][1] = 0.0f; vreg[ri][2] = 0.0f; vreg[ri][3] = 1.0f;
                    } else if (dt == 1u) {
                        vreg[ri][0] = fast_f32(fp); vreg[ri][1] = fast_f32(fp + 4u); vreg[ri][2] = 0.0f; vreg[ri][3] = 1.0f;
                    } else if (dt == 2u) {
                        vreg[ri][0] = fast_f32(fp); vreg[ri][1] = fast_f32(fp + 4u); vreg[ri][2] = fast_f32(fp + 8u); vreg[ri][3] = 1.0f;
                    } else if (dt == 3u) {
                        vreg[ri][0] = fast_f32(fp); vreg[ri][1] = fast_f32(fp + 4u); vreg[ri][2] = fast_f32(fp + 8u); vreg[ri][3] = fast_f32(fp + 12u);
                    } else if (dt == 4u) {
                        uint32_t c = fast_le32(fp);
                        vreg[ri][0] = (float)((c >> 16) & 0xFFu) * (1.0f / 255.0f);
                        vreg[ri][1] = (float)((c >>  8) & 0xFFu) * (1.0f / 255.0f);
                        vreg[ri][2] = (float)(c & 0xFFu)         * (1.0f / 255.0f);
                        vreg[ri][3] = (float)((c >> 24) & 0xFFu) * (1.0f / 255.0f);
                    } else if (dt == 6u) {
                        vreg[ri][0] = (float)(int16_t)fast_le16(fp); vreg[ri][1] = (float)(int16_t)fast_le16(fp + 2u);
                        vreg[ri][2] = 0.0f; vreg[ri][3] = 1.0f;
                    } else if (dt == 7u) {
                        vreg[ri][0] = (float)(int16_t)fast_le16(fp); vreg[ri][1] = (float)(int16_t)fast_le16(fp + 2u);
                        vreg[ri][2] = (float)(int16_t)fast_le16(fp + 4u); vreg[ri][3] = (float)(int16_t)fast_le16(fp + 6u);
                    } else {
                        uint32_t c = fast_le32(fp);
                        vreg[ri][0] = (float)(c & 0xFFu); vreg[ri][1] = (float)((c >> 8) & 0xFFu);
                        vreg[ri][2] = (float)((c >> 16) & 0xFFu); vreg[ri][3] = (float)((c >> 24) & 0xFFu);
                    }
                } else if (dt == 0u) {
                    vreg[ri][0] = rd_f32(p); vreg[ri][1] = 0.0f; vreg[ri][2] = 0.0f; vreg[ri][3] = 1.0f;
                } else if (dt == 1u) {
                    vreg[ri][0] = rd_f32(p); vreg[ri][1] = rd_f32(p + 4u); vreg[ri][2] = 0.0f; vreg[ri][3] = 1.0f;
                } else if (dt == 2u) {
                    vreg[ri][0] = rd_f32(p); vreg[ri][1] = rd_f32(p + 4u); vreg[ri][2] = rd_f32(p + 8u); vreg[ri][3] = 1.0f;
                } else if (dt == 3u) {
                    vreg[ri][0] = rd_f32(p); vreg[ri][1] = rd_f32(p + 4u); vreg[ri][2] = rd_f32(p + 8u); vreg[ri][3] = rd_f32(p + 12u);
                } else if (dt == 4u) {
                    uint32_t c = RD32(p);
                    vreg[ri][0] = (float)((c >> 16) & 0xFFu) * (1.0f / 255.0f);
                    vreg[ri][1] = (float)((c >>  8) & 0xFFu) * (1.0f / 255.0f);
                    vreg[ri][2] = (float)(c & 0xFFu)         * (1.0f / 255.0f);
                    vreg[ri][3] = (float)((c >> 24) & 0xFFu) * (1.0f / 255.0f);
                } else if (dt == 6u) {
                    vreg[ri][0] = (float)(int16_t)RD16(p); vreg[ri][1] = (float)(int16_t)RD16(p + 2u);
                    vreg[ri][2] = 0.0f; vreg[ri][3] = 1.0f;
                } else if (dt == 7u) {
                    vreg[ri][0] = (float)(int16_t)RD16(p); vreg[ri][1] = (float)(int16_t)RD16(p + 2u);
                    vreg[ri][2] = (float)(int16_t)RD16(p + 4u); vreg[ri][3] = (float)(int16_t)RD16(p + 6u);
                } else {
                    uint32_t c = RD32(p);
                    vreg[ri][0] = (float)(c & 0xFFu); vreg[ri][1] = (float)((c >> 8) & 0xFFu);
                    vreg[ri][2] = (float)((c >> 16) & 0xFFu); vreg[ri][3] = (float)((c >> 24) & 0xFFu);
                }
            }
            if (d->insns_ok) vs11_exec_vertex_fast(d, vreg, &g_vert_scratch[i]); else vs11_exec_vertex(d, vreg, &g_vert_scratch[i]);
        }
        if (g_cur_vs_idx >= 0 && g_cur_vs_idx < 32 && !(g_vs_out_log_mask & (1u << g_cur_vs_idx))) {
            g_vs_out_log_mask |= (1u << g_cur_vs_idx);
            const D3D8Vert *v0 = &g_vert_scratch[0];
            igi2_logf("VS_OUT", "id=%d len=%u ver=%08X r0=(%u,%u,%u) r4=(%u,%u,%u) oPos=(%.2f,%.2f,%.2f,%.2f) oT0=(%.3f,%.3f) oT1=(%.3f,%.3f) diff=%08X t0=%d t1=%d",
                      (int)g_cur_vs_idx, (unsigned)d->code_len, (unsigned)d->code[0],
                      (unsigned)d->regs[0].used, (unsigned)d->regs[0].stream, (unsigned)d->regs[0].dtype,
                      (unsigned)d->regs[4].used, (unsigned)d->regs[4].stream, (unsigned)d->regs[4].dtype,
                      (double)v0->px, (double)v0->py, (double)v0->pz, (double)v0->rhw,
                      (double)v0->u0, (double)v0->v0, (double)v0->u1, (double)v0->v1,
                      (unsigned)v0->diffuse, (int)g_st.bound_tex[0], (int)g_st.bound_tex[1]);
            if (d->code_len > 1u && d->code_len <= 128u) {
                char bc[320];
                int bp = 0;
                uint32_t lim = d->code_len < 32u ? d->code_len : 32u;
                for (uint32_t ti = 1u; ti < lim && bp < 300; ti++) {
                    bp += snprintf(bc + bp, (size_t)(sizeof(bc) - (size_t)bp), "%08X ", (unsigned)d->code[ti]);
                }
                igi2_logf("VS_BC", "id=%d n=%u: %s", (int)g_cur_vs_idx, (unsigned)d->code_len, bc);
            }
        }
        return 1;
    }

    uint8_t tc = (uint8_t)(d->has_uv1 ? 2u : (d->has_uv0 ? 1u : 0u));

    for (uint32_t i = 0u; i < count; i++) {
        D3D8Vert *v = &g_vert_scratch[i];
        v->px = v->py = v->pz = 0.0f; v->rhw = 1.0f; v->is_rhw = 0u;
        v->nx = v->ny = v->nz = 0.0f; v->has_normal = d->has_norm;
        v->diffuse = 0xFFFFFFFFu; v->specular = 0u; v->has_diffuse = d->has_diff;
        v->u0 = v->v0 = v->u1 = v->v1 = 0.0f;
        v->tex_count = tc;

        if (d->has_pos && d->pos_stream < 4u && sbase[d->pos_stream]) {
            uint32_t p = sbase[d->pos_stream] + i * sstr[d->pos_stream] + d->pos_off;
            if (d->pos_dtype == 3u && d->pfunc == 0u) {
                v->px = rd_f32(p + 0u) * sx;
                v->py = rd_f32(p + 4u) * sy;
                v->pz = rd_f32(p + 8u);
                v->rhw = rd_f32(p + 12u);
                v->is_rhw = 1u;
            } else if (d->pos_dtype == 1u) {
                v->px = rd_f32(p + 0u);
                v->py = rd_f32(p + 4u);
                v->pz = 0.0f;
            } else {
                v->px = rd_f32(p + 0u);
                v->py = rd_f32(p + 4u);
                v->pz = rd_f32(p + 8u);
            }
        }
        if (d->has_diff && d->diff_stream < 4u && sbase[d->diff_stream]) {
            uint32_t p = sbase[d->diff_stream] + i * sstr[d->diff_stream] + d->diff_off;
            v->diffuse = RD32(p);
        }
        if (d->has_uv0 && d->uv0_stream < 4u && sbase[d->uv0_stream]) {
            uint32_t p = sbase[d->uv0_stream] + i * sstr[d->uv0_stream] + d->uv0_off;
            if (d->uv0_dtype == 6u) { /* SHORT2 */
                v->u0 = (float)(int16_t)RD16(p + 0u);
                v->v0 = (float)(int16_t)RD16(p + 2u);
            } else {
                v->u0 = rd_f32(p + 0u);
                v->v0 = (d->uv0_dtype >= 1u) ? rd_f32(p + 4u) : 0.0f;
            }
        }
        if (d->has_uv1 && d->uv1_stream < 4u && sbase[d->uv1_stream]) {
            uint32_t p = sbase[d->uv1_stream] + i * sstr[d->uv1_stream] + d->uv1_off;
            if (d->uv1_dtype == 6u) {
                v->u1 = (float)(int16_t)RD16(p + 0u);
                v->v1 = (float)(int16_t)RD16(p + 2u);
            } else {
                v->u1 = rd_f32(p + 0u);
                v->v1 = (d->uv1_dtype >= 1u) ? rd_f32(p + 4u) : 0.0f;
            }
        } else {
            v->u1 = v->u0; v->v1 = v->v0;
        }
    }
    return 1;
}

/* ---- Lookup Helpers (O(1) tagged fast-path + fallback) ---- */
static inline uint32_t d3d8_fast_rd32(uint32_t addr);
static int32_t find_vb(uint32_t obj) {
    if (obj >= 0x00400000u && d3d8_fast_rd32(obj + 8u) == D3D8_OBJ_MAGIC) {
        int32_t id = (int32_t)d3d8_fast_rd32(obj + 4u);
        if (id >= 0 && id < D3D8_MAX_VBS && g_vbs[id].used && g_vbs[id].guest_obj == obj) return id;
    }
    for (int32_t i = 0; i < D3D8_MAX_VBS; i++)
        if (g_vbs[i].used && g_vbs[i].guest_obj == obj) return i;
    return -1;
}
static int32_t find_ib(uint32_t obj) {
    if (obj >= 0x00400000u && d3d8_fast_rd32(obj + 8u) == D3D8_OBJ_MAGIC) {
        int32_t id = (int32_t)d3d8_fast_rd32(obj + 4u);
        if (id >= 0 && id < D3D8_MAX_IBS && g_ibs[id].used && g_ibs[id].guest_obj == obj) return id;
    }
    for (int32_t i = 0; i < D3D8_MAX_IBS; i++)
        if (g_ibs[i].used && g_ibs[i].guest_obj == obj) return i;
    return -1;
}
static int32_t find_tex(uint32_t obj) {
    if (obj >= 0x00400000u && d3d8_fast_rd32(obj + 8u) == D3D8_OBJ_MAGIC) {
        int32_t id = (int32_t)d3d8_fast_rd32(obj + 4u);
        if (id >= 0 && id < D3D8_MAX_TEXTURES && g_texs[id].used && g_texs[id].guest_obj == obj) return id;
    }
    for (int32_t i = 0; i < D3D8_MAX_TEXTURES; i++)
        if (g_texs[i].used && g_texs[i].guest_obj == obj) return i;
    return -1;
}
static int32_t find_surf(uint32_t obj) {
    if (obj >= 0x00400000u && d3d8_fast_rd32(obj + 8u) == D3D8_OBJ_MAGIC) {
        int32_t id = (int32_t)d3d8_fast_rd32(obj + 4u);
        if (id >= 0 && id < D3D8_MAX_SURFACES && g_surfs[id].used && g_surfs[id].guest_obj == obj) return id;
    }
    for (int32_t i = 0; i < D3D8_MAX_SURFACES; i++)
        if (g_surfs[i].used && g_surfs[i].guest_obj == obj) return i;
    return -1;
}

static uint32_t alloc_com_obj_id(uint32_t vtbl, int32_t id) {
    uint32_t obj = igi2_heap_alloc(16u);
    if (obj) {
        WR32(obj, vtbl);
        WR32(obj + 4u, (uint32_t)id);
        WR32(obj + 8u, D3D8_OBJ_MAGIC);
    }
    return obj;
}
static uint32_t alloc_com_obj(uint32_t vtbl) {
    return alloc_com_obj_id(vtbl, -1);
}

static uint32_t d3d8_tex_ensure_mip(int32_t tid, uint32_t lv) {
    if (tid < 0 || lv >= g_texs[tid].levels) return 0u;
    D3D8Tex *t = &g_texs[tid];
    if (!t->guest_mips[lv] && t->mip_size[lv] > 0u) {
        t->guest_mips[lv] = igi2_heap_alloc(t->mip_size[lv]);
    }
    return t->guest_mips[lv];
}

static void d3d8_tex_release_mip_staging(int32_t tid, uint32_t lv) {
    if (tid < 0 || lv >= g_texs[tid].levels) return;
    D3D8Tex *t = &g_texs[tid];
    if (t->pool == 2u || t->mip_keep[lv]) return;
    if (t->guest_mips[lv]) {
        igi2_heap_free(t->guest_mips[lv]);
        t->guest_mips[lv] = 0u;
    }
    if (t->surf_guest[lv]) {
        int32_t sid = find_surf(t->surf_guest[lv]);
        if (sid >= 0 && g_surfs[sid].parent_tex == tid) {
            g_surfs[sid].guest_data = 0u;
        }
    }
}

static uint32_t build_vtable(uint32_t iface, uint32_t num_slots) {
    uint32_t vt = guest_virt_alloc(num_slots * 4u);
    for (uint32_t s = 0; s < num_slots; s++) {
        WR32(vt + s * 4u, D3D8_MAKE_THUNK(iface, s));
    }
    return vt;
}

/* ---- Initialization ---- */
void d3d8_init(void) {
    if (g_initialized) return;
    memset(g_vbs, 0, sizeof(g_vbs));
    memset(g_ibs, 0, sizeof(g_ibs));
    memset(g_texs, 0, sizeof(g_texs));
    memset(g_surfs, 0, sizeof(g_surfs));
    memset(g_sblocks, 0, sizeof(g_sblocks));
    memset(g_vs_decls, 0, sizeof(g_vs_decls));
    g_cur_vs_idx = -1;
    d3d8_reset_states();

    g_vtbl_d3d    = build_vtable(D3D8_IFACE_D3D,    16u);
    g_vtbl_device = build_vtable(D3D8_IFACE_DEVICE, 97u);
    g_vtbl_vb     = build_vtable(D3D8_IFACE_VB,     14u);
    g_vtbl_ib     = build_vtable(D3D8_IFACE_IB,     14u);
    g_vtbl_tex    = build_vtable(D3D8_IFACE_TEX,    19u);
    g_vtbl_surf   = build_vtable(D3D8_IFACE_SURF,   11u);
    g_initialized = 1;
}

uint32_t d3d8_Direct3DCreate8(uint32_t sdk_version) {
    (void)sdk_version;
    d3d8_init();
    if (!g_d3d_obj) g_d3d_obj = alloc_com_obj(g_vtbl_d3d);
    return g_d3d_obj;
}

/* ---- Fill D3DCAPS8 (exact DX8.1 212-byte / 0xD4 layout — NEVER exceed 212!) ---- */
static void d3d8_fill_caps(uint32_t pCaps) {
    if (!pCaps) return;
    guest_zero(pCaps, 212u);
    WR32(pCaps +   0u, 1u);           /* DeviceType = D3DDEVTYPE_HAL */
    WR32(pCaps +   4u, 0u);           /* AdapterOrdinal */
    WR32(pCaps +   8u, 0x00020000u);  /* Caps: READ_SCANLINE */
    WR32(pCaps +  12u, 0x20020000u);  /* Caps2: FULLSCREENGAMMA | DYNAMICTEXTURES */
    WR32(pCaps +  16u, 0x00000320u);  /* Caps3 */
    WR32(pCaps +  20u, 0x80000001u);  /* PresentationIntervals: ONE | IMMEDIATE */
    WR32(pCaps +  24u, 0x00000001u);  /* CursorCaps: COLOR */
    WR32(pCaps +  28u, 0x001BBEF0u);  /* DevCaps: HWTRANSFORMANDLIGHT | DRAWPRIMTLVERTEX | TEXTUREVIDEOMEMORY */
    WR32(pCaps +  32u, 0x000000FFu);  /* PrimitiveMiscCaps: MASKZ | CULL* | COLORWRITEENABLE | TSSARGTEMP */
    WR32(pCaps +  36u, 0x0003F3F3u);  /* RasterCaps: DITHER | ZTEST | FOGVERTEX | FOGTABLE | WFOG | ZFOG | ANISOTROPY */
    WR32(pCaps +  40u, 0x000000FFu);  /* ZCmpCaps: all */
    WR32(pCaps +  44u, 0x00001FFFu);  /* SrcBlendCaps: all */
    WR32(pCaps +  48u, 0x00001FFFu);  /* DestBlendCaps: all */
    WR32(pCaps +  52u, 0x000000FFu);  /* AlphaCmpCaps: all */
    WR32(pCaps +  56u, 0x00084208u);  /* ShadeCaps: GOURAUD RGB/SPEC/ALPHA/FOG */
    WR32(pCaps +  60u, 0x00004445u);  /* TextureCaps: ALPHA | PERSPECTIVE | PROJECTED | MIPMAP (no cubemap/volumemap) */
    WR32(pCaps +  64u, 0x03030700u);  /* TextureFilterCaps */
    WR32(pCaps +  68u, 0u);           /* CubeTextureFilterCaps: none */
    WR32(pCaps +  72u, 0u);           /* VolumeTextureFilterCaps: none */
    WR32(pCaps +  76u, 0x0000003Fu);  /* TextureAddressCaps: all */
    WR32(pCaps +  80u, 0u);           /* VolumeTextureAddressCaps: none */
    WR32(pCaps +  84u, 0x0000001Fu);  /* LineCaps */
    WR32(pCaps +  88u, 2048u);        /* MaxTextureWidth */
    WR32(pCaps +  92u, 2048u);        /* MaxTextureHeight */
    WR32(pCaps +  96u, 0u);           /* MaxVolumeExtent: none */
    WR32(pCaps + 100u, 8192u);        /* MaxTextureRepeat */
    WR32(pCaps + 104u, 2048u);        /* MaxTextureAspectRatio */
    WR32(pCaps + 108u, 8u);           /* MaxAnisotropy */
    wr_f32(pCaps + 112u, 1e10f);      /* MaxVertexW */
    wr_f32(pCaps + 116u, -1e8f);      /* GuardBandLeft */
    wr_f32(pCaps + 120u, -1e8f);      /* GuardBandTop */
    wr_f32(pCaps + 124u,  1e8f);      /* GuardBandRight */
    wr_f32(pCaps + 128u,  1e8f);      /* GuardBandBottom */
    wr_f32(pCaps + 132u,  0.0f);      /* ExtentsAdjust */
    WR32(pCaps + 136u, 0x000000FFu);  /* StencilCaps */
    WR32(pCaps + 140u, 0x00080008u);  /* FVFCaps */
    WR32(pCaps + 144u, 0x00FFFFFFu);  /* TextureOpCaps: all */
    WR32(pCaps + 148u, 8u);           /* MaxTextureBlendStages (IGI 2 requires >= 2) */
    WR32(pCaps + 152u, 8u);           /* MaxSimultaneousTextures (IGI 2 requires >= 2) */
    WR32(pCaps + 156u, 0x0000007Fu);  /* VertexProcessingCaps */
    WR32(pCaps + 160u, 8u);           /* MaxActiveLights */
    WR32(pCaps + 164u, 6u);           /* MaxUserClipPlanes */
    WR32(pCaps + 168u, 4u);           /* MaxVertexBlendMatrices */
    WR32(pCaps + 172u, 255u);         /* MaxVertexBlendMatrixIndex */
    wr_f32(pCaps + 176u, 64.0f);      /* MaxPointSize */
    WR32(pCaps + 180u, 0x000FFFFFu);  /* MaxPrimitiveCount */
    WR32(pCaps + 184u, 0x000FFFFFu);  /* MaxVertexIndex */
    WR32(pCaps + 188u, 16u);          /* MaxStreams */
    WR32(pCaps + 192u, 256u);         /* MaxStreamStride */
    WR32(pCaps + 196u, 0xFFFE0000u);  /* VertexShaderVersion = D3DVS_VERSION(0,0) */
    WR32(pCaps + 200u, 96u);          /* MaxVertexShaderConst */
    WR32(pCaps + 204u, 0xFFFF0000u);  /* PixelShaderVersion = D3DPS_VERSION(0,0) */
    wr_f32(pCaps + 208u, 1.0f);       /* MaxPixelShaderValue */
}

/* ---- Standard Display Modes (720p default + 4:3 fallbacks) ---- */
static const struct { uint32_t w, h, fmt; } g_modes[] = {
    { 1280, 720, D3DFMT_X8R8G8B8 },
    { 1024, 768, D3DFMT_X8R8G8B8 },
    {  800, 600, D3DFMT_X8R8G8B8 },
    {  640, 480, D3DFMT_X8R8G8B8 },
    { 1280, 720, D3DFMT_R5G6B5   },
    {  800, 600, D3DFMT_R5G6B5   }
};
#define NUM_MODES (sizeof(g_modes) / sizeof(g_modes[0]))

/* ---- COM Method Dispatchers ---- */
static uint32_t dispatch_d3d(uint32_t slot, uint32_t esp, uint32_t *out_pop) {
    uint32_t a2 = RD32(esp + 12u), a3 = RD32(esp + 16u);
    uint32_t a4 = RD32(esp + 20u), a5 = RD32(esp + 24u), a6 = RD32(esp + 28u);
    switch (slot) {
        case 0: *out_pop = 12u; if (a2) WR32(a2, RD32(esp + 4u)); return D3D_OK;
        case 1: *out_pop = 4u;  return 1u;
        case 2: *out_pop = 4u;  return 0u;
        case 3: *out_pop = 8u;  return D3D_OK;
        case 4: *out_pop = 4u;  return 1u; /* GetAdapterCount */
        case 5: /* GetAdapterIdentifier(adapter, flags, pIdent) */
            *out_pop = 16u;
            if (a3) {
                guest_zero(a3, 1072u);
                guest_write_str(a3 + 0u,   "nv4_disp.dll", 512u);
                guest_write_str(a3 + 512u, "PS3 RSX Reality Synthesizer (D3D8)", 512u);
                WR32(a3 + 1032u, 0x10DEu);
                WR32(a3 + 1036u, 0x0091u);
            }
            return D3D_OK;
        case 6: *out_pop = 8u;  return (uint32_t)NUM_MODES;
        case 7: /* EnumAdapterModes(adapter, mode, pMode) */
            *out_pop = 16u;
            if (a2 >= NUM_MODES || !a3) return D3DERR_INVALIDCALL;
            WR32(a3 +  0u, g_modes[a2].w);
            WR32(a3 +  4u, g_modes[a2].h);
            WR32(a3 +  8u, 60u);
            WR32(a3 + 12u, g_modes[a2].fmt);
            return D3D_OK;
        case 8: /* GetAdapterDisplayMode(adapter, pMode) */
            *out_pop = 12u;
            if (a2) {
                WR32(a2 +  0u, 1280u);
                WR32(a2 +  4u, 720u);
                WR32(a2 +  8u, 60u);
                WR32(a2 + 12u, D3DFMT_X8R8G8B8);
            }
            return D3D_OK;
        case 9:  *out_pop = 24u; return D3D_OK;
        case 10: *out_pop = 28u; if (a5 == 4u || a5 == 5u) return D3DERR_NOTAVAILABLE; return d3d8_fmt_supported(a6) ? D3D_OK : D3DERR_NOTAVAILABLE;
        case 11: *out_pop = 24u; return (a4 <= 1u) ? D3D_OK : D3DERR_NOTAVAILABLE;
        case 12: *out_pop = 24u; return D3D_OK;
        case 13: *out_pop = 16u; d3d8_fill_caps(a3); return D3D_OK;
        case 14: *out_pop = 8u;  return 0x10001u;
        case 15: /* CreateDevice(adapter, devType, hFocus, behav, pPP, ppDev) */
            *out_pop = 28u;
            if (!g_device_obj) g_device_obj = alloc_com_obj(g_vtbl_device);
            d3d8_reset_states();
            if (a5) {
                uint32_t bw = RD32(a5 + 0u), bh = RD32(a5 + 4u);
                if (bw >= 320u && bw <= 1920u) g_st.backbuf_w = bw;
                if (bh >= 200u && bh <= 1080u) g_st.backbuf_h = bh;
                g_st.vp_w = g_st.backbuf_w;
                g_st.vp_h = g_st.backbuf_h;
            }
            if (!g_backbuf_surf) {
                g_backbuf_surf = alloc_com_obj(g_vtbl_surf);
                g_surfs[0].used = 1; g_surfs[0].guest_obj = g_backbuf_surf;
                g_surfs[0].width = g_st.backbuf_w; g_surfs[0].height = g_st.backbuf_h;
                g_surfs[0].format = D3DFMT_X8R8G8B8; g_surfs[0].parent_tex = -1;
            }
            if (!g_depth_surf) {
                g_depth_surf = alloc_com_obj(g_vtbl_surf);
                g_surfs[1].used = 1; g_surfs[1].guest_obj = g_depth_surf;
                g_surfs[1].width = g_st.backbuf_w; g_surfs[1].height = g_st.backbuf_h;
                g_surfs[1].format = D3DFMT_D24S8; g_surfs[1].parent_tex = -1;
            }
            if (g_backend.on_init) g_backend.on_init(g_st.backbuf_w, g_st.backbuf_h);
            if (a6) WR32(a6, g_device_obj);
            return D3D_OK;
        default:
            *out_pop = 4u;
            return D3D_OK;
    }
}

static inline uint32_t d3d8_fast_rd32(uint32_t addr) {
    uint32_t pg  = addr >> GUEST_PAGE_SHIFT;
    uint32_t off = addr & GUEST_PAGE_MASK;
    if (__builtin_expect(pg < GUEST_NUM_PAGES && off <= (GUEST_PAGE_SIZE - 4u), 1)) {
        const uint8_t *base = g_guest_pages[pg];
        if (__builtin_expect(base != NULL, 1)) return fast_le32(base + off);
    }
    return RD32(addr);
}

static uint32_t dispatch_device(uint32_t slot, uint32_t esp, uint32_t *out_pop) {
    /* v54: Ultra-fast paths for the 4 hottest D3D8 calls (~14,000+ calls/frame) — avoid 8x RD32 */
    if (__builtin_expect(slot == 50u, 0)) { /* SetRenderState(state, val) */
        *out_pop = 12u;
        uint32_t s = d3d8_fast_rd32(esp + 8u);
        uint32_t v = d3d8_fast_rd32(esp + 12u);
        if (s < D3D8_MAX_RS) {
            if (g_recording_sb >= 0) {
                g_sblocks[g_recording_sb].rs[s] = v;
                g_sblocks[g_recording_sb].rs_mask[s] = 1;
            } else if (g_st.rs[s] != v) {
                g_st.rs[s] = v;
            }
        }
        return D3D_OK;
    }
    if (__builtin_expect(slot == 63u, 0)) { /* SetTextureStageState(stage, type, val) */
        *out_pop = 16u;
        uint32_t stg = d3d8_fast_rd32(esp + 8u);
        uint32_t typ = d3d8_fast_rd32(esp + 12u);
        uint32_t val = d3d8_fast_rd32(esp + 16u);
        if (stg < D3D8_MAX_STAGES && typ < D3D8_MAX_TSS) {
            if (g_recording_sb >= 0) {
                g_sblocks[g_recording_sb].tss[stg][typ] = val;
                g_sblocks[g_recording_sb].tss_mask[stg][typ] = 1;
            } else if (g_st.tss[stg][typ] != val) {
                g_st.tss[stg][typ] = val;
            }
        }
        return D3D_OK;
    }
    if (__builtin_expect(slot == 61u, 0)) { /* SetTexture(stage, pTex) */
        *out_pop = 12u;
        uint32_t stg = d3d8_fast_rd32(esp + 8u);
        uint32_t tex = d3d8_fast_rd32(esp + 12u);
        if (stg < D3D8_MAX_STAGES) {
            g_st.bound_tex[stg] = tex ? find_tex(tex) : -1;
        }
        return D3D_OK;
    }
    if (__builtin_expect(slot == 37u, 0)) { /* SetTransform(state, pMatrix) */
        *out_pop = 12u;
        uint32_t st_id = d3d8_fast_rd32(esp + 8u);
        uint32_t mptr  = d3d8_fast_rd32(esp + 12u);
        if (mptr) {
            float *dst = NULL;
            if (st_id == D3DTS_WORLD)           dst = g_st.mat_world;
            else if (st_id == D3DTS_VIEW)       dst = g_st.mat_view;
            else if (st_id == D3DTS_PROJECTION) dst = g_st.mat_proj;
            if (dst) {
                uint32_t pg  = mptr >> GUEST_PAGE_SHIFT;
                uint32_t off = mptr & GUEST_PAGE_MASK;
                if (__builtin_expect(pg < GUEST_NUM_PAGES && off <= (GUEST_PAGE_SIZE - 64u) && g_guest_pages[pg] != NULL, 1)) {
                    const uint8_t *mp = g_guest_pages[pg] + off;
                    for (int i = 0; i < 16; i++, mp += 4u) {
                        uint32_t u = fast_le32(mp);
                        memcpy(&dst[i], &u, 4u);
                    }
                } else {
                    for (int i = 0; i < 16; i++) dst[i] = rd_f32(mptr + (uint32_t)i * 4u);
                }
                if (st_id != D3DTS_WORLD) g_vp_dirty = 1;
                g_mvp_dirty = 1;
            }
        }
        return D3D_OK;
    }

    uint32_t a1 = d3d8_fast_rd32(esp +  8u), a2 = d3d8_fast_rd32(esp + 12u), a3 = d3d8_fast_rd32(esp + 16u);
    uint32_t a4 = d3d8_fast_rd32(esp + 20u), a5 = d3d8_fast_rd32(esp + 24u), a6 = d3d8_fast_rd32(esp + 28u);
    uint32_t a7 = d3d8_fast_rd32(esp + 32u), a8 = d3d8_fast_rd32(esp + 36u);

    switch (slot) {
        case 0:  *out_pop = 12u; if (a2) WR32(a2, RD32(esp + 4u)); return D3D_OK;
        case 1:  *out_pop = 4u;  return 1u;
        case 2:  *out_pop = 4u;  return 0u;
        case 3:  *out_pop = 4u;  return D3D_OK;
        case 4:  *out_pop = 4u;  return 192u * 1024u * 1024u;
        case 5:  *out_pop = 8u;  return D3D_OK;
        case 6:  *out_pop = 8u;  if (a1) WR32(a1, g_d3d_obj); return D3D_OK;
        case 7:  *out_pop = 8u;  d3d8_fill_caps(a1); return D3D_OK;
        case 8:  *out_pop = 8u;
            if (a1) { WR32(a1, g_st.backbuf_w); WR32(a1+4, g_st.backbuf_h); WR32(a1+8, 60u); WR32(a1+12, D3DFMT_X8R8G8B8); }
            return D3D_OK;
        case 9:  *out_pop = 8u;  if (a1) guest_zero(a1, 16u); return D3D_OK;
        case 10: *out_pop = 16u; return D3D_OK;
        case 11: *out_pop = 16u; return D3D_OK;
        case 12: *out_pop = 8u;  return 0u;
        case 13: *out_pop = 12u; return D3D_OK;
        case 14: /* Reset(pPP) */
            *out_pop = 8u;
            if (a1) {
                uint32_t bw = RD32(a1 + 0u), bh = RD32(a1 + 4u);
                if (bw >= 320u && bw <= 1920u) g_st.backbuf_w = bw;
                if (bh >= 200u && bh <= 1080u) g_st.backbuf_h = bh;
                g_st.vp_w = g_st.backbuf_w; g_st.vp_h = g_st.backbuf_h;
            }
            return D3D_OK;
        case 15: { /* Present */
            static uint32_t s_pres_n = 0u;
            *out_pop = 20u;
            s_pres_n++; g_d3d8_frame_num++;
            if (s_pres_n == 1u || (s_pres_n % 60u) == 0u) {
                igi2_logf("D3D8", "Present #%u (backbuf=%ux%u tex0=%d fvf=0x%X)",
                          (unsigned)s_pres_n, (unsigned)g_st.backbuf_w,
                          (unsigned)g_st.backbuf_h, (int)g_st.bound_tex[0],
                          (unsigned)g_cur_fvf);
                igi2_logf("D3D8_STAT", "dp=%u dip=%u dpup=%u dipup=%u vs=%u vb1=%u clip=%u stenc=%u offrt=%u vbc_hit=%u fill=%u miss=%u kb=%u | unp: vsA=%u vsB=%u vsInt=%u(%u) vbm=%u",
                          (unsigned)g_st_dp, (unsigned)g_st_dip, (unsigned)g_st_dpup, (unsigned)g_st_dipup,
                          (unsigned)g_st_vs, (unsigned)g_st_vb1,
                          (unsigned)g_st_clip, (unsigned)g_st_stenc, (unsigned)g_st_offrt,
                          (unsigned)g_vb_cache_hits, (unsigned)g_vb_cache_fills, (unsigned)g_vb_cache_miss,
                          (unsigned)(g_vb_cache_bytes >> 10),
                          (unsigned)g_unp_vsa_verts, (unsigned)g_unp_vsb_verts,
                          (unsigned)g_unp_vsi_verts, (unsigned)g_unp_vsi_calls,
                          (unsigned)g_unp_vbm_verts);
                {
                    uint32_t printed = 0u;
                    for (uint32_t vi = 0u; vi < D3D8_MAX_VS && printed < 2u; vi++) {
                        if (g_vs_decls[vi].valid && g_vs_decls[vi].num_streams > 1u &&
                            (vi == 0u || vi == 10u || printed == 0u)) {
                            D3D8VSDecl *dd = &g_vs_decls[vi];
                            printed++;
                            igi2_logf("VS_MULTI", "id=%u st=%u fn=0x%X pos=%u:%u(%u) diff=%u:%u uv0=%u:%u(%u) uv1=%u:%u(%u) t=[%08X %08X %08X %08X %08X %08X %08X %08X]",
                                      (unsigned)vi, (unsigned)dd->num_streams, (unsigned)dd->pfunc,
                                      (unsigned)dd->pos_stream, (unsigned)dd->pos_off, (unsigned)dd->pos_dtype,
                                      (unsigned)dd->diff_stream, (unsigned)dd->diff_off,
                                      (unsigned)dd->uv0_stream, (unsigned)dd->uv0_off, (unsigned)dd->uv0_dtype,
                                      (unsigned)dd->uv1_stream, (unsigned)dd->uv1_off, (unsigned)dd->uv1_dtype,
                                      (unsigned)dd->raw_toks[0], (unsigned)dd->raw_toks[1],
                                      (unsigned)dd->raw_toks[2], (unsigned)dd->raw_toks[3],
                                      (unsigned)dd->raw_toks[4], (unsigned)dd->raw_toks[5],
                                      (unsigned)dd->raw_toks[6], (unsigned)dd->raw_toks[7]);
                        }
                    }
                }
            }
            uint32_t frame_draws = g_st_dp + g_st_dip + g_st_dpup + g_st_dipup;
            g_st_dp = g_st_dip = g_st_dpup = g_st_dipup = 0u;
            g_st_vs = g_st_vb1 = g_st_clip = g_st_stenc = g_st_offrt = 0u;
            g_vb_cache_hits = g_vb_cache_fills = g_vb_cache_miss = 0u;
            g_unp_vsa_verts = g_unp_vsb_verts = g_unp_vsi_verts = g_unp_vsi_calls = g_unp_vbm_verts = 0u;
            g_offscreen_rt = 0;
            if (g_backend.on_present) g_backend.on_present();
            win32_on_present(frame_draws);
            recomp_rt_on_present();
            return D3D_OK;
        }
        case 16: *out_pop = 16u; if (a3) WR32(a3, g_backbuf_surf); return D3D_OK;
        case 17: *out_pop = 8u;  if (a1) { WR32(a1, 0u); WR32(a1+4, 0u); } return D3D_OK;
        case 18: *out_pop = 12u; return D3D_OK;
        case 19: *out_pop = 8u;  return D3D_OK;
        case 20: { /* CreateTexture(w, h, levels, usage, fmt, pool, ppTex) */
            *out_pop = 32u;
            int32_t id = -1;
            for (int32_t i = 0; i < D3D8_MAX_TEXTURES; i++) if (!g_texs[i].used) { id = i; break; }
            if (id < 0) { igi2_logf("D3D8", "OOVM: textures full (%d)", D3D8_MAX_TEXTURES); return D3DERR_OUTOFVIDEOMEMORY; }
            D3D8Tex *t = &g_texs[id];
            memset(t, 0, sizeof(*t));
            t->used = 1; t->refcount = 1;
            t->guest_obj = alloc_com_obj_id(g_vtbl_tex, id);
            t->width = a1 ? a1 : 1u; t->height = a2 ? a2 : 1u;
            t->usage = a4; t->format = a5; t->pool = a6;
            uint32_t lv = a3;
            if (lv == 0u) {
                uint32_t m = (t->width > t->height) ? t->width : t->height;
                lv = 1u; while (m > 1u && lv < 12u) { m >>= 1; lv++; }
            }
            if (lv > 12u) lv = 12u;
            t->levels = lv;
            for (uint32_t l = 0; l < lv; l++) {
                uint32_t mw = t->width >> l;  if (mw == 0) mw = 1;
                uint32_t mh = t->height >> l; if (mh == 0) mh = 1;
                d3d8_calc_surface_layout(t->format, mw, mh, &t->mip_pitch[l], &t->mip_size[l]);
                t->guest_mips[l] = 0u;
                t->mip_keep[l] = 0u;
            }
            {
                static int s_ctex_logged = 0;
                if (!s_ctex_logged) {
                    s_ctex_logged = 1;
                    igi2_logf("D3D8", "FIRST CreateTexture: %ux%u lv=%u fmt=0x%X usage=0x%X",
                              (unsigned)t->width, (unsigned)t->height, (unsigned)t->levels,
                              (unsigned)t->format, (unsigned)t->usage);
                }
            }
            if (a7) WR32(a7, t->guest_obj);
            return D3D_OK;
        }
        case 21: {
            static int s_vol_logged = 0;
            *out_pop = 36u;
            if (!s_vol_logged) {
                s_vol_logged = 1;
                igi2_logf("D3D8", "CreateVolumeTexture(%ux%ux%u fmt=0x%X) -> NOTAVAILABLE",
                          (unsigned)a1, (unsigned)a2, (unsigned)a3, (unsigned)a5);
            }
            return D3DERR_NOTAVAILABLE;
        }
        case 22: {
            static int s_cube_logged = 0;
            *out_pop = 28u;
            if (!s_cube_logged) {
                s_cube_logged = 1;
                igi2_logf("D3D8", "CreateCubeTexture(edge=%u lv=%u fmt=0x%X) -> NOTAVAILABLE",
                          (unsigned)a1, (unsigned)a2, (unsigned)a4);
            }
            return D3DERR_NOTAVAILABLE;
        }
        case 23: { /* CreateVertexBuffer(len, usage, fvf, pool, ppVB) */
            *out_pop = 24u;
            int32_t id = -1;
            for (int32_t i = 0; i < D3D8_MAX_VBS; i++) if (!g_vbs[i].used) { id = i; break; }
            if (id < 0) { igi2_logf("D3D8", "OOVM: VBs full (%d)", D3D8_MAX_VBS); return D3DERR_OUTOFVIDEOMEMORY; }
            D3D8VB *vb = &g_vbs[id];
            memset(vb, 0, sizeof(*vb));
            vb->used = 1; vb->refcount = 1;
            vb->guest_obj = alloc_com_obj_id(g_vtbl_vb, id);
            vb->length = a1 ? a1 : 64u; vb->usage = a2; vb->fvf = a3;
            vb->guest_data = igi2_heap_alloc(vb->length);
            vb->vb_dirty = 1u;
            vb->vb_dynamic = (a2 & 0x00000200u) ? 1u : 0u;
            if (a5) WR32(a5, vb->guest_obj);
            return D3D_OK;
        }
        case 24: { /* CreateIndexBuffer(len, usage, fmt, pool, ppIB) */
            *out_pop = 24u;
            int32_t id = -1;
            for (int32_t i = 0; i < D3D8_MAX_IBS; i++) if (!g_ibs[i].used) { id = i; break; }
            if (id < 0) { igi2_logf("D3D8", "OOVM: IBs full (%d)", D3D8_MAX_IBS); return D3DERR_OUTOFVIDEOMEMORY; }
            D3D8IB *ib = &g_ibs[id];
            memset(ib, 0, sizeof(*ib));
            ib->used = 1; ib->refcount = 1;
            ib->guest_obj = alloc_com_obj_id(g_vtbl_ib, id);
            ib->length = a1 ? a1 : 64u; ib->usage = a2; ib->format = a3;
            ib->guest_data = igi2_heap_alloc(ib->length);
            ib->ib_dirty = 1u;
            ib->ib_dynamic = (a2 & 0x00000200u) ? 1u : 0u;
            if (a5) WR32(a5, ib->guest_obj);
            return D3D_OK;
        }
        case 25:
        case 26:
        case 27: {
            *out_pop = (slot == 25) ? 28u : (slot == 26 ? 24u : 20u);
            uint32_t pp = (slot == 25) ? a6 : (slot == 26 ? a5 : a4);
            int32_t id = -1;
            for (int32_t i = 2; i < D3D8_MAX_SURFACES; i++) if (!g_surfs[i].used) { id = i; break; }
            if (id < 0) { igi2_logf("D3D8", "OOVM: surfs full (%d)", D3D8_MAX_SURFACES); return D3DERR_OUTOFVIDEOMEMORY; }
            D3D8Surf *sf = &g_surfs[id];
            memset(sf, 0, sizeof(*sf));
            sf->used = 1; sf->refcount = 1;
            sf->guest_obj = alloc_com_obj_id(g_vtbl_surf, id);
            sf->width = a1 ? a1 : 1u; sf->height = a2 ? a2 : 1u;
            sf->format = a3; sf->parent_tex = -1;
            uint32_t sz = 0;
            d3d8_calc_surface_layout(sf->format, sf->width, sf->height, &sf->pitch, &sz);
            sf->guest_data = igi2_heap_alloc(sz);
            if (slot == 27 && sf->guest_data && sz >= 8u && sf->width != 640u) {
                static uint32_t s_sent_n = 0u;
                if (s_sent_n < 12u) {
                    s_sent_n++;
                    WR32(sf->guest_data, 0xCAFEBABEu);
                    WR32(sf->guest_data + (sz / 2u), 0xCAFEBABEu);
                    sf->has_sentinel = 1;
                }
            }
            if (pp) WR32(pp, sf->guest_obj);
            return D3D_OK;
        }
        case 28: { /* CopyRects(pSrcSurf, pSrcRects, cRects, pDstSurf, pDstPts) */
            *out_pop = 24u;
            int32_t sid = find_surf(a1);
            int32_t did = find_surf(a4);
            if (sid >= 0 && g_surfs[sid].parent_tex >= 0 && !g_surfs[sid].guest_data) {
                g_surfs[sid].guest_data = d3d8_tex_ensure_mip(g_surfs[sid].parent_tex, g_surfs[sid].parent_level);
            }
            if (sid >= 0 && did >= 0 && g_surfs[sid].guest_data && g_surfs[did].parent_tex >= 0) {
                D3D8Surf *ss = &g_surfs[sid];
                D3D8Surf *ds = &g_surfs[did];
                int is_full = (a2 == 0u || a3 == 0u);
                if (!is_full && a3 == 1u) {
                    int32_t sx0 = (int32_t)RD32(a2 + 0u), sy0 = (int32_t)RD32(a2 + 4u);
                    int32_t sx1 = (int32_t)RD32(a2 + 8u), sy1 = (int32_t)RD32(a2 + 12u);
                    int32_t dx0 = a5 ? (int32_t)RD32(a5 + 0u) : sx0;
                    int32_t dy0 = a5 ? (int32_t)RD32(a5 + 4u) : sy0;
                    if (sx0 == 0 && sy0 == 0 && dx0 == 0 && dy0 == 0 &&
                        (uint32_t)sx1 >= ds->width && (uint32_t)sy1 >= ds->height) {
                        is_full = 1;
                    }
                }
                if (is_full && ss->format == ds->format && ss->width == ds->width && ss->height == ds->height &&
                    !g_texs[ds->parent_tex].mip_keep[ds->parent_level]) {
                    uint32_t spitch = 0, ssize = 0;
                    d3d8_calc_surface_layout(ss->format, ss->width, ss->height, &spitch, &ssize);
                    static int s_cr_fast_logged = 0;
                    if (!s_cr_fast_logged) {
                        s_cr_fast_logged = 1;
                        igi2_logf("D3D8", "FIRST CopyRects -> tex=%d lv=%u (%ux%u fmt=0x%X direct)",
                                  (int)ds->parent_tex, (unsigned)ds->parent_level,
                                  (unsigned)ds->width, (unsigned)ds->height, (unsigned)ds->format);
                    }
                    d3d8_log_tex_diag("CR_FAST", ds->parent_tex, ds->parent_level, ss->guest_data, spitch, ss->format, RD32(esp), sid);
                    d3d8_upload_texture_from_addr(ds->parent_tex, ds->parent_level, ss->guest_data, spitch);
                    return D3D_OK;
                }
            }
            if (did >= 0 && g_surfs[did].parent_tex >= 0) {
                g_surfs[did].guest_data = d3d8_tex_ensure_mip(g_surfs[did].parent_tex, g_surfs[did].parent_level);
            }
            if (sid >= 0 && did >= 0 && g_surfs[sid].guest_data && g_surfs[did].guest_data) {
                D3D8Surf *ss = &g_surfs[sid];
                D3D8Surf *ds = &g_surfs[did];
                uint32_t spitch = 0, ssize = 0, dpitch = 0, dsize = 0;
                d3d8_calc_surface_layout(ss->format, ss->width, ss->height, &spitch, &ssize);
                d3d8_calc_surface_layout(ds->format, ds->width, ds->height, &dpitch, &dsize);
                int is_dxt = (ss->format == D3DFMT_DXT1 || ss->format == D3DFMT_DXT3 || ss->format == D3DFMT_DXT5);
                if (is_dxt || a2 == 0u || a3 == 0u) {
                    if (is_dxt || (ss->width == ds->width && ss->height == ds->height && spitch == dpitch)) {
                        uint32_t nbytes = (ssize < dsize) ? ssize : dsize;
                        for (uint32_t i = 0; i < nbytes; i++)
                            WR8(ds->guest_data + i, RD8(ss->guest_data + i));
                    } else {
                        uint32_t rows = (ss->height < ds->height) ? ss->height : ds->height;
                        uint32_t rbytes = (spitch < dpitch) ? spitch : dpitch;
                        for (uint32_t y = 0; y < rows; y++) {
                            uint32_t srow = ss->guest_data + y * spitch;
                            uint32_t drow = ds->guest_data + y * dpitch;
                            for (uint32_t x = 0; x < rbytes; x++)
                                WR8(drow + x, RD8(srow + x));
                        }
                    }
                } else {
                    uint32_t bpp = (ss->width > 0u) ? (spitch / ss->width) : 4u;
                    if (bpp == 0u) bpp = 4u;
                    for (uint32_t r = 0; r < a3; r++) {
                        int32_t sx0 = (int32_t)RD32(a2 + r * 16u +  0u);
                        int32_t sy0 = (int32_t)RD32(a2 + r * 16u +  4u);
                        int32_t sx1 = (int32_t)RD32(a2 + r * 16u +  8u);
                        int32_t sy1 = (int32_t)RD32(a2 + r * 16u + 12u);
                        int32_t dx0 = a5 ? (int32_t)RD32(a5 + r * 8u + 0u) : sx0;
                        int32_t dy0 = a5 ? (int32_t)RD32(a5 + r * 8u + 4u) : sy0;
                        if (sx0 < 0) sx0 = 0;
                        if (sy0 < 0) sy0 = 0;
                        if (dx0 < 0) dx0 = 0;
                        if (dy0 < 0) dy0 = 0;
                        int32_t rw = sx1 - sx0;
                        int32_t rh = sy1 - sy0;
                        if (rw <= 0 || rh <= 0) continue;
                        if ((uint32_t)(sx0 + rw) > ss->width)  rw = (int32_t)ss->width  - sx0;
                        if ((uint32_t)(sy0 + rh) > ss->height) rh = (int32_t)ss->height - sy0;
                        if ((uint32_t)(dx0 + rw) > ds->width)  rw = (int32_t)ds->width  - dx0;
                        if ((uint32_t)(dy0 + rh) > ds->height) rh = (int32_t)ds->height - dy0;
                        if (rw <= 0 || rh <= 0) continue;
                        uint32_t rbytes = (uint32_t)rw * bpp;
                        for (int32_t y = 0; y < rh; y++) {
                            uint32_t srow = ss->guest_data + (uint32_t)(sy0 + y) * spitch + (uint32_t)sx0 * bpp;
                            uint32_t drow = ds->guest_data + (uint32_t)(dy0 + y) * dpitch + (uint32_t)dx0 * bpp;
                            for (uint32_t x = 0; x < rbytes; x++)
                                WR8(drow + x, RD8(srow + x));
                        }
                    }
                }
                if (ds->parent_tex >= 0) {
                    static int s_cr_logged = 0;
                    if (!s_cr_logged) {
                        s_cr_logged = 1;
                        igi2_logf("D3D8", "FIRST CopyRects -> tex=%d lv=%u (%ux%u fmt=0x%X)",
                                  (int)ds->parent_tex, (unsigned)ds->parent_level,
                                  (unsigned)ds->width, (unsigned)ds->height, (unsigned)ds->format);
                    }
                    if (!is_dxt && a2 != 0u && a3 != 0u) {
                        g_texs[ds->parent_tex].mip_keep[ds->parent_level] = 1u;
                    }
                    d3d8_log_tex_diag("CR_SLOW", ds->parent_tex, ds->parent_level,
                                      g_texs[ds->parent_tex].guest_mips[ds->parent_level],
                                      g_texs[ds->parent_tex].mip_pitch[ds->parent_level], ss->format, RD32(esp), sid);
                    d3d8_upload_texture_level(ds->parent_tex, ds->parent_level);
                    d3d8_tex_release_mip_staging(ds->parent_tex, ds->parent_level);
                }
            }
            return D3D_OK;
        }
        case 29: { /* UpdateTexture(pSrcTex, pDstTex) */
            *out_pop = 12u;
            int32_t sid = find_tex(a1);
            int32_t did = find_tex(a2);
            if (sid >= 0 && did >= 0) {
                D3D8Tex *st = &g_texs[sid];
                D3D8Tex *dt = &g_texs[did];
                uint32_t lv = (st->levels < dt->levels) ? st->levels : dt->levels;
                for (uint32_t l = 0; l < lv; l++) {
                    if (st->guest_mips[l]) {
                        if (st->format == dt->format && st->width == dt->width && st->height == dt->height) {
                            d3d8_log_tex_diag("UT_FAST", did, l, st->guest_mips[l], st->mip_pitch[l], st->format, RD32(esp), -1);
                            d3d8_upload_texture_from_addr(did, l, st->guest_mips[l], st->mip_pitch[l]);
                        } else {
                            uint32_t dst_va = d3d8_tex_ensure_mip(did, l);
                            if (dst_va) {
                                uint32_t nbytes = (st->mip_size[l] < dt->mip_size[l]) ? st->mip_size[l] : dt->mip_size[l];
                                for (uint32_t i = 0; i < nbytes; i++)
                                    WR8(dst_va + i, RD8(st->guest_mips[l] + i));
                                d3d8_log_tex_diag("UT_SLOW", did, l, dt->guest_mips[l], dt->mip_pitch[l], st->format, RD32(esp), -1);
                                d3d8_upload_texture_level(did, l);
                                d3d8_tex_release_mip_staging(did, l);
                            }
                        }
                    }
                }
                static int s_ut_logged = 0;
                if (!s_ut_logged) {
                    s_ut_logged = 1;
                    igi2_logf("D3D8", "FIRST UpdateTexture -> tex=%d (%ux%u fmt=0x%X lv=%u)",
                              (int)did, (unsigned)dt->width, (unsigned)dt->height,
                              (unsigned)dt->format, (unsigned)lv);
                }
            }
            return D3D_OK;
        }
        case 30: *out_pop = 8u;  return D3D_OK;
        case 31: { /* SetRenderTarget(pRenderTarget, pNewZStencil) */
            *out_pop = 12u;
            if (a1 != 0u) {
                g_offscreen_rt = (a1 != g_backbuf_surf) ? 1 : 0;
                static uint32_t s_rt_logs = 0u;
                if (s_rt_logs < 16u) {
                    s_rt_logs++;
                    igi2_logf("D3D8", "SetRenderTarget #%u rt=0x%X backbuf=0x%X -> offscreen=%d",
                              (unsigned)s_rt_logs, (unsigned)a1, (unsigned)g_backbuf_surf, g_offscreen_rt);
                }
            }
            return D3D_OK;
        }
        case 32: *out_pop = 8u;  if (a1) WR32(a1, g_backbuf_surf); return D3D_OK;
        case 33: *out_pop = 8u;  if (a1) WR32(a1, g_depth_surf);   return D3D_OK;
        case 34: { /* BeginScene */
            static int s_bs_logged = 0;
            *out_pop = 4u;
            if (!s_bs_logged) { s_bs_logged = 1; igi2_logf("D3D8", "FIRST BeginScene"); }
            return D3D_OK;
        }
        case 35: *out_pop = 4u;  return D3D_OK;
        case 36: { /* Clear(count, pRects, flags, color, z, stencil) */
            static int s_clr_logged = 0;
            *out_pop = 28u;
            if (!s_clr_logged) {
                s_clr_logged = 1;
                igi2_logf("D3D8", "FIRST Clear: flags=0x%X color=0x%08X", (unsigned)a3, (unsigned)a4);
            }
            if (!g_offscreen_rt && g_backend.on_clear) g_backend.on_clear(a3, a4, u32_to_f32(a5), a6);
            return D3D_OK;
        }
        case 37: /* SetTransform(state, pMatrix) */
            *out_pop = 12u;
            if (a2) {
                float *dst = NULL;
                if (a1 == D3DTS_WORLD)           dst = g_st.mat_world;
                else if (a1 == D3DTS_VIEW)       dst = g_st.mat_view;
                else if (a1 == D3DTS_PROJECTION) dst = g_st.mat_proj;
                if (dst) {
                    for (int i = 0; i < 16; i++) dst[i] = rd_f32(a2 + (uint32_t)i * 4u);
                    if (a1 != D3DTS_WORLD) g_vp_dirty = 1;
                    g_mvp_dirty = 1;
                }
            }
            return D3D_OK;
        case 38: /* GetTransform(state, pMatrix) */
            *out_pop = 12u;
            if (a2) {
                const float *src = g_st.mat_world;
                if (a1 == D3DTS_VIEW)            src = g_st.mat_view;
                else if (a1 == D3DTS_PROJECTION) src = g_st.mat_proj;
                for (int i = 0; i < 16; i++) wr_f32(a2 + (uint32_t)i * 4u, src[i]);
            }
            return D3D_OK;
        case 39: /* MultiplyTransform */
            *out_pop = 12u;
            if (a2) {
                float m[16], *dst = NULL;
                for (int i = 0; i < 16; i++) m[i] = rd_f32(a2 + (uint32_t)i * 4u);
                if (a1 == D3DTS_WORLD)           dst = g_st.mat_world;
                else if (a1 == D3DTS_VIEW)       dst = g_st.mat_view;
                else if (a1 == D3DTS_PROJECTION) dst = g_st.mat_proj;
                if (dst) { mat4_mul(dst, m, dst); if (a1 != D3DTS_WORLD) g_vp_dirty = 1; g_mvp_dirty = 1; }
            }
            return D3D_OK;
        case 40: /* SetViewport */
            *out_pop = 8u;
            if (a1) {
                g_st.vp_x = RD32(a1 + 0u);  g_st.vp_y = RD32(a1 + 4u);
                g_st.vp_w = RD32(a1 + 8u);  g_st.vp_h = RD32(a1 + 12u);
                g_st.vp_minz = rd_f32(a1 + 16u); g_st.vp_maxz = rd_f32(a1 + 20u);
            }
            return D3D_OK;
        case 41: /* GetViewport */
            *out_pop = 8u;
            if (a1) {
                WR32(a1 + 0u, g_st.vp_x); WR32(a1 + 4u, g_st.vp_y);
                WR32(a1 + 8u, g_st.vp_w); WR32(a1 + 12u, g_st.vp_h);
                wr_f32(a1 + 16u, g_st.vp_minz); wr_f32(a1 + 20u, g_st.vp_maxz);
            }
            return D3D_OK;
        case 42: /* SetMaterial(pMaterial) */
            *out_pop = 8u;
            if (a1) {
                float *dst = (float *)&g_material;
                for (uint32_t i = 0u; i < 17u; i++) dst[i] = rd_f32(a1 + i * 4u);
            }
            return D3D_OK;
        case 43: /* GetMaterial(pMaterial) */
            *out_pop = 8u;
            if (a1) {
                const float *src = (const float *)&g_material;
                for (uint32_t i = 0u; i < 17u; i++) wr_f32(a1 + i * 4u, src[i]);
            }
            return D3D_OK;
        case 44: /* SetLight(index, pLight) */
            *out_pop = 12u;
            if (a1 < D3D8_MAX_LIGHTS && a2) {
                D3D8Light *L = &g_lights[a1];
                L->Type = RD32(a2 + 0u);
                float *dst = &L->Diffuse.r;
                for (uint32_t i = 0u; i < 25u; i++) dst[i] = rd_f32(a2 + 4u + i * 4u);
            }
            return D3D_OK;
        case 45: /* GetLight(index, pLight) */
            *out_pop = 12u;
            if (a1 < D3D8_MAX_LIGHTS && a2) {
                const D3D8Light *L = &g_lights[a1];
                WR32(a2 + 0u, L->Type);
                const float *src = &L->Diffuse.r;
                for (uint32_t i = 0u; i < 25u; i++) wr_f32(a2 + 4u + i * 4u, src[i]);
            }
            return D3D_OK;
        case 46: /* LightEnable(index, bEnable) */
            *out_pop = 12u;
            if (a1 < D3D8_MAX_LIGHTS) g_light_en[a1] = a2 ? 1u : 0u;
            return D3D_OK;
        case 47: /* GetLightEnable(index, pEnable) */
            *out_pop = 12u;
            if (a2) WR32(a2, (a1 < D3D8_MAX_LIGHTS && g_light_en[a1]) ? 1u : 0u);
            return D3D_OK;
        case 48: *out_pop = 12u; return D3D_OK;
        case 49: *out_pop = 12u; return D3D_OK;
        case 50: /* SetRenderState(state, val) */
            *out_pop = 12u;
            if (a1 < D3D8_MAX_RS) {
                if (g_recording_sb >= 0) {
                    g_sblocks[g_recording_sb].rs[a1] = a2;
                    g_sblocks[g_recording_sb].rs_mask[a1] = 1;
                } else {
                    g_st.rs[a1] = a2;
                }
            }
            return D3D_OK;
        case 51: /* GetRenderState */
            *out_pop = 12u;
            if (a1 < D3D8_MAX_RS && a2) WR32(a2, g_st.rs[a1]);
            return D3D_OK;
        case 52: /* BeginStateBlock */
            *out_pop = 4u;
            for (int32_t i = 0; i < D3D8_MAX_STATEBLOCKS; i++) {
                if (!g_sblocks[i].used) {
                    memset(&g_sblocks[i], 0, sizeof(D3D8StateBlock));
                    g_sblocks[i].used = 1;
                    g_recording_sb = i;
                    break;
                }
            }
            return D3D_OK;
        case 53: /* EndStateBlock(pToken) */
            *out_pop = 8u;
            if (a1) WR32(a1, (uint32_t)(g_recording_sb + 1));
            g_recording_sb = -1;
            return D3D_OK;
        case 54: /* ApplyStateBlock(token) */
            *out_pop = 8u;
            if (a1 >= 1u && a1 <= D3D8_MAX_STATEBLOCKS && g_sblocks[a1 - 1u].used) {
                D3D8StateBlock *sb = &g_sblocks[a1 - 1u];
                for (uint32_t i = 0; i < D3D8_MAX_RS; i++)
                    if (sb->rs_mask[i]) g_st.rs[i] = sb->rs[i];
                for (uint32_t s = 0; s < D3D8_MAX_STAGES; s++)
                    for (uint32_t t = 0; t < D3D8_MAX_TSS; t++)
                        if (sb->tss_mask[s][t]) g_st.tss[s][t] = sb->tss[s][t];
            }
            return D3D_OK;
        case 55: /* CaptureStateBlock(token) */
            *out_pop = 8u;
            if (a1 >= 1u && a1 <= D3D8_MAX_STATEBLOCKS && g_sblocks[a1 - 1u].used) {
                D3D8StateBlock *sb = &g_sblocks[a1 - 1u];
                memcpy(sb->rs, g_st.rs, sizeof(sb->rs));
                memcpy(sb->tss, g_st.tss, sizeof(sb->tss));
            }
            return D3D_OK;
        case 56: /* DeleteStateBlock(token) */
            *out_pop = 8u;
            if (a1 >= 1u && a1 <= D3D8_MAX_STATEBLOCKS) g_sblocks[a1 - 1u].used = 0;
            return D3D_OK;
        case 57: /* CreateStateBlock(type, pToken) */
            *out_pop = 12u;
            for (int32_t i = 0; i < D3D8_MAX_STATEBLOCKS; i++) {
                if (!g_sblocks[i].used) {
                    D3D8StateBlock *sb = &g_sblocks[i];
                    sb->used = 1;
                    memcpy(sb->rs, g_st.rs, sizeof(sb->rs));
                    memcpy(sb->tss, g_st.tss, sizeof(sb->tss));
                    memset(sb->rs_mask, 1, sizeof(sb->rs_mask));
                    memset(sb->tss_mask, 1, sizeof(sb->tss_mask));
                    if (a2) WR32(a2, (uint32_t)(i + 1));
                    return D3D_OK;
                }
            }
            return D3DERR_OUTOFVIDEOMEMORY;
        case 58: *out_pop = 8u;  return D3D_OK;
        case 59: *out_pop = 8u;  return D3D_OK;
        case 60: /* GetTexture(stage, ppTex) */
            *out_pop = 12u;
            if (a1 < D3D8_MAX_STAGES && a2) {
                int32_t tid = g_st.bound_tex[a1];
                WR32(a2, (tid >= 0) ? g_texs[tid].guest_obj : 0u);
            }
            return D3D_OK;
        case 61: /* SetTexture(stage, pTex) */
            *out_pop = 12u;
            if (a1 < D3D8_MAX_STAGES) {
                g_st.bound_tex[a1] = a2 ? find_tex(a2) : -1;
            }
            return D3D_OK;
        case 62: /* GetTextureStageState */
            *out_pop = 16u;
            if (a1 < D3D8_MAX_STAGES && a2 < D3D8_MAX_TSS && a3)
                WR32(a3, g_st.tss[a1][a2]);
            return D3D_OK;
        case 63: /* SetTextureStageState */
            *out_pop = 16u;
            if (a1 < D3D8_MAX_STAGES && a2 < D3D8_MAX_TSS) {
                if (g_recording_sb >= 0) {
                    g_sblocks[g_recording_sb].tss[a1][a2] = a3;
                    g_sblocks[g_recording_sb].tss_mask[a1][a2] = 1;
                } else {
                    g_st.tss[a1][a2] = a3;
                }
            }
            return D3D_OK;
        case 64: *out_pop = 8u;  if (a1) WR32(a1, 1u); return D3D_OK;
        case 65: *out_pop = 16u; return D3D_OK;
        case 66: *out_pop = 12u; return D3D_OK;
        case 67: *out_pop = 12u; return D3D_OK;
        case 68: *out_pop = 8u;  return D3D_OK;
        case 69: *out_pop = 8u;  return D3D_OK;
        case 70: { /* DrawPrimitive(primType, startVertex, primCount) */
            *out_pop = 16u;
            if (g_offscreen_rt) { g_st_offrt++; return D3D_OK; }
            g_st_dp++;
            if (g_st.rs[D3DRS_ALPHABLENDENABLE] && g_st.rs[D3DRS_SRCBLEND] == 1u && g_st.rs[D3DRS_DESTBLEND] == 2u && !g_st.rs[D3DRS_ZWRITEENABLE]) return D3D_OK;
            if (g_cur_is_vs) g_st_vs++;
            if (g_stream_vb[1] >= 0) g_st_vb1++;
            if (g_st.rs[152u]) g_st_clip++;
            if (g_st.rs[52u]) g_st_stenc++;
            int32_t vbid = g_stream_vb[0];
            uint32_t nv = d3d8_prim_to_verts(a1, a3);
            if (vbid >= 0 && nv > 0 && g_backend.on_draw) {
                uint32_t stride = g_stream_stride[0];
                uint32_t fvf = g_cur_fvf ? g_cur_fvf : g_vbs[vbid].fvf;
                uint64_t ut0 = d3d8_now_us();
                const D3D8Vert *vptr = NULL;
                if (g_cur_is_vs && g_cur_vs_idx >= 0 && g_cur_vs_idx < (int32_t)D3D8_MAX_VS && g_vs_decls[g_cur_vs_idx].valid && (g_vs_decls[g_cur_vs_idx].num_streams > 1u || g_vs_decls[g_cur_vs_idx].code_len > 1u)) {
                    if (d3d8_unpack_verts_decl(&g_vs_decls[g_cur_vs_idx], a2, nv)) vptr = g_vert_scratch;
                } else {
                    vptr = d3d8_vb_get_verts(vbid, a2, nv, stride, fvf);
                }
                g_d3d8_unp_us += (d3d8_now_us() - ut0);
                if (vptr) {
                    static int s_dp_logged = 0;
                    if (!s_dp_logged) {
                        s_dp_logged = 1;
                        igi2_logf("D3D8", "FIRST DrawPrimitive: type=%u nv=%u stride=%u fvf=0x%X tex0=%d",
                                  (unsigned)a1, (unsigned)nv, (unsigned)stride, (unsigned)fvf, (int)g_st.bound_tex[0]);
                    }
                    if (vptr[0].is_rhw == 0u) update_mvp();
                    vptr = d3d8_apply_ff_lighting(vptr, nv);
                    g_backend.on_draw(a1, vptr, nv, NULL, 0u, &g_st);
                }
            }
            return D3D_OK;
        }
        case 71: { /* DrawIndexedPrimitive(type, minIdx, numVerts, startIdx, primCount) */
            *out_pop = 24u;
            if (g_offscreen_rt) { g_st_offrt++; return D3D_OK; }
            g_st_dip++;
            if (g_st.rs[D3DRS_ALPHABLENDENABLE] && g_st.rs[D3DRS_SRCBLEND] == 1u && g_st.rs[D3DRS_DESTBLEND] == 2u && !g_st.rs[D3DRS_ZWRITEENABLE]) return D3D_OK;
            if (g_cur_is_vs) g_st_vs++;
            if (g_stream_vb[1] >= 0) g_st_vb1++;
            if (g_st.rs[152u]) g_st_clip++;
            if (g_st.rs[52u]) g_st_stenc++;
            int32_t vbid = g_stream_vb[0];
            uint32_t ni = d3d8_prim_to_verts(a1, a5);
            if (vbid >= 0 && g_cur_ib >= 0 && a3 > 0 && ni > 0 && g_backend.on_draw) {
                uint32_t stride = g_stream_stride[0];
                uint32_t fvf = g_cur_fvf ? g_cur_fvf : g_vbs[vbid].fvf;
                uint32_t vbase = g_base_vidx + a2;
                uint64_t ut0 = d3d8_now_us();
                const D3D8Vert *vptr = NULL;
                if (g_cur_is_vs && g_cur_vs_idx >= 0 && g_cur_vs_idx < (int32_t)D3D8_MAX_VS && g_vs_decls[g_cur_vs_idx].valid && (g_vs_decls[g_cur_vs_idx].num_streams > 1u || g_vs_decls[g_cur_vs_idx].code_len > 1u)) {
                    if (d3d8_unpack_verts_decl(&g_vs_decls[g_cur_vs_idx], vbase, a3)) vptr = g_vert_scratch;
                } else {
                    vptr = d3d8_vb_get_verts(vbid, vbase, a3, stride, fvf);
                }
                g_d3d8_unp_us += (d3d8_now_us() - ut0);
                if (vptr) {
                    D3D8IB *ib = &g_ibs[g_cur_ib];
                    const uint16_t *ic = d3d8_ib_get_cache(ib);
                    const uint16_t *draw_idx = NULL;
                    if (ic && (a4 + ni) <= ib->cache_count) {
                        if (a2 == 0u) {
                            draw_idx = ic + a4;
                        } else {
                            if (ni > g_idx_cap) {
                                uint16_t *nb = (uint16_t *)realloc(g_idx_scratch, (size_t)ni * sizeof(uint16_t));
                                if (!nb) return D3D_OK;
                                g_idx_scratch = nb; g_idx_cap = ni;
                            }
                            const uint16_t *src = ic + a4;
                            for (uint32_t i = 0; i < ni; i++) {
                                uint32_t raw = (uint32_t)src[i];
                                uint32_t rel = (raw >= a2) ? (raw - a2) : 0u;
                                g_idx_scratch[i] = (uint16_t)(rel < a3 ? rel : 0u);
                            }
                            draw_idx = g_idx_scratch;
                        }
                    } else {
                        if (ni > g_idx_cap) {
                            uint16_t *nb = (uint16_t *)realloc(g_idx_scratch, (size_t)ni * sizeof(uint16_t));
                            if (!nb) return D3D_OK;
                            g_idx_scratch = nb; g_idx_cap = ni;
                        }
                        int is32 = (ib->format == D3DFMT_INDEX32);
                        uint32_t ib_va = ib->guest_data + a4 * (is32 ? 4u : 2u);
                        uint32_t ib_bytes = ni * (is32 ? 4u : 2u);
                        uint32_t ib_pg = (ib_va >> GUEST_PAGE_SHIFT) & (GUEST_NUM_PAGES - 1u);
                        uint32_t ib_off = ib_va & GUEST_PAGE_MASK;
                        uint8_t *ib_ptr = g_guest_pages[ib_pg];
                        if (ib_ptr && (ib_off + ib_bytes) <= GUEST_PAGE_SIZE) {
                            const uint8_t *ip = ib_ptr + ib_off;
                            if (is32) {
                                for (uint32_t i = 0; i < ni; i++, ip += 4u) {
                                    uint32_t raw = fast_le32(ip);
                                    uint32_t rel = (raw >= a2) ? (raw - a2) : 0u;
                                    g_idx_scratch[i] = (uint16_t)(rel < a3 ? rel : 0u);
                                }
                            } else if (a2 == 0u) {
                                for (uint32_t i = 0; i < ni; i++, ip += 2u) {
                                    uint32_t raw = (uint32_t)fast_le16(ip);
                                    g_idx_scratch[i] = (uint16_t)(raw < a3 ? raw : 0u);
                                }
                            } else {
                                for (uint32_t i = 0; i < ni; i++, ip += 2u) {
                                    uint32_t raw = (uint32_t)fast_le16(ip);
                                    uint32_t rel = (raw >= a2) ? (raw - a2) : 0u;
                                    g_idx_scratch[i] = (uint16_t)(rel < a3 ? rel : 0u);
                                }
                            }
                        } else {
                            for (uint32_t i = 0; i < ni; i++) {
                                uint32_t raw = is32 ? RD32(ib->guest_data + (a4 + i) * 4u)
                                                    : RD16(ib->guest_data + (a4 + i) * 2u);
                                uint32_t rel = (raw >= a2) ? (raw - a2) : 0u;
                                g_idx_scratch[i] = (uint16_t)(rel < a3 ? rel : 0u);
                            }
                        }
                        draw_idx = g_idx_scratch;
                    }
                    {
                        static int s_dip_logged = 0;
                        if (!s_dip_logged) {
                            s_dip_logged = 1;
                            igi2_logf("D3D8", "FIRST DrawIndexedPrimitive: type=%u nv=%u ni=%u fvf=0x%X tex0=%d",
                                      (unsigned)a1, (unsigned)a3, (unsigned)ni, (unsigned)fvf, (int)g_st.bound_tex[0]);
                        }
                    }
                    if (vptr[0].is_rhw == 0u) update_mvp();
                    vptr = d3d8_apply_ff_lighting(vptr, a3);
                    g_backend.on_draw(a1, vptr, a3, draw_idx, ni, &g_st);
                }
            }
            return D3D_OK;
        }
        case 72: { /* DrawPrimitiveUP(primType, primCount, pVerts, stride) */
            *out_pop = 20u;
            if (g_offscreen_rt) { g_st_offrt++; return D3D_OK; }
            g_st_dpup++; if (g_cur_is_vs) g_st_vs++; if (g_st.rs[152u]) g_st_clip++; if (g_st.rs[52u]) g_st_stenc++;
            uint32_t nv = d3d8_prim_to_verts(a1, a2);
            if (a3 && nv > 0 && g_backend.on_draw) {
                if (d3d8_unpack_verts(a3, a4, g_cur_fvf, nv)) {
                    if (g_vert_scratch[0].is_rhw == 0u) update_mvp();
                    const D3D8Vert *lp = d3d8_apply_ff_lighting(g_vert_scratch, nv);
                    g_backend.on_draw(a1, lp, nv, NULL, 0u, &g_st);
                }
            }
            return D3D_OK;
        }
        case 73: { /* DrawIndexedPrimitiveUP(type, minIdx, numVerts, primCount, pIdx, idxFmt, pVerts, stride) */
            *out_pop = 36u;
            if (g_offscreen_rt) { g_st_offrt++; return D3D_OK; }
            g_st_dipup++; if (g_cur_is_vs) g_st_vs++; if (g_st.rs[152u]) g_st_clip++; if (g_st.rs[52u]) g_st_stenc++;
            uint32_t ni = d3d8_prim_to_verts(a1, a4);
            if (a5 && a7 && a3 > 0 && ni > 0 && g_backend.on_draw) {
                if (d3d8_unpack_verts(a7 + a2 * a8, a8, g_cur_fvf, a3)) {
                    if (ni > g_idx_cap) {
                        uint16_t *nb = (uint16_t *)realloc(g_idx_scratch, (size_t)ni * sizeof(uint16_t));
                        if (!nb) return D3D_OK;
                        g_idx_scratch = nb; g_idx_cap = ni;
                    }
                    int is32 = (a6 == D3DFMT_INDEX32);
                    for (uint32_t i = 0; i < ni; i++) {
                        uint32_t raw = is32 ? RD32(a5 + i * 4u) : RD16(a5 + i * 2u);
                        uint32_t rel = (raw >= a2) ? (raw - a2) : 0u;
                        g_idx_scratch[i] = (uint16_t)(rel < a3 ? rel : 0u);
                    }
                    if (g_vert_scratch[0].is_rhw == 0u) update_mvp();
                    const D3D8Vert *lp = d3d8_apply_ff_lighting(g_vert_scratch, a3);
                    g_backend.on_draw(a1, lp, a3, g_idx_scratch, ni, &g_st);
                }
            }
            return D3D_OK;
        }
        case 74: *out_pop = 24u; return D3D_OK;
        case 75: { /* CreateVertexShader(pDecl, pFunc, pHandle, Usage) */
            static uint32_t g_next_vs = 0x00010001u;
            *out_pop = 20u;
            D3D8VSDecl decl;
            memset(&decl, 0, sizeof(decl));
            decl.pfunc = a2;
            uint32_t parsed_fvf = 0u;
            if (a1) {
                uint32_t tex_max = 0u, pos_fvf = 0u;
                uint32_t cur_st = 0u, max_st = 0u;
                uint32_t st_off[4] = {0u, 0u, 0u, 0u};
                for (uint32_t di = 0u; di < 64u; ) {
                    uint32_t tok = RD32(a1 + di * 4u);
                    if (decl.raw_ntok < 12u) decl.raw_toks[decl.raw_ntok++] = tok;
                    if (tok == 0xFFFFFFFFu) break; /* D3DVSD_END */
                    uint32_t ttype = (tok >> 29) & 0x7u;
                    if (ttype == 1u) { /* D3DVSD_TOKEN_STREAM */
                        cur_st = tok & 0xFu;
                        if (cur_st < 4u && cur_st > max_st) max_st = cur_st;
                        di += 1u;
                    } else if (ttype == 2u) { /* D3DVSD_TOKEN_STREAMDATA */
                        if (tok & 0x10000000u) { /* D3DVSD_SKIP */
                            uint32_t skip_dw = (tok >> 16) & 0xFu;
                            if (cur_st < 4u) st_off[cur_st] += skip_dw * 4u;
                        } else { /* D3DVSD_REG */
                            uint32_t reg   = tok & 0x1Fu;
                            uint32_t dtype = (tok >> 16) & 0xFu;
                            uint32_t off   = (cur_st < 4u) ? st_off[cur_st] : 0u;
                            if (reg < 16u) {
                                decl.regs[reg].used = 1u;
                                decl.regs[reg].stream = (uint8_t)cur_st;
                                decl.regs[reg].dtype = (uint8_t)dtype;
                                decl.regs[reg].off = (uint16_t)off;
                            }
                            if (reg == 0u) {
                                pos_fvf = (dtype == 3u) ? D3DFVF_XYZRHW : D3DFVF_XYZ;
                                decl.has_pos = 1u; decl.pos_stream = (uint8_t)cur_st;
                                decl.pos_dtype = (uint8_t)dtype; decl.pos_off = (uint16_t)off;
                            } else if (reg == 3u) {
                                parsed_fvf |= D3DFVF_NORMAL;
                                decl.has_norm = 1u; decl.norm_stream = (uint8_t)cur_st;
                                decl.norm_dtype = (uint8_t)dtype; decl.norm_off = (uint16_t)off;
                            } else if (reg == 4u) {
                                parsed_fvf |= D3DFVF_PSIZE;
                            } else if (reg == 5u) {
                                parsed_fvf |= D3DFVF_DIFFUSE;
                                decl.has_diff = 1u; decl.diff_stream = (uint8_t)cur_st;
                                decl.diff_dtype = (uint8_t)dtype; decl.diff_off = (uint16_t)off;
                            } else if (reg == 6u) {
                                parsed_fvf |= D3DFVF_SPECULAR;
                            } else if (reg == 7u) {
                                if (1u > tex_max) tex_max = 1u;
                                decl.has_uv0 = 1u; decl.uv0_stream = (uint8_t)cur_st;
                                decl.uv0_dtype = (uint8_t)dtype; decl.uv0_off = (uint16_t)off;
                            } else if (reg == 8u) {
                                if (2u > tex_max) tex_max = 2u;
                                decl.has_uv1 = 1u; decl.uv1_stream = (uint8_t)cur_st;
                                decl.uv1_dtype = (uint8_t)dtype; decl.uv1_off = (uint16_t)off;
                            } else if (reg >= 9u && reg <= 14u) {
                                uint32_t tc = (reg - 7u) + 1u;
                                if (tc > tex_max) tex_max = tc;
                            } else if (a2 != 0u) {
                                /* Custom vs.1.1 input reg (e.g. v1/v2/v4): map FLOAT2/SHORT2 -> UV, D3DCOLOR -> DIFFUSE */
                                if (dtype == 4u && !decl.has_diff) {
                                    decl.has_diff = 1u; decl.diff_stream = (uint8_t)cur_st;
                                    decl.diff_dtype = (uint8_t)dtype; decl.diff_off = (uint16_t)off;
                                } else if ((dtype == 1u || dtype == 6u) && !decl.has_uv0) {
                                    decl.has_uv0 = 1u; decl.uv0_stream = (uint8_t)cur_st;
                                    decl.uv0_dtype = (uint8_t)dtype; decl.uv0_off = (uint16_t)off;
                                    if (1u > tex_max) tex_max = 1u;
                                } else if ((dtype == 1u || dtype == 6u) && !decl.has_uv1) {
                                    decl.has_uv1 = 1u; decl.uv1_stream = (uint8_t)cur_st;
                                    decl.uv1_dtype = (uint8_t)dtype; decl.uv1_off = (uint16_t)off;
                                    if (2u > tex_max) tex_max = 2u;
                                }
                            }
                            if (cur_st < 4u) st_off[cur_st] += vsd_dtype_bytes(dtype);
                        }
                        di += 1u;
                    } else if (ttype == 4u) { /* D3DVSD_TOKEN_CONSTMEM */
                        uint32_t cnt = (tok >> 25) & 0xFu;
                        di += 1u + cnt * 4u;
                    } else if (ttype == 5u) { /* D3DVSD_TOKEN_EXT */
                        uint32_t cnt = (tok >> 24) & 0x1Fu;
                        di += 1u + cnt;
                    } else {
                        di += 1u;
                    }
                }
                if (!pos_fvf) pos_fvf = D3DFVF_XYZ;
                parsed_fvf |= pos_fvf | (tex_max << D3DFVF_TEXCOUNT_SHIFT);
                decl.valid = 1u;
                decl.num_streams = (uint8_t)(max_st + 1u);
                decl.fvf = parsed_fvf;
            }
            if (a2 != 0u) {
                uint16_t clen = 0u;
                for (uint32_t ci = 0u; ci < 256u; ci++) {
                    uint32_t w = RD32(a2 + ci * 4u);
                    decl.code[clen++] = w;
                    if (w == 0x0000FFFFu) break;
                }
                decl.code_len = clen;
                vs11_compile_decl(&decl);
            }
            if (!parsed_fvf) parsed_fvf = D3DFVF_XYZ | D3DFVF_NORMAL | D3DFVF_DIFFUSE | 0x0100u;
            uint32_t handle = g_next_vs;
            uint32_t vidx = (handle - 0x00010001u) >> 1;
            if (vidx < D3D8_MAX_VS) g_vs_decls[vidx] = decl;
            if (a3) {
                WR32(a3, handle);
                g_next_vs += 2u; /* bit 0 = 1 marks VS handle vs FVF */
            }
            return D3D_OK;
        }
        case 76: /* SetVertexShader(Handle) */
            *out_pop = 8u;
            g_cur_is_vs = (a1 & 1u) ? 1 : 0;
            if (a1 & 1u) {
                uint32_t vidx = (a1 >= 0x00010001u) ? ((a1 - 0x00010001u) >> 1) : D3D8_MAX_VS;
                if (vidx < D3D8_MAX_VS && g_vs_decls[vidx].valid) {
                    g_cur_vs_idx = (int32_t)vidx;
                    g_cur_fvf = g_vs_decls[vidx].fvf;
                } else {
                    g_cur_vs_idx = -1;
                    g_cur_fvf = D3DFVF_XYZ | D3DFVF_NORMAL | D3DFVF_DIFFUSE | 0x0100u;
                }
            } else {
                g_cur_vs_idx = -1;
                g_cur_fvf = a1;
            }
            return D3D_OK;
        case 77: *out_pop = 8u;  if (a1) WR32(a1, g_cur_fvf); return D3D_OK;
        case 78: *out_pop = 8u;  return D3D_OK;
        case 79: { /* SetVertexShaderConstant(Register, pConstantData, ConstantCount) */
            *out_pop = 16u;
            if (a2 && a3 > 0u) {
                uint32_t cnt = a3;
                if (a1 < 96u) {
                    if (a1 + cnt > 96u) cnt = 96u - a1;
                    uint32_t bytes = cnt * 16u;
                    uint32_t pg = (a2 >> GUEST_PAGE_SHIFT) & (GUEST_NUM_PAGES - 1u);
                    uint32_t off = a2 & GUEST_PAGE_MASK;
                    uint8_t *pp = g_guest_pages[pg];
                    if (pp && (off + bytes) <= GUEST_PAGE_SIZE) {
                        const uint8_t *fp = pp + off;
                        for (uint32_t ci = 0u; ci < cnt; ci++, fp += 16u) {
                            uint32_t reg = a1 + ci;
                            g_vs_const[reg][0] = fast_f32(fp + 0u);
                            g_vs_const[reg][1] = fast_f32(fp + 4u);
                            g_vs_const[reg][2] = fast_f32(fp + 8u);
                            g_vs_const[reg][3] = fast_f32(fp + 12u);
                        }
                    } else {
                        for (uint32_t ci = 0u; ci < cnt; ci++) {
                            uint32_t reg = a1 + ci;
                            uint32_t base = a2 + ci * 16u;
                            g_vs_const[reg][0] = rd_f32(base + 0u);
                            g_vs_const[reg][1] = rd_f32(base + 4u);
                            g_vs_const[reg][2] = rd_f32(base + 8u);
                            g_vs_const[reg][3] = rd_f32(base + 12u);
                        }
                    }
                }
            }
            return D3D_OK;
        }
        case 80: { /* GetVertexShaderConstant(Register, pConstantData, ConstantCount) */
            *out_pop = 16u;
            if (a2 && a3 > 0u) {
                for (uint32_t ci = 0u; ci < a3; ci++) {
                    uint32_t reg = a1 + ci;
                    if (reg < 96u) {
                        uint32_t base = a2 + ci * 16u;
                        uint32_t u0, u1, u2, u3;
                        memcpy(&u0, &g_vs_const[reg][0], 4); memcpy(&u1, &g_vs_const[reg][1], 4);
                        memcpy(&u2, &g_vs_const[reg][2], 4); memcpy(&u3, &g_vs_const[reg][3], 4);
                        WR32(base + 0u, u0); WR32(base + 4u, u1); WR32(base + 8u, u2); WR32(base + 12u, u3);
                    }
                }
            }
            return D3D_OK;
        }
        case 81: *out_pop = 16u; return D3D_OK;
        case 82: *out_pop = 16u; return D3D_OK;
        case 83: /* SetStreamSource(stream, pVB, stride) */
            *out_pop = 16u;
            if (a1 < 4u) {
                g_stream_vb[a1] = a2 ? find_vb(a2) : -1;
                g_stream_stride[a1] = a3;
            }
            return D3D_OK;
        case 84: /* GetStreamSource */
            *out_pop = 16u;
            if (a1 < 4u) {
                if (a2) WR32(a2, (g_stream_vb[a1] >= 0) ? g_vbs[g_stream_vb[a1]].guest_obj : 0u);
                if (a3) WR32(a3, g_stream_stride[a1]);
            }
            return D3D_OK;
        case 85: /* SetIndices(pIB, baseVertexIndex) */
            *out_pop = 12u;
            g_cur_ib = a1 ? find_ib(a1) : -1;
            g_base_vidx = a2;
            return D3D_OK;
        case 86: /* GetIndices */
            *out_pop = 12u;
            if (a1) WR32(a1, (g_cur_ib >= 0) ? g_ibs[g_cur_ib].guest_obj : 0u);
            if (a2) WR32(a2, g_base_vidx);
            return D3D_OK;
        case 87: { /* CreatePixelShader(pFunc, pHandle) */
            static uint32_t g_next_ps = 0x00020001u;
            *out_pop = 12u;
            if (a2) {
                WR32(a2, g_next_ps);
                g_next_ps += 2u;
            }
            return D3D_OK;
        }
        default:
            *out_pop = (slot == 88 || slot == 89 || slot == 90 || slot == 96) ? 8u : 16u;
            return D3D_OK;
    }
}

static uint32_t dispatch_vb(uint32_t slot, uint32_t esp, uint32_t *out_pop) {
    uint32_t obj = RD32(esp + 4u);
    int32_t  id  = find_vb(obj);
    uint32_t a1  = RD32(esp + 8u), a3 = RD32(esp + 16u);
    switch (slot) {
        case 0:  *out_pop = 12u; if (RD32(esp+12u)) WR32(RD32(esp+12u), obj); return D3D_OK;
        case 1:  *out_pop = 4u;  return (id >= 0) ? (uint32_t)(++g_vbs[id].refcount) : 1u;
        case 2:  *out_pop = 4u;
            if (id >= 0 && --g_vbs[id].refcount <= 0) {
                d3d8_vb_free_cache(&g_vbs[id]);
                if (g_vbs[id].guest_data) { igi2_heap_free(g_vbs[id].guest_data); g_vbs[id].guest_data = 0u; }
                if (g_vbs[id].guest_obj)  { igi2_heap_free(g_vbs[id].guest_obj);  g_vbs[id].guest_obj  = 0u; }
                g_vbs[id].used = 0;
                return 0u;
            }
            return 1u;
        case 3:  *out_pop = 8u;  if (a1) WR32(a1, g_device_obj); return D3D_OK;
        case 10: *out_pop = 4u;  return 6u;
        case 11: /* Lock(offset, size, ppbData, flags) */
            *out_pop = 20u;
            if (id < 0 || !a3) return D3DERR_INVALIDCALL;
            {
                uint32_t lflags = RD32(esp + 20u);
                if (!(lflags & 0x10u)) { /* not D3DLOCK_READONLY */
                    g_vbs[id].vb_dirty = 1u;
                    g_vbs[id].vb_locks++;
                    g_vbs[id].vb_last_lock_frame = g_d3d8_frame_num;
                    if (g_vbs[id].cache_verts) {
                        d3d8_vb_free_cache(&g_vbs[id]);
                    }
                }
            }
            WR32(a3, g_vbs[id].guest_data + a1);
            return D3D_OK;
        case 12: *out_pop = 4u;  return D3D_OK;
        case 13: /* GetDesc */
            *out_pop = 8u;
            if (id >= 0 && a1) {
                WR32(a1 +  0u, D3DFMT_UNKNOWN);
                WR32(a1 +  4u, 6u);
                WR32(a1 +  8u, g_vbs[id].usage);
                WR32(a1 + 12u, 0u);
                WR32(a1 + 16u, g_vbs[id].length);
                WR32(a1 + 20u, g_vbs[id].fvf);
            }
            return D3D_OK;
        default:
            *out_pop = (slot == 4) ? 20u : (slot == 5 ? 16u : (slot == 6 || slot == 7 ? 8u : 4u));
            return D3D_OK;
    }
}

static uint32_t dispatch_ib(uint32_t slot, uint32_t esp, uint32_t *out_pop) {
    uint32_t obj = RD32(esp + 4u);
    int32_t  id  = find_ib(obj);
    uint32_t a1  = RD32(esp + 8u), a3 = RD32(esp + 16u);
    switch (slot) {
        case 0:  *out_pop = 12u; if (RD32(esp+12u)) WR32(RD32(esp+12u), obj); return D3D_OK;
        case 1:  *out_pop = 4u;  return (id >= 0) ? (uint32_t)(++g_ibs[id].refcount) : 1u;
        case 2:  *out_pop = 4u;
            if (id >= 0 && --g_ibs[id].refcount <= 0) {
                d3d8_ib_free_cache(&g_ibs[id]);
                if (g_ibs[id].guest_data) { igi2_heap_free(g_ibs[id].guest_data); g_ibs[id].guest_data = 0u; }
                if (g_ibs[id].guest_obj)  { igi2_heap_free(g_ibs[id].guest_obj);  g_ibs[id].guest_obj  = 0u; }
                g_ibs[id].used = 0;
                return 0u;
            }
            return 1u;
        case 3:  *out_pop = 8u;  if (a1) WR32(a1, g_device_obj); return D3D_OK;
        case 10: *out_pop = 4u;  return 7u;
        case 11: /* Lock */
            *out_pop = 20u;
            if (id < 0 || !a3) return D3DERR_INVALIDCALL;
            {
                uint32_t lflags = RD32(esp + 20u);
                if (!(lflags & 0x10u)) { /* not D3DLOCK_READONLY */
                    g_ibs[id].ib_dirty = 1u;
                    g_ibs[id].ib_locks++;
                    if (g_ibs[id].ib_locks > 16u) {
                        g_ibs[id].ib_dynamic = 1u;
                        d3d8_ib_free_cache(&g_ibs[id]);
                    }
                }
            }
            WR32(a3, g_ibs[id].guest_data + a1);
            return D3D_OK;
        case 12: *out_pop = 4u;  return D3D_OK;
        case 13: /* GetDesc */
            *out_pop = 8u;
            if (id >= 0 && a1) {
                WR32(a1 +  0u, g_ibs[id].format);
                WR32(a1 +  4u, 7u);
                WR32(a1 +  8u, g_ibs[id].usage);
                WR32(a1 + 12u, 0u);
                WR32(a1 + 16u, g_ibs[id].length);
            }
            return D3D_OK;
        default:
            *out_pop = (slot == 4) ? 20u : (slot == 5 ? 16u : (slot == 6 || slot == 7 ? 8u : 4u));
            return D3D_OK;
    }
}

static uint32_t dispatch_tex(uint32_t slot, uint32_t esp, uint32_t *out_pop) {
    uint32_t obj = RD32(esp + 4u);
    int32_t  id  = find_tex(obj);
    uint32_t a1  = RD32(esp + 8u), a2 = RD32(esp + 12u);
    switch (slot) {
        case 0:  *out_pop = 12u; if (a2) WR32(a2, obj); return D3D_OK;
        case 1:  *out_pop = 4u;  return (id >= 0) ? (uint32_t)(++g_texs[id].refcount) : 1u;
        case 2:  *out_pop = 4u;
            if (id >= 0 && --g_texs[id].refcount <= 0) {
                if (g_backend.on_tex_destroy) g_backend.on_tex_destroy(id);
                for (uint32_t l = 0; l < g_texs[id].levels && l < 12u; l++) {
                    if (g_texs[id].guest_mips[l]) {
                        igi2_heap_free(g_texs[id].guest_mips[l]);
                        g_texs[id].guest_mips[l] = 0u;
                    }
                    if (g_texs[id].surf_guest[l]) {
                        int32_t sid = find_surf(g_texs[id].surf_guest[l]);
                        if (sid >= 2) {
                            if (g_surfs[sid].guest_obj) igi2_heap_free(g_surfs[sid].guest_obj);
                            g_surfs[sid].used = 0;
                        }
                        g_texs[id].surf_guest[l] = 0u;
                    }
                }
                if (g_texs[id].guest_obj) { igi2_heap_free(g_texs[id].guest_obj); g_texs[id].guest_obj = 0u; }
                g_texs[id].used = 0;
                return 0u;
            }
            return 1u;
        case 3:  *out_pop = 8u;  if (a1) WR32(a1, g_device_obj); return D3D_OK;
        case 10: *out_pop = 4u;  return 3u;
        case 11: *out_pop = 8u;  return 0u;
        case 12: *out_pop = 4u;  return 0u;
        case 13: *out_pop = 4u;  return (id >= 0) ? g_texs[id].levels : 1u;
        case 14: /* GetLevelDesc(level, pDesc) */
            *out_pop = 12u;
            if (id >= 0 && a1 < g_texs[id].levels && a2) {
                uint32_t w = g_texs[id].width >> a1;  if (!w) w = 1;
                uint32_t h = g_texs[id].height >> a1; if (!h) h = 1;
                WR32(a2 +  0u, g_texs[id].format);
                WR32(a2 +  4u, 1u);
                WR32(a2 +  8u, g_texs[id].usage);
                WR32(a2 + 12u, g_texs[id].pool);
                WR32(a2 + 16u, g_texs[id].mip_size[a1]);
                WR32(a2 + 20u, 0u);
                WR32(a2 + 24u, w);
                WR32(a2 + 28u, h);
            }
            return D3D_OK;
        case 15: /* GetSurfaceLevel(level, ppSurf) */
            *out_pop = 12u;
            if (id < 0 || a1 >= g_texs[id].levels || !a2) return D3DERR_INVALIDCALL;
            if (!g_texs[id].surf_guest[a1]) {
                for (int32_t i = 2; i < D3D8_MAX_SURFACES; i++) {
                    if (!g_surfs[i].used) {
                        D3D8Surf *sf = &g_surfs[i];
                        sf->used = 1; sf->refcount = 1;
                        sf->guest_obj = alloc_com_obj(g_vtbl_surf);
                        sf->width  = g_texs[id].width >> a1;  if (!sf->width) sf->width = 1;
                        sf->height = g_texs[id].height >> a1; if (!sf->height) sf->height = 1;
                        sf->format = g_texs[id].format;
                        sf->parent_tex = id; sf->parent_level = a1;
                        sf->guest_data = g_texs[id].guest_mips[a1];
                        sf->pitch = g_texs[id].mip_pitch[a1];
                        g_texs[id].surf_guest[a1] = sf->guest_obj;
                        break;
                    }
                }
            } else {
                int32_t esid = find_surf(g_texs[id].surf_guest[a1]);
                if (esid >= 0) g_surfs[esid].refcount++;
            }
            WR32(a2, g_texs[id].surf_guest[a1]);
            return D3D_OK;
        case 16: { /* LockRect(level, pLockedRect, pRect, flags) */
            *out_pop = 20u;
            if (id < 0 || a1 >= g_texs[id].levels || !a2) return D3DERR_INVALIDCALL;
            uint32_t pRect = RD32(esp + 16u);
            if (pRect != 0u) g_texs[id].mip_keep[a1] = 1u;
            uint32_t va = d3d8_tex_ensure_mip(id, a1);
            uint32_t off = d3d8_rect_byte_offset(g_texs[id].format, g_texs[id].mip_pitch[a1], pRect);
            WR32(a2 + 0u, g_texs[id].mip_pitch[a1]);
            WR32(a2 + 4u, va ? (va + off) : 0u);
            return D3D_OK;
        }
        case 17: /* UnlockRect(level) */
            *out_pop = 8u;
            if (id >= 0 && a1 < g_texs[id].levels) {
                d3d8_log_tex_diag("TEX_UL", id, a1, g_texs[id].guest_mips[a1], g_texs[id].mip_pitch[a1], g_texs[id].format, RD32(esp), -1);
                d3d8_upload_texture_level(id, a1);
                d3d8_tex_release_mip_staging(id, a1);
            }
            return D3D_OK;
        case 18: *out_pop = 8u; return D3D_OK;
        default:
            *out_pop = (slot == 4) ? 20u : (slot == 5 ? 16u : (slot == 6 || slot == 7 ? 8u : 4u));
            return D3D_OK;
    }
}

static uint32_t dispatch_surf(uint32_t slot, uint32_t esp, uint32_t *out_pop) {
    uint32_t obj = RD32(esp + 4u);
    int32_t  id  = find_surf(obj);
    uint32_t a1  = RD32(esp + 8u);
    switch (slot) {
        case 0: *out_pop = 12u; if (RD32(esp+12u)) WR32(RD32(esp+12u), obj); return D3D_OK;
        case 1: *out_pop = 4u;  return (id >= 0) ? (uint32_t)(++g_surfs[id].refcount) : 1u;
        case 2: *out_pop = 4u;
            if (id >= 2 && --g_surfs[id].refcount <= 0) {
                if (g_surfs[id].parent_tex < 0) {
                    if (g_surfs[id].guest_data) {
                        igi2_heap_free(g_surfs[id].guest_data);
                        g_surfs[id].guest_data = 0u;
                    }
                } else {
                    int32_t pt = g_surfs[id].parent_tex;
                    uint32_t pl = g_surfs[id].parent_level;
                    if (pt >= 0 && pt < D3D8_MAX_TEXTURES && pl < 12u && g_texs[pt].surf_guest[pl] == g_surfs[id].guest_obj) {
                        g_texs[pt].surf_guest[pl] = 0u;
                    }
                }
                if (g_surfs[id].guest_obj) {
                    igi2_heap_free(g_surfs[id].guest_obj);
                    g_surfs[id].guest_obj = 0u;
                }
                g_surfs[id].used = 0;
                return 0u;
            }
            return (id >= 0 && g_surfs[id].refcount > 0) ? (uint32_t)g_surfs[id].refcount : 1u;
        case 3: *out_pop = 8u;  if (a1) WR32(a1, g_device_obj); return D3D_OK;
        case 7: { /* GetContainer(riid, ppContainer) */
            *out_pop = 12u;
            uint32_t pp = RD32(esp + 12u);
            if (id >= 0 && g_surfs[id].parent_tex >= 0 && pp) {
                int32_t pt = g_surfs[id].parent_tex;
                g_texs[pt].refcount++;
                WR32(pp, g_texs[pt].guest_obj);
                return D3D_OK;
            }
            if (pp) WR32(pp, 0u);
            return 0x80004002u; /* E_NOINTERFACE */
        }
        case 8: /* GetDesc */
            *out_pop = 8u;
            if (id >= 0 && a1) {
                WR32(a1 +  0u, g_surfs[id].format);
                WR32(a1 +  4u, 1u);
                WR32(a1 +  8u, 0u);
                WR32(a1 + 12u, 0u);
                WR32(a1 + 16u, g_surfs[id].pitch * g_surfs[id].height);
                WR32(a1 + 20u, 0u);
                WR32(a1 + 24u, g_surfs[id].width);
                WR32(a1 + 28u, g_surfs[id].height);
            }
            return D3D_OK;
        case 9: { /* LockRect(pLockedRect, pRect, flags) */
            *out_pop = 16u;
            if (id < 0 || !a1) return D3DERR_INVALIDCALL;
            uint32_t pRect = RD32(esp + 12u);
            g_surfs[id].lr_ret   = RD32(esp);
            g_surfs[id].lr_rect  = pRect;
            g_surfs[id].lr_flags = RD32(esp + 16u);
            if (g_surfs[id].parent_tex >= 0) {
                if (pRect != 0u) g_texs[g_surfs[id].parent_tex].mip_keep[g_surfs[id].parent_level] = 1u;
                g_surfs[id].guest_data = d3d8_tex_ensure_mip(g_surfs[id].parent_tex, g_surfs[id].parent_level);
            }
            uint32_t va = g_surfs[id].guest_data;
            uint32_t off = d3d8_rect_byte_offset(g_surfs[id].format, g_surfs[id].pitch, pRect);
            WR32(a1 + 0u, g_surfs[id].pitch);
            WR32(a1 + 4u, va ? (va + off) : 0u);
            return D3D_OK;
        }
        case 10: /* UnlockRect */
            *out_pop = 4u;
            if (id >= 0 && g_surfs[id].parent_tex >= 0) {
                int32_t pt = g_surfs[id].parent_tex;
                uint32_t pl = g_surfs[id].parent_level;
                d3d8_log_tex_diag("SURF_UL", pt, pl, g_texs[pt].guest_mips[pl], g_texs[pt].mip_pitch[pl], g_texs[pt].format, RD32(esp), id);
                d3d8_upload_texture_level(pt, pl);
                d3d8_tex_release_mip_staging(pt, pl);
            }
            return D3D_OK;
        default:
            *out_pop = (slot == 4) ? 20u : (slot == 5 ? 16u : (slot == 7 ? 12u : 8u));
            return D3D_OK;
    }
}

/* ---- Master D3D8 COM Thunk Dispatcher (called from recomp_rt.c) ---- */
int d3d8_com_dispatch(uint32_t thunk_va, uint32_t *io_esp, uint32_t *out_eax) {
    if (thunk_va < D3D8_THUNK_BASE || thunk_va > D3D8_THUNK_END) return 0;
    uint32_t iface = (thunk_va >> 12) & 0xFu;
    uint32_t slot  = (thunk_va >> 2)  & 0xFFu;
    uint32_t pop   = 4u;
    uint32_t ret   = D3D_OK;

    switch (iface) {
        case D3D8_IFACE_D3D:    ret = dispatch_d3d(slot, (*io_esp), &pop);    break;
        case D3D8_IFACE_DEVICE: ret = dispatch_device(slot, (*io_esp), &pop); break;
        case D3D8_IFACE_VB:     ret = dispatch_vb(slot, (*io_esp), &pop);     break;
        case D3D8_IFACE_IB:     ret = dispatch_ib(slot, (*io_esp), &pop);     break;
        case D3D8_IFACE_TEX:    ret = dispatch_tex(slot, (*io_esp), &pop);    break;
        case D3D8_IFACE_SURF:   ret = dispatch_surf(slot, (*io_esp), &pop);   break;
        default: return 0;
    }
    if (out_eax) *out_eax = ret;
    (*io_esp) += 4u + pop; /* stdcall: pop return address + args */
    return 1;
}