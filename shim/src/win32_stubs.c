/*
 * shim/src/win32_stubs.c - Win32 API Shim for I.G.I.-2: Covert Strike (PS3)
 *
 * Includes Day-1 PS3 Case-Insensitive File Resolver:
 *   - Converts '\' -> '/', strips drive letters / ".\" / "LOCAL:" / "COMMON:"
 *   - Searches both /dev_hdd0/game/IGI200000/USRDIR/pc/ and USRDIR/
 *   - Walks directories with opendir() + case-insensitive match (fixes English/english, .qvm, .lod)
 *   - Full FindFirstFileA / FindNextFileA wildcard matching (languages, *.qvm, *.res)
 *   - Exact PS3 wall-clock QPC/QPF/timeGetTime/GetTickCount (no Jones slow-mo)
 *   - MSVC 6.0 CRT, TLS, Registry, GDI32, OLE32, Winsock, Version & WinInet stubs
 *   - Logs missing files to /dev_hdd0/game/IGI200000/USRDIR/igi2_boot.log
 */

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <ctype.h>
#include <dirent.h>
#include <sys/stat.h>

extern uint8_t  igi2_rd8(uint32_t addr);
extern uint16_t igi2_rd16(uint32_t addr);
extern uint32_t igi2_rd32(uint32_t addr);
extern void     igi2_wr8(uint32_t addr, uint8_t val);
extern void     igi2_wr16(uint32_t addr, uint16_t val);
extern void     igi2_wr32(uint32_t addr, uint32_t val);
extern uint32_t guest_virt_alloc(uint32_t size);
extern void     guest_virt_free(uint32_t addr);

extern uint32_t d3d8_Direct3DCreate8(uint32_t sdk_ver);
extern uint32_t dinput8_DirectInput8Create(uint32_t hinst, uint32_t ver, uint32_t riid, uint32_t ppv, uint32_t unk);
extern uint64_t ps3_get_qpf(void);
extern uint64_t ps3_get_qpc(void);
extern uint32_t ps3_get_ticks_ms(void);
extern void     ps3_poll_input(void);

#define RD8(a)    igi2_rd8((uint32_t)(a))
#define RD16(a)   igi2_rd16((uint32_t)(a))
#define RD32(a)   igi2_rd32((uint32_t)(a))
#define WR8(a,v)  igi2_wr8((uint32_t)(a), (uint8_t)(v))
#define WR16(a,v) igi2_wr16((uint32_t)(a), (uint16_t)(v))
#define WR32(a,v) igi2_wr32((uint32_t)(a), (uint32_t)(v))

#define USRDIR_BASE "/dev_hdd0/game/IGI200000/USRDIR"
#define USRDIR_PC   "/dev_hdd0/game/IGI200000/USRDIR/pc"
#define BOOT_LOG    "/dev_hdd0/game/IGI200000/USRDIR/igi2_boot.log"

static uint32_t g_last_err = 0;

/* ---- MSVC6 CRT, TLS, Env & Registry State ---- */
#define MAX_TLS_SLOTS 64
static uint32_t g_tls_vals[MAX_TLS_SLOTS];
static uint8_t  g_tls_used[MAX_TLS_SLOTS];
static uint32_t g_env_va = 0;
static uint32_t g_std_handles[3] = { 0x100u, 0x101u, 0x102u };

/* ---- Guest String Helpers ---- */
static void rd_cstr(uint32_t addr, char *out, size_t max_len) {
    if (!addr || max_len == 0) { if (max_len) out[0] = 0; return; }
    size_t i = 0;
    while (i + 1 < max_len) {
        uint8_t c = RD8(addr + (uint32_t)i);
        out[i] = (char)c;
        if (!c) return;
        i++;
    }
    out[max_len - 1] = 0;
}

static void wr_cstr(uint32_t addr, const char *s, size_t max_len) {
    if (!addr || max_len == 0) return;
    size_t i = 0;
    while (i + 1 < max_len && s[i]) {
        WR8(addr + (uint32_t)i, (uint8_t)s[i]);
        i++;
    }
    WR8(addr + (uint32_t)i, 0);
}

static void wr_u64(uint32_t addr, uint64_t v) {
    WR32(addr,      (uint32_t)(v & 0xFFFFFFFFu));
    WR32(addr + 4u, (uint32_t)(v >> 32));
}

static int ci_cmp(const char *a, const char *b) {
    while (*a && *b) {
        int ca = tolower((unsigned char)*a);
        int cb = tolower((unsigned char)*b);
        if (ca != cb) return ca - cb;
        a++; b++;
    }
    return tolower((unsigned char)*a) - tolower((unsigned char)*b);
}

static int ci_ncmp(const char *a, const char *b, size_t n) {
    for (size_t i = 0; i < n; i++) {
        int ca = tolower((unsigned char)a[i]);
        int cb = tolower((unsigned char)b[i]);
        if (ca != cb || !ca) return ca - cb;
    }
    return 0;
}

static int ci_wildmatch(const char *pat, const char *str) {
    while (*pat) {
        if (*pat == '*') {
            while (*pat == '*') pat++;
            if (!*pat) return 1;
            while (*str) {
                if (ci_wildmatch(pat, str)) return 1;
                str++;
            }
            return 0;
        } else if (*pat == '?') {
            if (!*str) return 0;
            pat++; str++;
        } else {
            if (tolower((unsigned char)*pat) != tolower((unsigned char)*str)) return 0;
            pat++; str++;
        }
    }
    return *str == 0;
}

static void boot_log(const char *msg, const char *arg) {
    FILE *f = fopen(BOOT_LOG, "a");
    if (f) {
        fprintf(f, "[IGI2] %s %s\n", msg, arg ? arg : "");
        fclose(f);
    }
}

/* ---- Case-Insensitive Path Resolver ---- */
static void normalize_win_rel(const char *win_path, char *out_rel, size_t max_len) {
    char tmp[512];
    size_t n = 0;
    for (size_t i = 0; win_path[i] && n + 1 < sizeof(tmp); i++) {
        tmp[n++] = (win_path[i] == '\\') ? '/' : win_path[i];
    }
    tmp[n] = 0;

    const char *p = tmp;
    if (ci_ncmp(p, "LOCAL:", 6) == 0)       p += 6;
    else if (ci_ncmp(p, "COMMON:", 7) == 0) p += 7;
    else if (p[0] && p[1] == ':')           p += 2;
    while (*p == '/' || (p[0] == '.' && p[1] == '/')) {
        if (*p == '/') p++;
        else p += 2;
    }
    if (ci_ncmp(p, "igi2/", 5) == 0) p += 5;
    if (ci_ncmp(p, "pc/", 3) == 0)   p += 3;

    snprintf(out_rel, max_len, "%s", p);
}

static int resolve_ci_under(const char *root, const char *rel, char *out_abs, size_t max_len, int for_write) {
    char cur[512];
    snprintf(cur, sizeof(cur), "%s", root);
    if (!rel[0]) {
        snprintf(out_abs, max_len, "%s", cur);
        return 1;
    }

    char copy[512];
    snprintf(copy, sizeof(copy), "%s", rel);
    char *tok = copy;
    while (*tok) {
        while (*tok == '/') tok++;
        if (!*tok) break;
        char *slash = strchr(tok, '/');
        if (slash) *slash = 0;
        int is_last = (slash == NULL);

        /* Fast exact check first */
        char exact[1024];
        snprintf(exact, sizeof(exact), "%s/%s", cur, tok);
        struct stat st;
        if (stat(exact, &st) == 0) {
            snprintf(cur, sizeof(cur), "%.*s", (int)(sizeof(cur) - 1), exact);
        } else {
            /* Case-insensitive scan via opendir */
            DIR *d = opendir(cur);
            int found = 0;
            if (d) {
                struct dirent *de;
                while ((de = readdir(d)) != NULL) {
                    if (ci_cmp(de->d_name, tok) == 0) {
                        snprintf(exact, sizeof(exact), "%s/%s", cur, de->d_name);
                        snprintf(cur, sizeof(cur), "%.*s", (int)(sizeof(cur) - 1), exact);
                        found = 1;
                        break;
                    }
                }
                closedir(d);
            }
            if (!found) {
                if (for_write && is_last) {
                    snprintf(out_abs, max_len, "%s/%s", cur, tok);
                    return 1;
                }
                return 0;
            }
        }
        if (!slash) break;
        tok = slash + 1;
    }
    snprintf(out_abs, max_len, "%s", cur);
    return 1;
}

static int resolve_ps3_path(const char *win_path, char *out_abs, size_t max_len, int for_write) {
    char rel[512];
    normalize_win_rel(win_path, rel, sizeof(rel));
    if (resolve_ci_under(USRDIR_PC, rel, out_abs, max_len, for_write)) return 1;
    if (resolve_ci_under(USRDIR_BASE, rel, out_abs, max_len, for_write)) return 1;
    snprintf(out_abs, max_len, "%s/%s", USRDIR_PC, rel);
    return 0;
}

/* ---- File Handle Table ---- */
#define MAX_FILES 128
#define MAX_FINDS 32
#define FILE_HANDLE_BASE 0x1000u
#define FIND_HANDLE_BASE 0x2000u

static FILE *g_files[MAX_FILES];

typedef struct {
    int  used;
    DIR *dir;
    char dir_path[512];
    char pat[128];
} FindSlot;

static FindSlot g_finds[MAX_FINDS];

static uint32_t win32_create_file(uint32_t lpFileName, uint32_t dwAccess, uint32_t dwCreate) {
    char wname[512], ps3_path[512];
    rd_cstr(lpFileName, wname, sizeof(wname));
    int want_write = (dwAccess & 0x40000000u) != 0u || dwCreate == 2u || dwCreate == 4u;
    int exists = resolve_ps3_path(wname, ps3_path, sizeof(ps3_path), want_write);

    const char *mode = "rb";
    if (want_write) {
        mode = (dwCreate == 2u || !exists) ? "wb+" : "rb+";
    }
    FILE *fp = fopen(ps3_path, mode);
    if (!fp) {
        g_last_err = 2u; /* ERROR_FILE_NOT_FOUND */
        boot_log("MISS:", wname);
        return 0xFFFFFFFFu;
    }
    for (int i = 0; i < MAX_FILES; i++) {
        if (!g_files[i]) {
            g_files[i] = fp;
            g_last_err = 0u;
            return FILE_HANDLE_BASE + (uint32_t)i;
        }
    }
    fclose(fp);
    return 0xFFFFFFFFu;
}

static void fill_find_data(uint32_t lpFindData, const char *name, const char *full_dir) {
    char full[512];
    snprintf(full, sizeof(full), "%s/%s", full_dir, name);
    struct stat st;
    uint32_t attrs = 0x80u; /* FILE_ATTRIBUTE_NORMAL */
    uint32_t sz = 0u;
    if (stat(full, &st) == 0) {
        if (S_ISDIR(st.st_mode)) attrs = 0x10u; /* FILE_ATTRIBUTE_DIRECTORY */
        else sz = (uint32_t)st.st_size;
    }
    for (uint32_t i = 0; i < 320u; i++) WR8(lpFindData + i, 0);
    WR32(lpFindData +  0u, attrs);
    WR32(lpFindData + 32u, sz);
    wr_cstr(lpFindData + 44u, name, 260u);
}

static uint32_t win32_find_first(uint32_t lpPattern, uint32_t lpFindData) {
    char wpat[512], rel[512], dir_abs[512];
    rd_cstr(lpPattern, wpat, sizeof(wpat));
    normalize_win_rel(wpat, rel, sizeof(rel));

    char *slash = strrchr(rel, '/');
    const char *pat = slash ? (slash + 1) : rel;
    char rel_dir[512];
    if (slash) {
        size_t dl = (size_t)(slash - rel);
        if (dl >= sizeof(rel_dir)) dl = sizeof(rel_dir) - 1;
        memcpy(rel_dir, rel, dl);
        rel_dir[dl] = 0;
    } else {
        rel_dir[0] = 0;
    }

    if (!resolve_ci_under(USRDIR_PC, rel_dir, dir_abs, sizeof(dir_abs), 0) &&
        !resolve_ci_under(USRDIR_BASE, rel_dir, dir_abs, sizeof(dir_abs), 0)) {
        g_last_err = 2u;
        return 0xFFFFFFFFu;
    }

    DIR *d = opendir(dir_abs);
    if (!d) { g_last_err = 2u; return 0xFFFFFFFFu; }

    struct dirent *de;
    while ((de = readdir(d)) != NULL) {
        if (strcmp(de->d_name, ".") == 0 || strcmp(de->d_name, "..") == 0) continue;
        if (ci_wildmatch(pat, de->d_name)) {
            for (int i = 0; i < MAX_FINDS; i++) {
                if (!g_finds[i].used) {
                    g_finds[i].used = 1;
                    g_finds[i].dir = d;
                    snprintf(g_finds[i].dir_path, sizeof(g_finds[i].dir_path), "%s", dir_abs);
                    snprintf(g_finds[i].pat, sizeof(g_finds[i].pat), "%.*s", (int)(sizeof(g_finds[i].pat) - 1), pat);
                    fill_find_data(lpFindData, de->d_name, dir_abs);
                    return FIND_HANDLE_BASE + (uint32_t)i;
                }
            }
            break;
        }
    }
    closedir(d);
    g_last_err = 18u; /* ERROR_NO_MORE_FILES */
    return 0xFFFFFFFFu;
}

static uint32_t win32_find_next(uint32_t hFind, uint32_t lpFindData) {
    if (hFind < FIND_HANDLE_BASE) return 0u;
    uint32_t idx = hFind - FIND_HANDLE_BASE;
    if (idx >= MAX_FINDS || !g_finds[idx].used) return 0u;
    struct dirent *de;
    while ((de = readdir(g_finds[idx].dir)) != NULL) {
        if (strcmp(de->d_name, ".") == 0 || strcmp(de->d_name, "..") == 0) continue;
        if (ci_wildmatch(g_finds[idx].pat, de->d_name)) {
            fill_find_data(lpFindData, de->d_name, g_finds[idx].dir_path);
            return 1u;
        }
    }
    g_last_err = 18u;
    return 0u;
}

/* ---- Dynamic Library Hooks (d3d8.dll / dinput8.dll) ---- */
static uint32_t g_cmdline_va = 0;

int win32_dispatch(const char *dll, const char *name, uint32_t *io_esp, uint32_t *out_eax) {
    uint32_t esp = *io_esp;
    uint32_t a1 = RD32(esp + 4u), a2 = RD32(esp + 8u), a3 = RD32(esp + 12u), a4 = RD32(esp + 16u);
    uint32_t a5 = RD32(esp + 20u);

    if (ci_cmp(dll, "KERNEL32.dll") == 0) {
        /* MSVC 6.0 WinMainCRTStartup essentials */
        if (strcmp(name, "GetVersion") == 0)          { *out_eax = 0x0A280105u; *io_esp += 4u; return 1; } /* WinXP 5.1 */
        if (strcmp(name, "GetVersionExA") == 0) {
            if (a1) { WR32(a1+4u, 5u); WR32(a1+8u, 1u); WR32(a1+12u, 2600u); WR32(a1+16u, 2u); }
            *out_eax = 1u; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "GetStartupInfoA") == 0) {
            if (a1) { for (uint32_t i = 0; i < 68u; i += 4u) WR32(a1 + i, 0u); WR32(a1, 68u); }
            *io_esp += 8u; return 1;
        }
        if (strcmp(name, "GetEnvironmentStrings") == 0 || strcmp(name, "GetEnvironmentStringsA") == 0) {
            if (!g_env_va) {
                g_env_va = guest_virt_alloc(64u);
                wr_cstr(g_env_va, "PATH=C:\\IGI2\\pc", 32u);
                WR8(g_env_va + 18u, 0u);
            }
            *out_eax = g_env_va; *io_esp += 4u; return 1;
        }
        if (strcmp(name, "FreeEnvironmentStringsA") == 0) { *out_eax = 1u; *io_esp += 8u; return 1; }
        if (strcmp(name, "GetACP") == 0 || strcmp(name, "GetOEMCP") == 0) { *out_eax = 1252u; *io_esp += 4u; return 1; }
        if (strcmp(name, "GetCPInfo") == 0) {
            if (a2) { WR32(a2, 1u); WR8(a2+4u, '?'); WR8(a2+5u, 0u); }
            *out_eax = 1u; *io_esp += 12u; return 1;
        }
        if (strcmp(name, "GetStringTypeA") == 0 || strcmp(name, "GetStringTypeW") == 0) {
            if (a5) { for (uint32_t i = 0; i < a4; i++) WR16(a5 + i * 2u, 0u); }
            *out_eax = 1u; *io_esp += 24u; return 1;
        }
        if (strcmp(name, "LCMapStringA") == 0)        { *out_eax = 0u; *io_esp += 28u; return 1; }
        if (strcmp(name, "MultiByteToWideChar") == 0 || strcmp(name, "WideCharToMultiByte") == 0) {
            *out_eax = 0u;
            *io_esp += (strcmp(name, "MultiByteToWideChar") == 0) ? 28u : 36u;
            return 1;
        }
        if (strcmp(name, "GetStdHandle") == 0) {
            uint32_t idx = (a1 == 0xFFFFFFF6u) ? 0u : (a1 == 0xFFFFFFF5u ? 1u : 2u);
            *out_eax = g_std_handles[idx]; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "GetFileType") == 0)         { *out_eax = 2u; *io_esp += 8u; return 1; } /* FILE_TYPE_CHAR */
        if (strcmp(name, "SetHandleCount") == 0)      { *out_eax = a1; *io_esp += 8u; return 1; }
        if (strcmp(name, "TlsAlloc") == 0) {
            uint32_t slot = 0xFFFFFFFFu;
            for (uint32_t i = 0; i < MAX_TLS_SLOTS; i++) {
                if (!g_tls_used[i]) { g_tls_used[i] = 1u; g_tls_vals[i] = 0u; slot = i; break; }
            }
            *out_eax = slot; *io_esp += 4u; return 1;
        }
        if (strcmp(name, "TlsFree") == 0) {
            if (a1 < MAX_TLS_SLOTS) g_tls_used[a1] = 0u;
            *out_eax = 1u; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "TlsGetValue") == 0) {
            *out_eax = (a1 < MAX_TLS_SLOTS) ? g_tls_vals[a1] : 0u; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "TlsSetValue") == 0) {
            if (a1 < MAX_TLS_SLOTS) g_tls_vals[a1] = a2;
            *out_eax = 1u; *io_esp += 12u; return 1;
        }
        if (strcmp(name, "GetCurrentThreadId") == 0)  { *out_eax = 1u; *io_esp += 4u; return 1; }
        if (strcmp(name, "GetCurrentProcessId") == 0) { *out_eax = 100u; *io_esp += 4u; return 1; }
        if (strcmp(name, "GetCurrentProcess") == 0)   { *out_eax = 0xFFFFFFFFu; *io_esp += 4u; return 1; }
        if (strcmp(name, "InterlockedIncrement") == 0) {
            uint32_t v = a1 ? (RD32(a1) + 1u) : 1u; if (a1) WR32(a1, v);
            *out_eax = v; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "InterlockedDecrement") == 0) {
            uint32_t v = a1 ? (RD32(a1) - 1u) : 0u; if (a1) WR32(a1, v);
            *out_eax = v; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "InterlockedExchange") == 0) {
            uint32_t old = a1 ? RD32(a1) : 0u; if (a1) WR32(a1, a2);
            *out_eax = old; *io_esp += 12u; return 1;
        }
        if (strcmp(name, "GlobalMemoryStatus") == 0) {
            if (a1) {
                WR32(a1 +  0u, 32u);
                WR32(a1 +  4u, 25u);
                WR32(a1 +  8u, 128u * 1024u * 1024u);
                WR32(a1 + 12u,  96u * 1024u * 1024u);
                WR32(a1 + 16u, 256u * 1024u * 1024u);
                WR32(a1 + 20u, 192u * 1024u * 1024u);
                WR32(a1 + 24u, 256u * 1024u * 1024u);
                WR32(a1 + 28u, 192u * 1024u * 1024u);
            }
            *io_esp += 8u; return 1;
        }
        if (strcmp(name, "SetUnhandledExceptionFilter") == 0) { *out_eax = 0u; *io_esp += 8u; return 1; }
        if (strcmp(name, "GetLocalTime") == 0 || strcmp(name, "GetSystemTime") == 0) {
            if (a1) {
                WR16(a1+0, 2003); WR16(a1+2, 1); WR16(a1+4, 5); WR16(a1+6, 31);
                WR16(a1+8, 12); WR16(a1+10, 0); WR16(a1+12, 0); WR16(a1+14, 0);
            }
            *io_esp += 8u; return 1;
        }
        if (strcmp(name, "GetLastError") == 0)         { *out_eax = g_last_err; *io_esp += 4u; return 1; }
        if (strcmp(name, "SetLastError") == 0)         { g_last_err = a1; *io_esp += 8u; return 1; }
        if (strcmp(name, "IsProcessorFeaturePresent") == 0) { *out_eax = 0u; *io_esp += 8u; return 1; }
        if (strcmp(name, "GetTickCount") == 0)         { *out_eax = ps3_get_ticks_ms(); *io_esp += 4u; return 1; }
        if (strcmp(name, "QueryPerformanceFrequency") == 0) {
            if (a1) wr_u64(a1, ps3_get_qpf());
            *out_eax = 1u; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "QueryPerformanceCounter") == 0) {
            if (a1) wr_u64(a1, ps3_get_qpc());
            *out_eax = 1u; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "Sleep") == 0)                { *io_esp += 8u; return 1; }
        if (strcmp(name, "GetCommandLineA") == 0) {
            if (!g_cmdline_va) {
                g_cmdline_va = guest_virt_alloc(64u);
                wr_cstr(g_cmdline_va, "igi2.exe", 64u);
            }
            *out_eax = g_cmdline_va; *io_esp += 4u; return 1;
        }
        if (strcmp(name, "GetModuleFileNameA") == 0) {
            if (a2 && a3 > 0) wr_cstr(a2, "C:\\IGI2\\pc\\igi2.exe", a3);
            *out_eax = 19u; *io_esp += 16u; return 1;
        }
        if (strcmp(name, "GetCurrentDirectoryA") == 0) {
            if (a2 && a1 > 0) wr_cstr(a2, "C:\\IGI2\\pc", a1);
            *out_eax = 10u; *io_esp += 12u; return 1;
        }
        if (strcmp(name, "SetCurrentDirectoryA") == 0) { *out_eax = 1u; *io_esp += 8u; return 1; }
        if (strcmp(name, "GetModuleHandleA") == 0)     { *out_eax = 0x00400000u; *io_esp += 8u; return 1; }
        if (strcmp(name, "LoadLibraryA") == 0) {
            char lib[128]; rd_cstr(a1, lib, sizeof(lib));
            if (ci_cmp(lib, "d3d8.dll") == 0 || ci_cmp(lib, "d3d8") == 0)        *out_eax = 0x7E010000u;
            else if (ci_cmp(lib, "dinput8.dll") == 0 || ci_cmp(lib, "dinput8") == 0) *out_eax = 0x7E020000u;
            else *out_eax = 0x7E000000u;
            *io_esp += 8u; return 1;
        }
        if (strcmp(name, "GetProcAddress") == 0) {
            char fn[128]; rd_cstr(a2, fn, sizeof(fn));
            if (strcmp(fn, "Direct3DCreate8") == 0)        *out_eax = 0x7F0F0001u;
            else if (strcmp(fn, "DirectInput8Create") == 0) *out_eax = 0x7F0F0002u;
            else *out_eax = 0u;
            *io_esp += 12u; return 1;
        }
        if (strcmp(name, "VirtualAlloc") == 0) {
            *out_eax = guest_virt_alloc(a2 ? a2 : 4096u);
            *io_esp += 20u; return 1;
        }
        if (strcmp(name, "VirtualFree") == 0) {
            if (a1 && (a3 & 0x8000u)) guest_virt_free(a1);
            *out_eax = 1u; *io_esp += 16u; return 1;
        }
        if (strcmp(name, "HeapCreate") == 0)  { *out_eax = 0x11110000u; *io_esp += 16u; return 1; }
        if (strcmp(name, "HeapAlloc") == 0)   { *out_eax = guest_virt_alloc(a3 ? a3 : 64u); *io_esp += 16u; return 1; }
        if (strcmp(name, "HeapReAlloc") == 0) { *out_eax = guest_virt_alloc(a4 ? a4 : 64u); *io_esp += 20u; return 1; }
        if (strcmp(name, "HeapFree") == 0)    { *out_eax = 1u; *io_esp += 16u; return 1; }
        if (strcmp(name, "CreateFileA") == 0) {
            *out_eax = win32_create_file(a1, a2, a5);
            *io_esp += 32u; return 1;
        }
        if (strcmp(name, "ReadFile") == 0) {
            uint32_t idx = a1 - FILE_HANDLE_BASE;
            uint32_t got = 0;
            if (a1 >= FILE_HANDLE_BASE && idx < MAX_FILES && g_files[idx] && a2 && a3 > 0) {
                uint8_t *buf = (uint8_t *)malloc(a3);
                if (buf) {
                    got = (uint32_t)fread(buf, 1, a3, g_files[idx]);
                    for (uint32_t i = 0; i < got; i++) WR8(a2 + i, buf[i]);
                    free(buf);
                }
            }
            if (a4) WR32(a4, got);
            *out_eax = 1u; *io_esp += 24u; return 1;
        }
        if (strcmp(name, "WriteFile") == 0) {
            uint32_t idx = a1 - FILE_HANDLE_BASE;
            uint32_t put = 0;
            if (a1 >= FILE_HANDLE_BASE && idx < MAX_FILES && g_files[idx] && a2 && a3 > 0) {
                uint8_t *buf = (uint8_t *)malloc(a3);
                if (buf) {
                    for (uint32_t i = 0; i < a3; i++) buf[i] = RD8(a2 + i);
                    put = (uint32_t)fwrite(buf, 1, a3, g_files[idx]);
                    free(buf);
                }
            }
            if (a4) WR32(a4, put);
            *out_eax = 1u; *io_esp += 24u; return 1;
        }
        if (strcmp(name, "SetFilePointer") == 0) {
            uint32_t idx = a1 - FILE_HANDLE_BASE;
            if (a1 >= FILE_HANDLE_BASE && idx < MAX_FILES && g_files[idx]) {
                int whence = (a4 == 1u) ? SEEK_CUR : (a4 == 2u ? SEEK_END : SEEK_SET);
                fseek(g_files[idx], (long)(int32_t)a2, whence);
                *out_eax = (uint32_t)ftell(g_files[idx]);
            } else *out_eax = 0xFFFFFFFFu;
            *io_esp += 20u; return 1;
        }
        if (strcmp(name, "GetFileSize") == 0) {
            uint32_t idx = a1 - FILE_HANDLE_BASE;
            if (a1 >= FILE_HANDLE_BASE && idx < MAX_FILES && g_files[idx]) {
                long cur = ftell(g_files[idx]);
                fseek(g_files[idx], 0, SEEK_END);
                long sz = ftell(g_files[idx]);
                fseek(g_files[idx], cur, SEEK_SET);
                *out_eax = (uint32_t)sz;
            } else *out_eax = 0xFFFFFFFFu;
            *io_esp += 12u; return 1;
        }
        if (strcmp(name, "CloseHandle") == 0) {
            if (a1 >= FILE_HANDLE_BASE && a1 < FILE_HANDLE_BASE + MAX_FILES) {
                uint32_t idx = a1 - FILE_HANDLE_BASE;
                if (g_files[idx]) { fclose(g_files[idx]); g_files[idx] = NULL; }
            }
            *out_eax = 1u; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "GetFileAttributesA") == 0) {
            char wname[512], ps3_path[512];
            rd_cstr(a1, wname, sizeof(wname));
            if (resolve_ps3_path(wname, ps3_path, sizeof(ps3_path), 0)) {
                struct stat st;
                if (stat(ps3_path, &st) == 0) {
                    *out_eax = S_ISDIR(st.st_mode) ? 0x10u : 0x80u;
                    *io_esp += 8u; return 1;
                }
            }
            *out_eax = 0xFFFFFFFFu; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "FindFirstFileA") == 0) {
            *out_eax = win32_find_first(a1, a2);
            *io_esp += 12u; return 1;
        }
        if (strcmp(name, "FindNextFileA") == 0) {
            *out_eax = win32_find_next(a1, a2);
            *io_esp += 12u; return 1;
        }
        if (strcmp(name, "FindClose") == 0) {
            if (a1 >= FIND_HANDLE_BASE && a1 < FIND_HANDLE_BASE + MAX_FINDS) {
                uint32_t idx = a1 - FIND_HANDLE_BASE;
                if (g_finds[idx].used) {
                    if (g_finds[idx].dir) closedir(g_finds[idx].dir);
                    g_finds[idx].used = 0;
                }
            }
            *out_eax = 1u; *io_esp += 8u; return 1;
        }
        if (strcmp(name, "CreateDirectoryA") == 0) {
            char wname[512], ps3_path[512];
            rd_cstr(a1, wname, sizeof(wname));
            resolve_ps3_path(wname, ps3_path, sizeof(ps3_path), 1);
            mkdir(ps3_path, 0777);
            *out_eax = 1u; *io_esp += 12u; return 1;
        }
        if (strcmp(name, "InitializeCriticalSection") == 0 ||
            strcmp(name, "DeleteCriticalSection") == 0 ||
            strcmp(name, "EnterCriticalSection") == 0 ||
            strcmp(name, "LeaveCriticalSection") == 0) {
            *io_esp += 8u; return 1;
        }
        if (strcmp(name, "ExitProcess") == 0) { exit((int)a1); }
    }

    if (ci_cmp(dll, "USER32.dll") == 0) {
        if (strcmp(name, "PeekMessageA") == 0) {
            ps3_poll_input();
            *out_eax = 0u; *io_esp += 24u; return 1;
        }
        if (strcmp(name, "GetSystemMetrics") == 0) {
            *out_eax = (a1 == 0u) ? 1280u : (a1 == 1u ? 720u : 0u);
            *io_esp += 8u; return 1;
        }
        if (strcmp(name, "CreateWindowExA") == 0) { *out_eax = 0x00010001u; *io_esp += 52u; return 1; }
        if (strcmp(name, "ShowWindow") == 0 || strcmp(name, "UpdateWindow") == 0 ||
            strcmp(name, "SetFocus") == 0) { *out_eax = 1u; *io_esp += (strcmp(name, "ShowWindow")==0 ? 12u : 8u); return 1; }
        if (strcmp(name, "GetClientRect") == 0 || strcmp(name, "GetWindowRect") == 0) {
            if (a2) { WR32(a2,0); WR32(a2+4,0); WR32(a2+8,1280); WR32(a2+12,720); }
            *out_eax = 1u; *io_esp += 12u; return 1;
        }
    }

    if (ci_cmp(dll, "WINMM.dll") == 0) {
        if (strcmp(name, "timeGetTime") == 0)    { *out_eax = ps3_get_ticks_ms(); *io_esp += 4u; return 1; }
        if (strcmp(name, "timeBeginPeriod") == 0 || strcmp(name, "timeEndPeriod") == 0) {
            *out_eax = 0u; *io_esp += 8u; return 1;
        }
    }

    if (ci_cmp(dll, "d3d8.dll") == 0 && strcmp(name, "Direct3DCreate8") == 0) {
        *out_eax = d3d8_Direct3DCreate8(a1);
        *io_esp += 8u; return 1;
    }
    if (ci_cmp(dll, "dinput8.dll") == 0 && strcmp(name, "DirectInput8Create") == 0) {
        *out_eax = dinput8_DirectInput8Create(a1, a2, a3, a4, a5);
        *io_esp += 24u; return 1;
    }

    /* ---- ADVAPI32.dll (Registry stubs) ---- */
    if (ci_cmp(dll, "ADVAPI32.dll") == 0) {
        if (strcmp(name, "RegOpenKeyExA") == 0)   { if (a5) WR32(a5, 0x3001u); *out_eax = 0u; *io_esp += 24u; return 1; }
        if (strcmp(name, "RegCreateKeyExA") == 0) { *out_eax = 0u; *io_esp += 40u; return 1; }
        if (strcmp(name, "RegQueryValueExA") == 0){ *out_eax = 2u; *io_esp += 28u; return 1; } /* ERROR_FILE_NOT_FOUND -> use defaults */
        if (strcmp(name, "RegSetValueExA") == 0)  { *out_eax = 0u; *io_esp += 28u; return 1; }
        if (strcmp(name, "RegCloseKey") == 0)     { *out_eax = 0u; *io_esp += 8u; return 1; }
        if (strcmp(name, "GetUserNameA") == 0) {
            if (a1 && a2) { wr_cstr(a1, "JONES", RD32(a2)); WR32(a2, 6u); }
            *out_eax = 1u; *io_esp += 12u; return 1;
        }
    }

    /* ---- GDI32.dll ---- */
    if (ci_cmp(dll, "GDI32.dll") == 0) {
        if (strcmp(name, "GetDeviceCaps") == 0)   { *out_eax = (a2 == 12u) ? 32u : 0u; *io_esp += 12u; return 1; }
        if (strcmp(name, "GetStockObject") == 0)  { *out_eax = 0x80000000u; *io_esp += 8u; return 1; }
        if (strcmp(name, "SetBkMode") == 0)       { *out_eax = 1u; *io_esp += 12u; return 1; }
        if (strcmp(name, "DeleteObject") == 0 || strcmp(name, "DeleteDC") == 0) { *out_eax = 1u; *io_esp += 8u; return 1; }
    }

    /* ---- ole32.dll ---- */
    if (ci_cmp(dll, "ole32.dll") == 0) {
        if (strcmp(name, "CoInitialize") == 0)    { *out_eax = 0u; *io_esp += 8u; return 1; }
        if (strcmp(name, "CoUninitialize") == 0)  { *io_esp += 4u; return 1; }
        if (strcmp(name, "CoCreateInstance") == 0){ *out_eax = 0x80040154u; *io_esp += 24u; return 1; }
    }

    /* ---- WSOCK32.dll (offline stub) ---- */
    if (ci_cmp(dll, "WSOCK32.dll") == 0) {
        if (strcmp(name, "WSAStartup") == 0)      { *out_eax = 0u; *io_esp += 12u; return 1; }
        if (strcmp(name, "WSACleanup") == 0)      { *out_eax = 0u; *io_esp += 4u; return 1; }
        if (strcmp(name, "WSAGetLastError") == 0) { *out_eax = 10061u; *io_esp += 4u; return 1; }
        if (strcmp(name, "gethostname") == 0)     { if (a1 && a2 > 0u) wr_cstr(a1, "PS3", a2); *out_eax = 0u; *io_esp += 12u; return 1; }
    }

    /* ---- VERSION.dll / WININET.dll ---- */
    if (ci_cmp(dll, "VERSION.dll") == 0) {
        if (strcmp(name, "GetFileVersionInfoSizeA") == 0) { *out_eax = 0u; *io_esp += 12u; return 1; }
        if (strcmp(name, "GetFileVersionInfoA") == 0)     { *out_eax = 0u; *io_esp += 20u; return 1; }
        if (strcmp(name, "VerQueryValueA") == 0)          { *out_eax = 0u; *io_esp += 20u; return 1; }
    }
    if (ci_cmp(dll, "WININET.dll") == 0) {
        if (strcmp(name, "InternetOpenA") == 0)            { *out_eax = 0u; *io_esp += 24u; return 1; }
        if (strcmp(name, "InternetCloseHandle") == 0)      { *out_eax = 1u; *io_esp += 8u; return 1; }
    }

    return 0;
}
