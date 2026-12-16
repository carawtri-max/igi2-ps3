#include "recomp.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <unistd.h>
#include <sys/time.h>
#include <sys/stat.h>

extern int mss32_dispatch(const char *name, const uint32_t *a, uint32_t *ret_out);

#ifdef __lv2ppu__
#define IGI2_ROOT_DIR "/dev_hdd0/game/IGI200000/USRDIR/pc/"
#define BOOT_LOG_PATH "/dev_hdd0/game/IGI200000/USRDIR/igi2_boot.log"
#else
#define IGI2_ROOT_DIR "./pc/"
#define BOOT_LOG_PATH "igi2_boot.log"
#endif

#define MAX_WIN_FILES 64
#define HANDLE_FILE_BASE 0x4000u
#define HANDLE_D3D8_MOD  0x7D380000u
#define HANDLE_DINP8_MOD 0x7D180000u
#define HANDLE_MAIN_HWND 0x00010001u

/* Dynamic GetProcAddress pseudo-thunks (intercepted in IAT/indirect call) */
#define THUNK_D3D8_CREATE   0x7F000001u
#define THUNK_DINPUT8_CREATE 0x7F000002u

static FILE *g_files[MAX_WIN_FILES];
static uint32_t g_last_err = 0;

static void boot_log(const char *tag, const char *msg) {
    FILE *f = fopen(BOOT_LOG_PATH, "a");
    if (f) {
        fprintf(f, "[%s] %s\n", tag, msg);
        fclose(f);
    }
}

static void read_cstr(uint32_t va, char *out, size_t max_len) {
    size_t i = 0;
    if (!va || !max_len) { if (max_len) out[0] = 0; return; }
    while (i + 1 < max_len) {
        char c = (char)RD8(va + (uint32_t)i);
        out[i++] = c;
        if (!c) return;
    }
    out[max_len - 1] = 0;
}

static void write_cstr(uint32_t va, const char *s, uint32_t max_len) {
    if (!va || !max_len) return;
    uint32_t i = 0;
    while (s[i] && i + 1 < max_len) {
        WR8(va + i, (uint8_t)s[i]);
        i++;
    }
    WR8(va + i, 0);
}

static void map_game_path(const char *win_path, char *out, size_t max_len) {
    if (win_path[0] == '/' && strncmp(win_path, "/dev_hdd0/", 10) == 0) {
        snprintf(out, max_len, "%s", win_path);
        return;
    }
    const char *p = win_path;
    if (p[0] && p[1] == ':') p += 2;
    while (*p == '\\' || *p == '/') p++;
    if (p[0] == '.' && (p[1] == '\\' || p[1] == '/')) p += 2;

    size_t n = (size_t)snprintf(out, max_len, "%s", IGI2_ROOT_DIR);
    for (; *p && n + 1 < max_len; p++) {
        out[n++] = (*p == '\\') ? '/' : *p;
    }
    out[n] = '\0';
}

static uint64_t now_us(void) {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (uint64_t)tv.tv_sec * 1000000ULL + (uint64_t)tv.tv_usec;
}

static int file_slot(uint32_t h) {
    if (h >= HANDLE_FILE_BASE && h < HANDLE_FILE_BASE + MAX_WIN_FILES) {
        int idx = (int)(h - HANDLE_FILE_BASE);
        if (g_files[idx]) return idx;
    }
    return -1;
}

/* ---- Master Win32 + Dynamic DLL Import Router ---- */
int win32_dispatch(const char *dll, const char *fn, const uint32_t *a, uint32_t *ret_out) {
    uint32_t r = 0;

    /* 1) Miles Sound System -> shim/src/mss32.c */
    if (!strcasecmp(dll, "mss32.dll")) {
        return mss32_dispatch(fn, a, ret_out);
    }

    /* 2) Multiplayer / Internet / Legacy Multimedia -> clean SP no-op stubs */
    if (!strcasecmp(dll, "WSOCK32.dll") || !strcasecmp(dll, "WININET.dll") ||
        !strcasecmp(dll, "WINMM.dll") || !strcasecmp(dll, "VERSION.dll")) {
        if (!strcmp(fn, "WSAStartup")) r = 0;
        else if (!strcmp(fn, "socket")) r = 0xFFFFFFFFu;
        else r = 0;
        if (ret_out) *ret_out = r;
        return 1;
    }

    /* 3) ole32.dll (COM init) */
    if (!strcasecmp(dll, "ole32.dll")) {
        r = 0; /* S_OK */
        if (ret_out) *ret_out = r;
        return 1;
    }

    /* 4) ADVAPI32.dll (Registry -> clean fallback to game defaults) */
    if (!strcasecmp(dll, "ADVAPI32.dll")) {
        if (!strcmp(fn, "RegOpenKeyExA") || !strcmp(fn, "RegOpenKeyA") || !strcmp(fn, "RegCreateKeyExA")) {
            r = 2u; /* ERROR_FILE_NOT_FOUND -> game uses default config */
        } else {
            r = 0u;
        }
        if (ret_out) *ret_out = r;
        return 1;
    }

    /* 5) USER32.dll (1280x720 window + message pump) */
    if (!strcasecmp(dll, "USER32.dll")) {
        if (!strcmp(fn, "CreateWindowExA") || !strcmp(fn, "GetForegroundWindow")) {
            r = HANDLE_MAIN_HWND;
        } else if (!strcmp(fn, "GetClientRect") || !strcmp(fn, "GetWindowRect")) {
            if (a[1]) {
                WR32(a[1] + 0u, 0u);
                WR32(a[1] + 4u, 0u);
                WR32(a[1] + 8u, 1280u);
                WR32(a[1] + 12u, 720u);
            }
            r = 1u;
        } else if (!strcmp(fn, "GetSystemMetrics")) {
            r = (a[0] == 0u) ? 1280u : ((a[0] == 1u) ? 720u : 0u);
        } else if (!strcmp(fn, "PeekMessageA")) {
            r = 0u; /* No pending Win32 message */
        } else if (!strcmp(fn, "RegisterClassA") || !strcmp(fn, "ShowWindow") ||
                   !strcmp(fn, "UpdateWindow") || !strcmp(fn, "SetWindowPos") ||
                   !strcmp(fn, "AdjustWindowRect")) {
            r = 1u;
        } else {
            r = 0u;
        }
        if (ret_out) *ret_out = r;
        return 1;
    }

    /* 6) GDI32.dll (Font DIB stubs -> wired to CleanFont in Phase 3B) */
    if (!strcasecmp(dll, "GDI32.dll")) {
        if (!strcmp(fn, "CreateCompatibleDC")) r = 0x6D100001u;
        else if (!strcmp(fn, "CreateFontIndirectA")) r = 0x6F000001u;
        else if (!strcmp(fn, "CreateDIBSection")) {
            uint32_t buf = guest_virt_alloc(256u * 256u * 4u);
            if (a[3]) WR32(a[3], buf);
            r = 0x6B000001u;
        } else {
            r = 1u;
        }
        if (ret_out) *ret_out = r;
        return 1;
    }

    /* 7) KERNEL32.dll (Memory, Files, Timers, Dynamic DLLs, CPUID fallback) */
    if (!strcasecmp(dll, "KERNEL32.dll")) {
        if (!strcmp(fn, "IsProcessorFeaturePresent")) {
            /* Force pure x86 + x87 path (disable MMX/SSE/3DNow! fast-paths) */
            r = 0u;
        } else if (!strcmp(fn, "LoadLibraryA")) {
            char name[128];
            read_cstr(a[0], name, sizeof(name));
            boot_log("LoadLibraryA", name);
            if (strstr(name, "d3d8") || strstr(name, "D3D8")) r = HANDLE_D3D8_MOD;
            else if (strstr(name, "dinput8") || strstr(name, "DINPUT8")) r = HANDLE_DINP8_MOD;
            else r = 0x70000001u;
        } else if (!strcmp(fn, "GetProcAddress")) {
            char sym[128];
            read_cstr(a[1], sym, sizeof(sym));
            boot_log("GetProcAddress", sym);
            if (!strcmp(sym, "Direct3DCreate8")) r = THUNK_D3D8_CREATE;
            else if (!strcmp(sym, "DirectInput8Create")) r = THUNK_DINPUT8_CREATE;
            else r = 0u;
        } else if (!strcmp(fn, "VirtualAlloc")) {
            r = guest_virt_alloc(a[1] ? a[1] : 4096u);
        } else if (!strcmp(fn, "VirtualFree")) {
            guest_virt_free(a[0]);
            r = 1u;
        } else if (!strcmp(fn, "GetProcessHeap")) {
            r = 0x5EED0001u;
        } else if (!strcmp(fn, "HeapCreate")) {
            r = 0x5EED0002u;
        } else if (!strcmp(fn, "HeapAlloc")) {
            uint32_t sz = a[2] ? a[2] : 16u;
            uint32_t ptr = guest_virt_alloc(sz + 8u);
            WR32(ptr, sz); /* Store block size at ptr-4 header for HeapSize/HeapReAlloc */
            r = ptr + 8u;
        } else if (!strcmp(fn, "HeapReAlloc")) {
            uint32_t old_ptr = a[2];
            uint32_t new_sz = a[3] ? a[3] : 16u;
            uint32_t old_sz = old_ptr ? RD32(old_ptr - 8u) : 0u;
            uint32_t nptr = guest_virt_alloc(new_sz + 8u);
            WR32(nptr, new_sz);
            uint32_t cp = (old_sz < new_sz) ? old_sz : new_sz;
            for (uint32_t i = 0; i < cp; i++) WR8(nptr + 8u + i, RD8(old_ptr + i));
            r = nptr + 8u;
        } else if (!strcmp(fn, "HeapSize")) {
            r = a[2] ? RD32(a[2] - 8u) : 0u;
        } else if (!strcmp(fn, "HeapFree") || !strcmp(fn, "HeapDestroy")) {
            r = 1u;
        } else if (!strcmp(fn, "QueryPerformanceFrequency")) {
            if (a[0]) rt_st64(a[0], 1000000ULL);
            r = 1u;
        } else if (!strcmp(fn, "QueryPerformanceCounter")) {
            if (a[0]) rt_st64(a[0], now_us());
            r = 1u;
        } else if (!strcmp(fn, "GetTickCount")) {
            r = (uint32_t)(now_us() / 1000ULL);
        } else if (!strcmp(fn, "Sleep")) {
            if (a[0]) usleep(a[0] * 1000u);
        } else if (!strcmp(fn, "GetLastError")) {
            r = g_last_err;
        } else if (!strcmp(fn, "SetLastError")) {
            g_last_err = a[0];
        } else if (!strcmp(fn, "CreateFileA")) {
            char wpath[256], ppath[512];
            read_cstr(a[0], wpath, sizeof(wpath));
            map_game_path(wpath, ppath, sizeof(ppath));
            uint32_t access = a[1];
            const char *mode = (access & 0x40000000u) ? "wb+" : "rb";
            FILE *fp = fopen(ppath, mode);
            r = 0xFFFFFFFFu; /* INVALID_HANDLE_VALUE */
            if (fp) {
                for (int i = 0; i < MAX_WIN_FILES; i++) {
                    if (!g_files[i]) {
                        g_files[i] = fp;
                        r = HANDLE_FILE_BASE + (uint32_t)i;
                        break;
                    }
                }
                if (r == 0xFFFFFFFFu) fclose(fp);
            }
        } else if (!strcmp(fn, "ReadFile")) {
            int idx = file_slot(a[0]);
            if (idx >= 0) {
                uint32_t dst = a[1], n = a[2];
                uint8_t *buf = (uint8_t *)malloc(n ? n : 1u);
                size_t got = buf ? fread(buf, 1, n, g_files[idx]) : 0;
                for (size_t i = 0; i < got; i++) WR8(dst + (uint32_t)i, buf[i]);
                free(buf);
                if (a[3]) WR32(a[3], (uint32_t)got);
                r = 1u;
            }
        } else if (!strcmp(fn, "WriteFile")) {
            int idx = file_slot(a[0]);
            if (idx >= 0) {
                uint32_t src = a[1], n = a[2];
                uint8_t *buf = (uint8_t *)malloc(n ? n : 1u);
                if (buf) {
                    for (uint32_t i = 0; i < n; i++) buf[i] = RD8(src + i);
                    size_t put = fwrite(buf, 1, n, g_files[idx]);
                    free(buf);
                    if (a[3]) WR32(a[3], (uint32_t)put);
                    r = 1u;
                }
            }
        } else if (!strcmp(fn, "SetFilePointer")) {
            int idx = file_slot(a[0]);
            if (idx >= 0) {
                int whence = (a[3] == 1u) ? SEEK_CUR : ((a[3] == 2u) ? SEEK_END : SEEK_SET);
                fseek(g_files[idx], (int32_t)a[1], whence);
                r = (uint32_t)ftell(g_files[idx]);
            } else {
                r = 0xFFFFFFFFu;
            }
        } else if (!strcmp(fn, "GetFileSize")) {
            int idx = file_slot(a[0]);
            if (idx >= 0) {
                long cur = ftell(g_files[idx]);
                fseek(g_files[idx], 0, SEEK_END);
                long sz = ftell(g_files[idx]);
                fseek(g_files[idx], cur, SEEK_SET);
                r = (uint32_t)sz;
            } else {
                r = 0xFFFFFFFFu;
            }
        } else if (!strcmp(fn, "CloseHandle")) {
            int idx = file_slot(a[0]);
            if (idx >= 0) { fclose(g_files[idx]); g_files[idx] = NULL; }
            r = 1u;
        } else if (!strcmp(fn, "GetCurrentDirectoryA")) {
            write_cstr(a[1], IGI2_ROOT_DIR, a[0]);
            r = (uint32_t)strlen(IGI2_ROOT_DIR);
        } else if (!strcmp(fn, "GetModuleFileNameA")) {
            const char *exe = IGI2_ROOT_DIR "igi2.exe";
            write_cstr(a[1], exe, a[2]);
            r = (uint32_t)strlen(exe);
        } else if (!strcmp(fn, "GetModuleHandleA")) {
            r = IGI2_IMAGE_BASE;
        } else if (!strcmp(fn, "GetCommandLineA")) {
            static uint32_t cmd_va = 0;
            if (!cmd_va) {
                cmd_va = guest_virt_alloc(64u);
                write_cstr(cmd_va, "igi2.exe", 64u);
            }
            r = cmd_va;
        } else if (!strcmp(fn, "GetVersionExA")) {
            if (a[0]) {
                WR32(a[0] + 4u, 5u);  /* Windows XP (5.1) */
                WR32(a[0] + 8u, 1u);
                WR32(a[0] + 12u, 2600u);
                WR32(a[0] + 16u, 2u); /* VER_PLATFORM_WIN32_NT */
            }
            r = 1u;
        } else if (!strcmp(fn, "GetCurrentProcessId") || !strcmp(fn, "GetCurrentThreadId")) {
            r = 1u;
        } else if (!strcmp(fn, "OutputDebugStringA")) {
            char msg[256];
            read_cstr(a[0], msg, sizeof(msg));
            boot_log("DBG", msg);
        } else {
            r = 0u;
        }
        if (ret_out) *ret_out = r;
        return 1;
    }

    boot_log("UNHANDLED_DLL", fn);
    if (ret_out) *ret_out = 0u;
    return 0;
}
