/*
 * runtime/src/main_ps3.c - PS3 Entry Point & Sparse PE Loader for I.G.I.-2
 *
 * Loads Retail v1.0 igi2.exe sections into 1 MB demand-paged guest RAM
 * without materializing the 127.78 MB zero-BSS tail, initializes PS3 RSX /
 * Audio / Input + IAT thunks, and jumps to recompiled WinMainCRTStartup.
 */

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/process.h>
#include <sysutil/sysutil.h>

/* 1 MB PPU main thread stack (default PS3 64 KB stack overflows under recompiled C!) */
SYS_PROCESS_PARAM(1001, 0x100000);

extern int     guest_mem_init(void);
extern void    guest_mem_log_stats(const char *tag);
extern uint8_t igi2_rd8(uint32_t addr);
extern void    igi2_wr8(uint32_t addr, uint8_t val);

extern void ps3_input_init(void);
extern void ps3_audio_init(void);
extern void ps3_audio_shutdown(void);
extern void ps3_rsx_register(void);

extern void igi2_init_iat_thunks(void);
extern void igi2_run_entrypoint(uint32_t entry_va);

static uint16_t rd_le16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t rd_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void boot_log(const char *msg) {
    FILE *f = fopen("/dev_hdd0/game/IGI200000/USRDIR/igi2_boot.log", "a");
    if (f) {
        fprintf(f, "[BOOT] %s\n", msg);
        fclose(f);
    }
    printf("[IGI2-PS3] %s\n", msg);
}

static FILE *open_igi2_exe(const char **out_path) {
    static const char *const candidates[] = {
        "/dev_hdd0/game/IGI200000/USRDIR/pc/igi2.exe",
        "/dev_hdd0/game/IGI200000/USRDIR/pc/IGI2.EXE",
        "/dev_hdd0/game/IGI200000/USRDIR/igi2.exe",
        "/dev_hdd0/game/IGI200000/USRDIR/IGI2.EXE",
        "/app_home/igi2.exe",
        "igi2.exe"
    };
    for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); i++) {
        FILE *f = fopen(candidates[i], "rb");
        if (f) {
            if (out_path) *out_path = candidates[i];
            return f;
        }
    }
    return NULL;
}

static int load_pe_into_guest(uint32_t *out_entry_va) {
    const char *exe_path = NULL;
    FILE *f = open_igi2_exe(&exe_path);
    if (!f) {
        boot_log("ERROR: igi2.exe not found in USRDIR/pc/ or USRDIR/");
        return -1;
    }

    char msg[256];
    snprintf(msg, sizeof(msg), "Loading PE: %s", exe_path);
    boot_log(msg);

    fseek(f, 0, SEEK_END);
    long fsize_l = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (fsize_l <= 0 || fsize_l > 16 * 1024 * 1024) {
        fclose(f);
        boot_log("ERROR: invalid igi2.exe size");
        return -1;
    }
    size_t fsize = (size_t)fsize_l;
    uint8_t *buf = (uint8_t *)malloc(fsize);
    if (!buf) {
        fclose(f);
        boot_log("ERROR: malloc failed for PE buffer");
        return -1;
    }
    if (fread(buf, 1, fsize, f) != fsize) {
        free(buf);
        fclose(f);
        boot_log("ERROR: fread failed for igi2.exe");
        return -1;
    }
    fclose(f);

    if (fsize < 0x100 || rd_le16(buf) != 0x5A4Du) {
        free(buf);
        boot_log("ERROR: bad MZ signature");
        return -1;
    }
    uint32_t pe_off = rd_le32(buf + 0x3C);
    if (pe_off + 24u + 96u > fsize || rd_le32(buf + pe_off) != 0x00004550u) {
        free(buf);
        boot_log("ERROR: bad PE signature");
        return -1;
    }

    const uint8_t *coff = buf + pe_off + 4;
    uint16_t num_sec = rd_le16(coff + 2);
    uint16_t opt_sz  = rd_le16(coff + 16);
    const uint8_t *opt = coff + 20;
    const uint8_t *sec = opt + opt_sz;

    uint32_t entry_rva    = rd_le32(opt + 16);
    uint32_t image_base   = rd_le32(opt + 28);
    uint32_t size_headers = rd_le32(opt + 60);

    if (size_headers > fsize) size_headers = (uint32_t)fsize;
    for (uint32_t i = 0; i < size_headers; i++) {
        igi2_wr8(image_base + i, buf[i]);
    }

    for (uint16_t s = 0; s < num_sec; s++) {
        const uint8_t *sh = sec + (size_t)s * 40u;
        if ((size_t)(sh + 40 - buf) > fsize) break;
        uint32_t vaddr  = rd_le32(sh + 12);
        uint32_t raw_sz = rd_le32(sh + 16);
        uint32_t raw_pt = rd_le32(sh + 20);
        if (raw_sz == 0 || raw_pt >= fsize) continue;
        if (raw_pt + raw_sz > fsize) raw_sz = (uint32_t)(fsize - raw_pt);

        uint32_t dst = image_base + vaddr;
        for (uint32_t i = 0; i < raw_sz; i++) {
            igi2_wr8(dst + i, buf[raw_pt + i]);
        }
        /* Demand-paged guest RAM returns 0 for untouched BSS pages */
    }

    free(buf);
    *out_entry_va = image_base + entry_rva;
    snprintf(msg, sizeof(msg), "PE mapped OK (entry=0x%08X)", *out_entry_va);
    boot_log(msg);
    guest_mem_log_stats("post-PE");
    return 0;
}

int main(int argc, char **argv) {
    (void)argc;
    (void)argv;

    FILE *clear_log = fopen("/dev_hdd0/game/IGI200000/USRDIR/igi2_boot.log", "w");
    if (clear_log) {
        fprintf(clear_log, "=== IGI2-PS3 Boot Log ===\n");
        fclose(clear_log);
    }

    boot_log("Initializing sparse guest RAM (1 MB stack enabled)...");
    guest_mem_init();

    boot_log("Initializing PS3 input, audio, and RSX...");
    ps3_input_init();
    ps3_audio_init();
    ps3_rsx_register();

    uint32_t entry_va = 0x0065DDEDu;
    if (load_pe_into_guest(&entry_va) != 0) {
        cellSysutilCheckCallback();
        ps3_audio_shutdown();
        return 1;
    }

    boot_log("Initializing IAT thunks...");
    igi2_init_iat_thunks();

    boot_log("Jumping to recompiled entrypoint...");
    igi2_run_entrypoint(entry_va);

    boot_log("Clean exit.");
    ps3_audio_shutdown();
    return 0;
}
