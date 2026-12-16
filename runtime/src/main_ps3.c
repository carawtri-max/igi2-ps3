#include "recomp.h"
#include <stdio.h>
#include <unistd.h>
#ifdef __lv2ppu__
#include <sysutil/sysutil.h>
#endif

int main(int argc, char **argv) {
    (void)argc;
    (void)argv;

    guest_mem_init();

    const char *exe_path = "/dev_hdd0/game/IGI200000/USRDIR/pc/igi2.exe";
    if (guest_mem_load_pe(exe_path) == 0) {
        uint16_t mz = RD16(IGI2_IMAGE_BASE);
        uint32_t entry_op = RD32(IGI2_ENTRY_VA);
        printf("[IGI2] PE loaded! MZ=0x%04X EntryOp=0x%08X\n", mz, entry_op);
        guest_mem_log_stats("smoke_ok");
    } else {
        guest_mem_log_stats("pe_missing");
    }

#ifdef __lv2ppu__
    sysUtilCheckCallback();
    sleep(2);
#endif
    return 0;
}
