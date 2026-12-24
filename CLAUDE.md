# I.G.I.-2 PS3 Port — Claude Code Rules

## Hardware & Build Context
- Target: PS3 Slim 320GB (4.90 CEX PS3HEN), Title ID `IGI200000`, Big-Endian Cell PPU + RSX GPU, PS3 IP in `~/.ps3_ip` (currently `192.168.0.100`).
- Architecture: Capstone x86->C static recompiler (`libigi2_recomp.a`, 8,846 functions, cache key `igi2-recomp-v24-${{ hashFiles('igi2.exe') }}` — NEVER bump this cache key unless `gen.py` or `recomp_out/` changes).
- Memory: 512MB virtual / 1MB sparse demand-paged guest RAM (160MB live cap) + Tier-1 RSX VRAM swap + Tier-2 HDD swap in `runtime/src/guest_mem.c`.
- Rendering & Shims: `platform/ps3/ps3_rsx.c` (`RSX_VTX_U8` 36B vertices, ~14.4 us/draw), `shim/src/d3d8.c` (static VB cache), `runtime/src/recomp_rt.c` (38 active native C HLEs + `PYHLE` binary patcher in `.github/workflows/build-ps3.yml`).
- Builds run via GitHub Actions (`gh run list`, `gh run view <id> --log-failed`, ~1m20s incremental). NEVER try to compile PS3 PPU binaries locally in Termux.

## Strict Safety Rules
1. NEVER modify, overwrite, or delete USB KBM/input handling (`platform/ps3/ps3_input_audio.c`, `shim/src/dinput8.c`) unless explicitly instructed.
2. NEVER call `rsxSetTransferData`, NEVER use `-ffast-math` on `libigi2_recomp.a`, and NEVER apply `-O3 -DIGI2_HOT_INLINE` to whole `recomp_out/funcs_*.c`.
3. Every new HLE must be added in ALL 4 places: `recomp_rt.c` (`rt_call_indirect_ic`, `rt_icall`, `g_igi2_hle_trampolines[N]` with `__attribute__((used, noinline))`) AND `.github/workflows/build-ps3.yml` (`PYHLE` regex, no leading `00`).
4. Keep every change focused, minimal, and revertible (one clear commit per change, NEVER force-push). Always inspect real disassembly/code before editing.
5. Preserve the built-in top-left zero-crash FPS HUD in `platform/ps3/ps3_rsx.c`.

## Current State & Goals
- Intro cutscene: ~30 FPS (`draws/f=92`, `draw=1ms`).
- Known issue: `hle_0055FB50` caused a freeze at Mission 1 gameplay transition and is disabled in v49; `hle_005A9520` (water) is enabled in v49.
- Goals:
  1. Push Mission 1 gameplay to 22-25 FPS (normal areas) and 15+ FPS (heavy 800-1000 draw base overview).
  2. Cut Mission 1 loading time (~121s) and fix silent `menu_music.mp3` (`peak=0`).
