#!/usr/bin/env python3
import os
import sys
import math
import pefile

CANDIDATES = [
    "gamedata/pc/igi2.exe",
    "gamedata/igi2.exe",
    "igi2.exe",
    "igi2_1.0.exe",
    "pc/igi2.exe",
]

def find_exe():
    if len(sys.argv) > 1 and os.path.isfile(sys.argv[1]):
        return sys.argv[1]
    for path in CANDIDATES:
        if os.path.isfile(path):
            return path
    for root, _, files in os.walk("."):
        if ".git" in root:
            continue
        for f in files:
            if f.lower() in ("igi2.exe", "igi2_1.0.exe"):
                return os.path.join(root, f)
    return None

def entropy(data):
    if not data:
        return 0.0
    counts = [0] * 256
    for b in data:
        counts[b] += 1
    ent = 0.0
    length = len(data)
    for c in counts:
        if c:
            p = c / length
            ent -= p * math.log2(p)
    return ent

def main():
    exe_path = find_exe()
    if not exe_path:
        print("ERROR: igi2.exe not found! Place it at gamedata/pc/igi2.exe (or repo root).")
        sys.exit(1)

    pe = pefile.PE(exe_path)
    opt = pe.OPTIONAL_HEADER
    file_size = os.path.getsize(exe_path)

    lines = []
    lines.append("=" * 64)
    lines.append(f"IGI 2 PE AUDIT REPORT: {exe_path}")
    lines.append("=" * 64)
    lines.append(f"File Size      : {file_size:,} bytes ({file_size / (1024*1024):.2f} MB)")
    lines.append(f"Machine        : 0x{pe.FILE_HEADER.Machine:04X} (0x014C = x86 32-bit)")
    lines.append(f"ImageBase      : 0x{opt.ImageBase:08X}")
    lines.append(f"SizeOfImage    : 0x{opt.SizeOfImage:08X} ({opt.SizeOfImage / (1024*1024):.2f} MB)")
    lines.append(f"EntryPoint RVA : 0x{opt.AddressOfEntryPoint:08X} (VA: 0x{opt.ImageBase + opt.AddressOfEntryPoint:08X})")
    lines.append(f"Timestamp      : 0x{pe.FILE_HEADER.TimeDateStamp:08X}")
    lines.append("")

    lines.append("--- SECTIONS ---")
    lines.append(f"{'Name':<10} {'VirtAddr':<10} {'VirtSize':<10} {'RawSize':<10} {'Entropy':<8} {'Flags'}")
    packed_warning = False
    for sec in pe.sections:
        name = sec.Name.decode(errors="replace").rstrip("\x00")
        ent = entropy(sec.get_data())
        if ent > 7.2 or any(k in name.lower() for k in ("stxt", "upx", "secu", "vmp", "aspack")):
            packed_warning = True
        lines.append(
            f"{name:<10} 0x{sec.VirtualAddress:08X} 0x{sec.Misc_VirtualSize:08X} "
            f"0x{sec.SizeOfRawData:08X} {ent:<8.2f} 0x{sec.Characteristics:08X}"
        )

    lines.append("")
    if packed_warning:
        lines.append("WARNING: High entropy or DRM/packer section detected (SafeDisc/SecuROM/UPX?)!")
    else:
        lines.append("PACKER CHECK: Clean / Unpacked binary (good for static recompilation).")
    lines.append("")

    lines.append("--- DLL IMPORTS SUMMARY ---")
    total_funcs = 0
    dll_details = []
    if hasattr(pe, "DIRECTORY_ENTRY_IMPORT"):
        for entry in pe.DIRECTORY_ENTRY_IMPORT:
            dll_name = entry.dll.decode(errors="replace")
            funcs = []
            for imp in entry.imports:
                if imp.name:
                    funcs.append(imp.name.decode(errors="replace"))
                else:
                    funcs.append(f"Ordinal_{imp.ordinal}")
            total_funcs += len(funcs)
            lines.append(f"  {dll_name:<24} : {len(funcs)} imports")
            dll_details.append((dll_name, funcs))
    lines.append(f"TOTAL IMPORTS: {total_funcs} functions across {len(dll_details)} DLLs")
    lines.append("")

    lines.append("--- FULL IMPORT LIST ---")
    for dll_name, funcs in dll_details:
        lines.append(f"\n[{dll_name}] ({len(funcs)})")
        for f in sorted(funcs):
            lines.append(f"  - {f}")

    # Check if any .pdb or .map files exist in repo
    sym_files = []
    for root, _, files in os.walk("."):
        if ".git" in root:
            continue
        for f in files:
            if f.lower().endswith((".pdb", ".map")):
                sym_files.append(os.path.join(root, f))
    lines.append("\n--- SYMBOL FILES FOUND ---")
    if sym_files:
        for s in sym_files:
            lines.append(f"  - {s} ({os.path.getsize(s):,} bytes)")
    else:
        lines.append("  None yet (optional: add Neonix .pdb/.map later for Phase 1)")

    report = "\n".join(lines)
    print(report)
    with open("pe_audit_report.txt", "w", encoding="utf-8") as out:
        out.write(report + "\n")

if __name__ == "__main__":
    main()
