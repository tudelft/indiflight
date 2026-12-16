#!/usr/bin/env python3
"""Decode the output of the CLI command `fault` with the ELF of the firmware that faulted.

    python3 support/scripts/decodeFault.py fault.txt obj/main/indiflight_STM32H743.elf
    python3 support/scripts/decodeFault.py - ELF < fault.txt

fault.txt is the text the CLI printed (copy it from the configurator's CLI tab or a terminal).
Prints the source line of pc and lr, and every stack word that looks like a return address
(a backtrace candidate list: some entries are stale values, read them from the top down).
See docs/FaultRecorder.md.
"""

import argparse
import re
import shutil
import subprocess
import sys


def code_address(v):
    # Thumb return addresses are odd; flash (H7 2 MB / F4/F7) and ITCM (FAST_CODE)
    if not v & 1:
        return False
    return 0x08000000 <= v < 0x08200000 or 0x00000100 <= v < 0x00010000


def addr2line(tool, elf, addrs):
    if not addrs:
        return {}
    out = subprocess.run([tool, "-f", "-i", "-C", "-p", "-e", elf] + ["0x%08x" % a for a in addrs],
                         capture_output=True, text=True, check=True).stdout
    # with -i an address can produce several lines ("(inlined by) ..."): group them
    res, lines, i = {}, out.splitlines(), 0
    for a in addrs:
        if i >= len(lines):
            break
        group = [lines[i]]
        i += 1
        while i < len(lines) and lines[i].lstrip().startswith("(inlined by)"):
            group.append(lines[i].strip())
            i += 1
        res[a] = group
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("text", help="CLI output of `fault`, - for stdin")
    ap.add_argument("elf", help="ELF of exactly the firmware build that faulted")
    ap.add_argument("--addr2line", default="arm-none-eabi-addr2line")
    args = ap.parse_args()

    tool = shutil.which(args.addr2line)
    if not tool:
        sys.exit(f"{args.addr2line} not found (arm-none-eabi toolchain, or tools/ of the build container)")

    text = sys.stdin.read() if args.text == "-" else open(args.text).read()

    for line in text.splitlines():
        if line.startswith("#"):
            print(line)

    # registers only from the record ("fault ..." lines), not from the "# NULL-read guard ... pc ... lr" line
    record = "\n".join(line for line in text.splitlines() if line.startswith("fault "))
    regs = dict((k, int(v, 16)) for k, v in re.findall(r"\b(pc|lr|sp|r\d+|cfsr|hfsr|mmfar|bfar|exc_return)\s+0x([0-9a-fA-F]+)", record))
    null_read = re.search(r"^# fault \d+: NULL read", text, re.M) is not None
    guard = re.search(r"NULL-read guard .*first at pc 0x([0-9a-fA-F]+) lr 0x([0-9a-fA-F]+)", text)
    stack = []
    for m in re.finditer(r"fault stack 0x([0-9a-fA-F]+):((?:\s+[0-9a-fA-F]{8})+)", text):
        base = int(m.group(1), 16)
        for k, w in enumerate(m.group(2).split()):
            stack.append((base + 4 * k, int(w, 16)))

    if "pc" not in regs and guard:
        # no record (a stored fault was kept instead of the NULL read): decode the guard's first pc/lr
        regs = {"pc": int(guard.group(1), 16), "lr": int(guard.group(2), 16)}
        null_read = True
    if "pc" not in regs:
        sys.exit("no 'fault pc' line found: paste the complete output of the CLI command `fault`")

    m = re.search(r"# firmware (\S+) (.+?) (\d\d:\d\d:\d\d)", text)
    if m:
        elf_bytes = open(args.elf, "rb").read()
        if m.group(1).encode() not in elf_bytes or m.group(3).encode() not in elf_bytes:
            print(f"\nWARNING: the ELF doesn't contain git revision {m.group(1)} / build time {m.group(3)}:"
                  " probably not the firmware that faulted, the lines below may be wrong\n")

    pc = regs["pc"]
    lr = regs.get("lr", 0)
    # pc is the faulting instruction (exact for precise faults); lr - 1 points into the call of the caller
    look = [pc & ~1]
    if code_address(lr):
        look.append((lr & ~1) - 2)
    cand = [(a, w) for a, w in stack if code_address(w)]
    look += [(w & ~1) - 2 for _, w in cand]
    res = addr2line(tool, args.elf, list(dict.fromkeys(look)))

    def show(label, a):
        print(f"{label:<22} 0x{a:08x}  {res.get(a, ['?'])[0]}")
        for extra in res.get(a, [])[1:]:
            print(" " * 36 + extra)

    print()
    if null_read:
        # the watchpoint fires after the read: the read is a few instructions before pc
        show("pc (after NULL read)", pc & ~1)
    else:
        show("pc (faulting instr.)", pc & ~1)
    if code_address(lr):
        show("lr (caller)", (lr & ~1) - 2)
    elif lr:
        print(f"{'lr':<22} 0x{lr:08x}  (not a code address: EXC_RETURN or a leaf function)")
    if cand:
        print("\nreturn address candidates on the stack (top = innermost, some may be stale):")
        for addr, w in cand:
            show(f"  [0x{addr:08x}]", (w & ~1) - 2)


if __name__ == "__main__":
    main()
