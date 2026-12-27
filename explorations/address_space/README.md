# address_space exploration

Which parts of the 128 TiB user address space are in use when a program starts, so that `os::reserve_at` (src/os/memory.h) can recommend a range that is free on Windows and Linux. The fixed-address plan restores regions at the address they were dumped from, which only works if that address is free in the new run.

- `main.cpp`: walks its own address space at start-up (VirtualQuery on Windows, /proc/self/maps on Linux) and prints a row of 128 one-TiB slots, `#` where anything is mapped. It prints where the executable, the stack, the C heap and an `os::reserve` landed, then tries `os::reserve_at` of 1 GiB at the middle of every slot and prints a second row, `#` where it was refused.

## Running

From the repo root:

```sh
python build.py explore address-space
python build.py explore address-space -Dcompiler=msvc
python tools/linux/linux.py explore -Dnames=address-space
```

One run shows one layout; address randomisation changes it every run, so run it many times and combine the rows. The Linux build through linux.py is a static executable at a fixed address (zig's default there); a position-independent build, like most Linux programs, was made with `zig c++ -std=c++17 -O1 -target x86_64-linux-gnu -fPIE -pie` and run in the styx-linux image.

---

## What it showed

2026-12-21, on the owner's machine: 100 runs each of the clang and MSVC builds on Windows 11, and 100 runs of the position-independent build on Linux 6.6 (WSL2, the styx-linux image, randomize_va_space 2). Slots are 1 TiB wide, numbered from 0; a slot is listed if anything was mapped in it in any run.

| system | slots in use in any run | what is there |
|---|---|---|
| Windows 11, clang and MSVC | 0, 1, 2, 127 | heaps, stacks and `os::reserve` below 3 TiB; the executable and system DLLs in the top TiB |
| Linux 6.6, position-independent | 85 to 100, 112 to 127 | the executable and its heap at 85 to 100 TiB; libraries, stacks and `os::reserve` (mmap) at 112 to 127 TiB |
| Linux 6.6, static (linux.py) | 0, 117, 127 | the executable at 16 MiB; the rest as above |

Every run's layout differed from the others, on both systems. `os::reserve_at` succeeded in the middle of every slot in every run, even in slots that held something, since none was full.

Slots 3 to 84 were free in every run on both systems. styx recommends 8 TiB to 64 TiB (0x0800'0000'0000 to 0x4000'0000'0000), which keeps a margin of 5 TiB above Windows' heaps and over 20 TiB below Linux's executables. A program that maps tens of TiB itself pushes Linux's mmap area down towards that range; restore code must still handle a refused address (the fixed-address plan, decision 0.2).
