# Util: random numbers, timer, swap and CPU features

The util layer holds small tools the rest of styx and its users need: fast random number
generators (`styx::xor_shift`, `styx::split_mix`), a timer (`styx::timer`), `styx::util::swap`
and a struct that reads the CPU's features at run time (`cpuinfo`, in the global namespace).

Include `src/util/utils.h` or the single header `single_headers/styx_util.h`. The layer builds on
[types](../README.md#types) and [os](../os/README.md).

```cpp
#include "styx_util.h"
#include <cstdio>

using namespace styx;

int main() {
  timer::Timer     t;
  split_mix::Rng64 rng( 1 );

  fp64 sum = 0;
  for( int i = 0; i < 1000000; ++i ) {
    sum += rng.drand( -1, 1 );
  }
  printf( "mean %g in %g s\n", sum / 1000000, t.tick() );
}
```

## Random numbers

The generators are made to be fast and good enough for tests, simulations and games. They are
not for cryptography. There are two families with the same interface:

| Type | State (bytes) | Period | One `next()` gives |
|---|---|---|---|
| `xor_shift::Rng32` | 4 | 2^32 - 1 | 32 bits |
| `xor_shift::Rng64` | 8 | 2^64 - 1 | 64 bits |
| `split_mix::Rng32` | 8 | 2^64 | 32 bits |
| `split_mix::Rng64` | 8 | 2^64 | 64 bits |

Legend: state is the memory one generator takes, less is smaller; period is the number of calls
before the sequence repeats, more is better.

Each has these members, where `uintN` is `uint32` for an `Rng32` and `uint64` for an `Rng64`:

```cpp
explicit Rng( uintN seed );
void     reseed( uintN seed );
uintN    next();                          // the next random bits
fp32     frand();                         // in [0, 1), steps of 2^-24
fp64     drand();                         // in [0, 1), steps of 2^-53 (2^-32 from an Rng32)
fp32     frand( fp32 lower, fp32 upper ); // between lower and upper
fp64     drand( fp64 lower, fp64 upper );
```

Any seed will do, 0 too, and seeds next to each other (1, 2, 3) give unrelated numbers. With
bounds, rounding may give `upper` itself. The same seed gives the same numbers.

`split_mix` is as fast or faster wherever the compiler can work on several numbers at once, since
its state only counts. `xor_shift::Rng32` is the smallest, but never repeats a number within its
period, which 32 random bits would do now and then, and the lowest bits of `xor_shift`'s `next()`
are weaker than the others. `frand` and `drand` are led by the high bits.

```cpp
xor_shift::Rng32 rng( 7 );
const uint32     bits  = rng.next();
const fp32       angle = rng.frand( 0.0f, 6.28318f );
rng.reseed( 7 ); // the same numbers again
```

## Timer

```cpp
struct Timer {
  Timer();
  fp64  tick();
  fp64  s_freq; // seconds per tick of the clock
  int64 last;   // the tick count at construction or at the last tick()
};
```

`tick()` returns the seconds since construction or since the previous `tick()`. It uses the
[OS clock](../os/README.md#clock).

```cpp
timer::Timer t;
load();
const fp64 load_seconds = t.tick();
run();
const fp64 run_seconds = t.tick(); // since the previous tick, not since the start
```

## swap

```cpp
template <class T> void swap( T &a, T &b );
```

`util::swap` exchanges two values by moving them.

```cpp
int a = 1, b = 2;
util::swap( a, b ); // a is 2, b is 1
```

## CPU features

`cpuinfo` asks the CPU what it has when it is constructed. It is for reading at run time: styx
does not pick its own code by it, that is the
[CPU level](../vecmath/README.md#choosing-the-cpu-level), set when you compile.

Each feature is a `bool` member, false where it doesn't apply:

```cpp
// x86-64
MMX x64 ABM RDRAND BMI1 BMI2 ADX PREFETCHWT1
SSE SSE2 SSE3 SSSE3 SSE41 SSE42 SSE4a AES SHA
AVX XOP FMA3 FMA4 AVX2
AVX512F AVX512CD AVX512PF AVX512ER AVX512VL AVX512BW AVX512DQ AVX512IFMA AVX512VBMI
// ARM64
ARM64 NEON ARM_FMA ARM_FP16 ARM_DOTPROD ARM_I8MM ARM_BF16 ARM_SME ARM_SME2 ARM_SME_F64
```

The one number is `int ARM_SME_SVL`, the streaming vector length in bytes, 0 without SME.

A CPU's wide registers are of use only when the operating system saves them on a task switch. The
flags of AVX, AVX2, FMA and XOP are cleared when it doesn't save the AVX registers, and those of
AVX-512 when it doesn't save all that AVX-512 adds. On ARM64, NEON and FMA are always true; the
other ARM flags are read on macOS only and stay false elsewhere. `print_support()` prints every
flag of the machine's architecture.

```cpp
const cpuinfo cpu;
if( cpu.AVX2 && cpu.FMA3 ) {
  printf( "this CPU can run a V3 build\n" );
}
cpu.print_support();
```

## Files

| File | What it holds |
|---|---|
| `utils.h` | includes the three below, and `util::swap` |
| `random.h`, `.inl` | the random number generators |
| `timer.h`, `.inl` | `timer::Timer` |
| `cpuinfo..h` | the `cpuinfo` struct (the file name has two dots) |
