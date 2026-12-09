#!/bin/sh
# Builds and runs the benchmarks with g++, as zig build bench-* does with clang: per SIMD level a
# program built for the level's oldest CPU and the scalar build for the same CPU, run one after
# another, then compare. Runs in the styx-gcc container (tools/linux/gcc.py), from the copy of the
# checkout in /work.
#
#   styx-gcc-bench bench-chains        the kernels (benchmarks/chains)
#   styx-gcc-bench bench-simd-paths    the operations (benchmarks/simd_paths)
#   styx-gcc-bench bench-mixed         the generated mixed programs (benchmarks/mixed)
#   styx-gcc-bench bench               all three, in that order (as zig build bench)
#   styx-gcc-bench bench-chains -O3    arguments after the step replace -O2 (default: -O2, as
#                                      zig's ReleaseFast compiles C++ with clang)
#
# The flags match zig's ReleaseFast C++ builds (-O2, NDEBUG, frame pointers kept, no stack
# protector) plus -ffp-contract=off, which the library needs with gcc (see gcc-tests.sh). The CPUs
# are gcc's names for the ones build.zig picks: x86-64, x86-64-v2, sandybridge, x86-64-v3,
# x86-64-v4. sandybridge gets -mtune=generic: its own tuning splits unaligned 32-byte accesses in
# two, the tuning build.zig removes from clang's sandybridge (slow_unaligned_mem_32).
#
# Programs and their output go to build/gcc/<step>/; the comparison is printed.
set -e
case "${1:-}" in
  bench-chains | bench-simd-paths | bench-mixed | bench) ;;
  *)
    echo "usage: styx-gcc-bench bench-chains | bench-simd-paths | bench-mixed | bench [g++ flags]" >&2
    exit 2
    ;;
esac
step=$1
shift
opt="${*:--O2}"
cpu=$(grep -m1 '^flags' /proc/cpuinfo)
has() {
  for f in "$@"; do
    case " $cpu " in
      *" $f "*) ;;
      *) return 1 ;;
    esac
  done
}
levels="v1"
skipped=""
if has ssse3 sse4_1 sse4_2 popcnt; then
  levels="$levels v2"
else
  skipped="$skipped v2 (this machine lacks its instructions)"
fi
if has avx; then
  levels="$levels avx"
else
  skipped="$skipped avx (this machine lacks its instructions)"
fi
if has avx2 fma bmi1 bmi2 f16c movbe; then
  levels="$levels v3"
else
  skipped="$skipped v3 (this machine lacks its instructions)"
fi
if has avx512f avx512bw avx512cd avx512dq avx512vl; then
  levels="$levels v4"
else
  skipped="$skipped v4 (this machine lacks its instructions)"
fi

# The -march (and -mtune) for a level, and the CPU name in the program names (zig's, so the files
# line up with build/clang/).
march() {
  case "$1" in
    v1) echo "-march=x86-64" ;;
    v2) echo "-march=x86-64-v2" ;;
    avx) echo "-march=sandybridge -mtune=generic" ;;
    v3) echo "-march=x86-64-v3" ;;
    v4) echo "-march=x86-64-v4" ;;
  esac
}
cpuname() {
  case "$1" in
    v1) echo "x86_64" ;;
    v2) echo "x86_64_v2" ;;
    avx) echo "sandybridge" ;;
    v3) echo "x86_64_v3" ;;
    v4) echo "x86_64_v4" ;;
  esac
}

gxx() {
  # shellcheck disable=SC2086 # the flags are lists of arguments
  g++ -std=c++17 $opt -DNDEBUG -fno-omit-frame-pointer -fno-stack-protector -ffp-contract=off "$@"
}

version=$(g++ -dumpfullversion)
title="g++ $version $opt. SIMD levels built for each level's oldest CPU, scalar code built for the same CPU as the level"
if [ -n "$skipped" ]; then
  title="$title; left out:$skipped"
fi

# bench <step> <prefix> <source> <title> [extra g++ flags...]
bench() {
  bstep=$1
  prefix=$2
  source=$3
  btitle=$4
  shift 4
  out="build/gcc/$bstep"
  mkdir -p "$out"
  gxx benchmarks/simd_paths/compare.cpp -o "$out/compare"
  files=""
  for level in $levels; do
    name="$prefix-$level-$(cpuname "$level")"
    sname="$prefix-scalar-$(cpuname "$level")"
    arch=$(march "$level")
    macro="VECMATH_$(echo "$level" | tr a-z A-Z)"
    echo "$bstep: $name, $sname: build" >&2
    # shellcheck disable=SC2086 # arch is a list of arguments
    gxx $arch -D"$macro"=1 "$@" "$source" -o "$out/$name" &
    # shellcheck disable=SC2086
    gxx $arch -DVECMATH_SCALAR=1 "$@" "$source" -o "$out/$sname" &
    files="$files $out/$name.txt $out/$sname.txt"
  done
  wait
  for level in $levels; do
    for name in "$prefix-$level-$(cpuname "$level")" "$prefix-scalar-$(cpuname "$level")"; do
      echo "$bstep: $name: running" >&2
      "$out/$name" >"$out/$name.txt"
    done
  done
  # shellcheck disable=SC2086 # files is a list of paths
  "$out/compare" $files --title "$btitle"
}

simd_paths() {
  bench bench-simd-paths bench benchmarks/simd_paths/simd_paths.cpp "$title"
}
mixed() {
  out="build/gcc/bench-mixed"
  mkdir -p "$out"
  gxx benchmarks/mixed/generate.cpp -o "$out/mixed-generate"
  "$out/mixed-generate" "$out/mixed_programs.inl"
  bench bench-mixed mixed benchmarks/mixed/mixed.cpp "Mixed programs. $title" -I"$out"
}
chains() {
  bench bench-chains chains benchmarks/chains/chains.cpp "Kernels. $title"
}

case "$step" in
  bench-chains) chains ;;
  bench-simd-paths) simd_paths ;;
  bench-mixed) mixed ;;
  bench)
    simd_paths
    mixed
    chains
    ;;
esac
