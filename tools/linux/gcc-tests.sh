#!/bin/sh
# Builds and runs the tests with g++ at every CPU level this machine has, as zig build test-all
# does with clang: one program per level, each with VECMATH_<LEVEL> and -march=native. Runs in the
# styx-gcc container (tools/linux/gcc.py), from the copy of the checkout in /work.
#
#   styx-gcc-tests                  debug builds (-O0 -g)
#   styx-gcc-tests -O2              any arguments replace -O0 -g and go to every g++ call,
#                                   e.g. -O2 -DVECMATH_FAST_TRIG=1
#
# Every build has -ffp-contract=off: gcc fuses multiply-adds across statements when optimising,
# and the library can't turn that off inside itself as it does for clang (gcc's optimize pragma
# stops every library function from inlining into code compiled without it). Without the flag the
# tests that compare bits with the scalar formulas fail at -O2; pass -ffp-contract=fast to see it.
#
# Programs go to build/gcc/test/test-<level>. Exit 0 = every level passed.
set -e
flags="${*:--O0 -g}"
cpu=$(grep -m1 '^flags' /proc/cpuinfo)
has() {
  for f in "$@"; do
    case " $cpu " in
      *" $f "*) ;;
      *) return 1 ;;
    esac
  done
}
levels="scalar v1"
if has ssse3 sse4_1 sse4_2 popcnt; then
  levels="$levels v2"
fi
if has avx; then
  levels="$levels avx"
fi
if has avx2 fma bmi1 bmi2 f16c movbe; then
  levels="$levels v3"
fi
if has avx512f avx512bw avx512cd avx512dq avx512vl; then
  levels="$levels v4"
fi

g++ --version | head -n 1
echo "flags: $flags"
# The bundled Catch2 sizes a static array from MINSIGSTKSZ, which glibc 2.34+ no longer defines as
# a constant; the tests don't need Catch's signal handler.
catch="-DCATCH_CONFIG_NO_POSIX_SIGNALS"
contract="-ffp-contract=off"
mkdir -p build/gcc/test
failed=""
for level in $levels; do
  macro="VECMATH_$(echo "$level" | tr a-z A-Z)"
  out="build/gcc/test/test-$level"
  echo "== $level: build"
  # shellcheck disable=SC2086 # flags is a list of arguments
  if ! g++ -std=c++17 -march=native -D"$macro"=1 $catch $contract $flags test/tests.cpp -o "$out"; then
    failed="$failed $level(build)"
    continue
  fi
  echo "== $level: run"
  if ! "$out"; then
    failed="$failed $level"
  fi
done
if [ -n "$failed" ]; then
  echo "FAILED:$failed"
  exit 1
fi
echo "all levels passed:$levels"
