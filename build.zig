const std = @import("std");

// SIMD path for the float types (vec2f..mat4f) and for the double types (vec2..mat4).
const FloatSimd = enum { sse4, sse2, float };
const DoubleSimd = enum { avx2, avx, double };

const cflags = [_][]const u8{
  "-Wc++11-extensions",
  "-std=c++17",
  "-g",
  // No -m<isa> flags: the CPU target (-Dcpu, default native) decides which instructions
  // are allowed. test-min-cpu builds every path for the oldest CPU it supports.
};

fn floatMacro(s: FloatSimd) []const u8 {
  return switch (s) {
    .sse4 => "VECMATH_SSE4",
    .sse2 => "VECMATH_SSE2",
    .float => "VECMATH_FLOAT",
  };
}

fn doubleMacro(s: DoubleSimd) []const u8 {
  return switch (s) {
    .avx2 => "VECMATH_AVX2",
    .avx => "VECMATH_AVX",
    .double => "VECMATH_DOUBLE",
  };
}

// Oldest CPU each path runs on: 0 = baseline x86-64, 1 = x86-64-v2 (SSE4),
// 2 = Sandy Bridge (AVX), 3 = x86-64-v3 (AVX2).
fn floatLevel(s: FloatSimd) u2 {
  return switch (s) {
    .sse4 => 1,
    .sse2, .float => 0,
  };
}

fn doubleLevel(s: DoubleSimd) u2 {
  return switch (s) {
    .avx2 => 3,
    .avx => 2,
    .double => 0,
  };
}

// The given target with its CPU replaced by the oldest one at `level`.
fn minCpuTarget(b: *std.Build, base: std.Build.ResolvedTarget, level: u2) std.Build.ResolvedTarget {
  var q = base.query;
  q.cpu_arch = .x86_64;
  q.cpu_model = switch (level) {
    0 => .baseline,
    1 => .{ .explicit = &std.Target.x86.cpu.x86_64_v2 },
    2 => .{ .explicit = &std.Target.x86.cpu.sandybridge },
    3 => .{ .explicit = &std.Target.x86.cpu.x86_64_v3 },
  };
  q.cpu_features_add = .empty;
  q.cpu_features_sub = .empty;
  return b.resolveTargetQuery(q);
}

fn addTests(
  b: *std.Build,
  name: []const u8,
  target: std.Build.ResolvedTarget,
  optimize: std.builtin.OptimizeMode,
  fs: FloatSimd,
  ds: DoubleSimd,
  fast_trig: bool,
) *std.Build.Step.Compile {
  const module = b.createModule(.{
    .target = target,
    .optimize = optimize,
    .link_libcpp = true
  });
  module.addCMacro(floatMacro(fs), "1");
  module.addCMacro(doubleMacro(ds), "1");
  if (fast_trig) module.addCMacro("VECMATH_FAST_TRIG", "1");
  module.addCSourceFile(.{
    .file = b.path("test/tests.cpp"),
    .flags = &cflags
  });
  return b.addExecutable(.{
    .name = name,
    .root_module = module
  });
}

// A release program from one source file (benchmarks and explorations), with the given macros.
fn addProgram(
  b: *std.Build,
  name: []const u8,
  target: std.Build.ResolvedTarget,
  source: []const u8,
  macros: []const []const u8,
) *std.Build.Step.Compile {
  const module = b.createModule(.{
    .target = target,
    .optimize = .ReleaseFast,
    .link_libcpp = true
  });
  for (macros) |m| module.addCMacro(m, "1");
  module.addCSourceFile(.{
    .file = b.path(source),
    .flags = &.{ "-std=c++17" }
  });
  return b.addExecutable(.{
    .name = name,
    .root_module = module
  });
}

pub fn build(b: *std.Build) void {
  const target = b.standardTargetOptions(.{});
  const optimize = b.standardOptimizeOption(.{});
  const float_simd = b.option(FloatSimd, "float", "SIMD path for the float types (default sse4)") orelse .sse4;
  const double_simd = b.option(DoubleSimd, "double", "SIMD path for the double types (default avx2)") orelse .avx2;
  const fast_trig = b.option(bool, "fast-trig", "Fast trigonometry (VECMATH_FAST_TRIG) instead of quality (default false)") orelse false;

  // zig build / zig build test: one configuration, chosen by -Dfloat / -Ddouble (and -Dfast-trig,
  // which applies to every step).
  const cpp_binary = addTests(b, "test", target, optimize, float_simd, double_simd, fast_trig);
  b.installArtifact(cpp_binary);

  const run_tests = b.addRunArtifact(cpp_binary);
  const test_step = b.step("test", "Build and run the Catch tests");
  test_step.dependOn(&run_tests.step);

  // zig build test-all: every float path x every double path, for the target CPU.
  // zig build test-min-cpu: the same, each built for the oldest CPU its paths support.
  const test_all = b.step("test-all", "Build and run the tests for every SIMD combination");
  const test_min_cpu = b.step("test-min-cpu", "Like test-all, each combination built for the oldest CPU it supports");
  for ([_]FloatSimd{ .sse4, .sse2, .float }) |fs| {
    for ([_]DoubleSimd{ .avx2, .avx, .double }) |ds| {
      const name = b.fmt("test-{s}-{s}", .{ @tagName(fs), @tagName(ds) });
      test_all.dependOn(&b.addRunArtifact(addTests(b, name, target, optimize, fs, ds, fast_trig)).step);

      const level = @max(floatLevel(fs), doubleLevel(ds));
      const min_name = b.fmt("test-min-{s}-{s}", .{ @tagName(fs), @tagName(ds) });
      const min_exe = addTests(b, min_name, minCpuTarget(b, target, level), optimize, fs, ds, fast_trig);
      test_min_cpu.dependOn(&b.addRunArtifact(min_exe).step);
    }
  }

  // zig build bench: every benchmark in benchmarks/. Each also has its own step.
  const bench_step = b.step("bench", "Run every benchmark in benchmarks/");

  // zig build bench-simd-paths: every SIMD path, timed in release builds for the target CPU, then compared.
  // Three builds cover all six paths (each build times one float and one double path). They run
  // one after another so they don't compete for the CPU, and always run again (no cached results).
  const simd_paths_step = b.step("bench-simd-paths", "Benchmark every SIMD path (release builds) and compare them");
  const compare = b.addRunArtifact(addProgram(b, "bench-compare", target, "benchmarks/simd_paths/compare.cpp", &.{}));
  compare.has_side_effects = true;
  const bench_combos = [_][2][]const u8{
    .{ "sse4", "avx2" },
    .{ "sse2", "avx" },
    .{ "float", "double" },
  };
  var previous: ?*std.Build.Step = null;
  for (bench_combos) |c| {
    var macros = std.ArrayList([]const u8).empty;
    macros.append(b.allocator, floatMacro(std.meta.stringToEnum(FloatSimd, c[0]).?)) catch @panic("OOM");
    macros.append(b.allocator, doubleMacro(std.meta.stringToEnum(DoubleSimd, c[1]).?)) catch @panic("OOM");
    if (fast_trig) macros.append(b.allocator, "VECMATH_FAST_TRIG") catch @panic("OOM");
    const exe = addProgram(b, b.fmt("bench-{s}-{s}", .{ c[0], c[1] }), target, "benchmarks/simd_paths/simd_paths.cpp", macros.items);
    const run = b.addRunArtifact(exe);
    run.has_side_effects = true;
    if (previous) |p| run.step.dependOn(p);
    previous = &run.step;
    compare.addFileArg(run.captureStdOut(.{ .basename = b.fmt("{s}-{s}.txt", .{ c[0], c[1] }) }));
  }
  simd_paths_step.dependOn(&compare.step);
  bench_step.dependOn(simd_paths_step);

  // Explorations (explorations/), one step per program.
  // zig build sincos-bench / sincos-accuracy: the sin/cos explorations (explorations/sincos).
  const sincos_bench = b.addRunArtifact(addProgram(b, "sincos-bench", target, "explorations/sincos/sincos_bench.cpp", &.{}));
  sincos_bench.has_side_effects = true;
  b.step("sincos-bench", "Speed of the sin/cos variants in explorations/sincos").dependOn(&sincos_bench.step);
  const sincos_accuracy = b.addRunArtifact(addProgram(b, "sincos-accuracy", target, "explorations/sincos/accuracy.cpp", &.{}));
  sincos_accuracy.has_side_effects = true;
  b.step("sincos-accuracy", "Accuracy of the sin/cos variants in explorations/sincos").dependOn(&sincos_accuracy.step);
}
