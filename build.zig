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
  fast_norm: bool,
) *std.Build.Step.Compile {
  const module = b.createModule(.{
    .target = target,
    .optimize = optimize,
    .link_libcpp = true
  });
  module.addCMacro(floatMacro(fs), "1");
  module.addCMacro(doubleMacro(ds), "1");
  if (fast_trig) module.addCMacro("VECMATH_FAST_TRIG", "1");
  if (fast_norm) module.addCMacro("VECMATH_FAST_NORM", "1");
  module.addCSourceFile(.{
    .file = b.path("test/tests.cpp"),
    .flags = &cflags
  });
  return b.addExecutable(.{
    .name = name,
    .root_module = module
  });
}

// The given target with its CPU replaced by the named one ("native", "baseline" or a zig CPU
// name such as x86_64_v2), or unchanged when no name is given.
fn benchTarget(b: *std.Build, base: std.Build.ResolvedTarget, cpu: ?[]const u8) std.Build.ResolvedTarget {
  const name = cpu orelse return base;
  var q = base.query;
  q.cpu_arch = .x86_64;
  if (std.mem.eql(u8, name, "native")) {
    q.cpu_model = .native;
  } else if (std.mem.eql(u8, name, "baseline")) {
    q.cpu_model = .baseline;
  } else {
    const model = std.Target.Cpu.Arch.parseCpuModel(.x86_64, name) orelse
      std.debug.panic("unknown CPU '{s}' (see zig targets for the x86_64 CPU names)", .{name});
    q.cpu_model = .{ .explicit = model };
  }
  q.cpu_features_add = .empty;
  q.cpu_features_sub = .empty;
  return b.resolveTargetQuery(q);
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
  const fast_norm = b.option(bool, "fast-norm", "Fast float norm / len (VECMATH_FAST_NORM) instead of exact (default false)") orelse false;

  // zig build / zig build test: one configuration, chosen by -Dfloat / -Ddouble (and -Dfast-trig,
  // -Dfast-norm, which apply to every step).
  const cpp_binary = addTests(b, "test", target, optimize, float_simd, double_simd, fast_trig, fast_norm);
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
      test_all.dependOn(&b.addRunArtifact(addTests(b, name, target, optimize, fs, ds, fast_trig, fast_norm)).step);

      const level = @max(floatLevel(fs), doubleLevel(ds));
      const min_name = b.fmt("test-min-{s}-{s}", .{ @tagName(fs), @tagName(ds) });
      const min_exe = addTests(b, min_name, minCpuTarget(b, target, level), optimize, fs, ds, fast_trig, fast_norm);
      test_min_cpu.dependOn(&b.addRunArtifact(min_exe).step);
    }
  }

  // zig build bench: every benchmark in benchmarks/. Each also has its own step.
  const bench_step = b.step("bench", "Run every benchmark in benchmarks/");

  // zig build bench-simd-paths: every SIMD path, timed in release builds, then compared.
  // Three builds cover all six paths (each build times one float and one double path): sse4 +
  // avx2 and sse2 + avx for the library CPU (-Dbench-cpu), float + double (the scalar code) for the
  // scalar CPU (-Dbench-scalar-cpu), so any pair can be compared, e.g. sse4 against scalar code
  // that may only use SSE4 too. -Dbench-cpu defaults to the target CPU (-Dcpu, default native),
  // -Dbench-scalar-cpu to -Dbench-cpu. Paths whose instructions the library CPU lacks (e.g. avx2
  // on x86_64_v2) are left out and named in the title. A build for a CPU this machine doesn't
  // have fails when it runs. The runs go one after another so they don't compete for the CPU,
  // and always run again (no cached results).
  const simd_paths_step = b.step("bench-simd-paths", "Benchmark every SIMD path (release builds) and compare them");
  const bench_cpu = b.option([]const u8, "bench-cpu", "bench-simd-paths: CPU for the SIMD paths' builds, e.g. x86_64_v2 (default: the target CPU)");
  const bench_scalar_cpu = b.option([]const u8, "bench-scalar-cpu", "bench-simd-paths: CPU for the scalar build (default: -Dbench-cpu)");
  const lib_target = benchTarget(b, target, bench_cpu);
  const scalar_target = benchTarget(b, target, bench_scalar_cpu orelse bench_cpu);
  const compare = b.addRunArtifact(addProgram(b, "bench-compare", target, "benchmarks/simd_paths/compare.cpp", &.{}));
  compare.has_side_effects = true;
  // The SIMD paths the library CPU can build, paired into as few builds as possible. When one
  // family has no path left, its scalar code fills the build; compare skips those times.
  const lib_cpu = lib_target.result.cpu;
  var float_paths = std.ArrayList(FloatSimd).empty;
  var double_paths = std.ArrayList(DoubleSimd).empty;
  var skipped = std.ArrayList(u8).empty;
  if (lib_cpu.has(.x86, .sse4_1)) float_paths.append(b.allocator, .sse4) catch @panic("OOM") else skipped.appendSlice(b.allocator, " sse4") catch @panic("OOM");
  float_paths.append(b.allocator, .sse2) catch @panic("OOM");
  if (lib_cpu.has(.x86, .avx2)) double_paths.append(b.allocator, .avx2) catch @panic("OOM") else skipped.appendSlice(b.allocator, " avx2") catch @panic("OOM");
  if (lib_cpu.has(.x86, .avx)) double_paths.append(b.allocator, .avx) catch @panic("OOM") else skipped.appendSlice(b.allocator, " avx") catch @panic("OOM");
  compare.addArg("--title");
  compare.addArg(b.fmt("SIMD paths built for {s}, scalar code built for {s}{s}{s}", .{
    lib_cpu.model.name,
    scalar_target.result.cpu.model.name,
    if (skipped.items.len > 0) "; left out (CPU lacks their instructions):" else "",
    skipped.items,
  }));
  const BenchBuild = struct { fs: FloatSimd, ds: DoubleSimd, target: std.Build.ResolvedTarget };
  var bench_builds = std.ArrayList(BenchBuild).empty;
  const lib_count = @max(float_paths.items.len, double_paths.items.len);
  for (0..lib_count) |i| {
    bench_builds.append(b.allocator, .{
      .fs = if (i < float_paths.items.len) float_paths.items[i] else .float,
      .ds = if (i < double_paths.items.len) double_paths.items[i] else .double,
      .target = lib_target,
    }) catch @panic("OOM");
  }
  bench_builds.append(b.allocator, .{ .fs = .float, .ds = .double, .target = scalar_target }) catch @panic("OOM");
  var previous: ?*std.Build.Step = null;
  for (bench_builds.items, 0..) |c, i| {
    var macros = std.ArrayList([]const u8).empty;
    macros.append(b.allocator, floatMacro(c.fs)) catch @panic("OOM");
    macros.append(b.allocator, doubleMacro(c.ds)) catch @panic("OOM");
    if (fast_trig) macros.append(b.allocator, "VECMATH_FAST_TRIG") catch @panic("OOM");
    if (fast_norm) macros.append(b.allocator, "VECMATH_FAST_NORM") catch @panic("OOM");
    const name = b.fmt("bench-{s}-{s}", .{ @tagName(c.fs), @tagName(c.ds) });
    const exe = addProgram(b, b.fmt("{s}-{d}", .{ name, i }), c.target, "benchmarks/simd_paths/simd_paths.cpp", macros.items);
    const run = b.addRunArtifact(exe);
    run.has_side_effects = true;
    if (previous) |p| run.step.dependOn(p);
    previous = &run.step;
    // The last build is the scalar one.
    if (i + 1 == bench_builds.items.len) compare.addArg("--scalar");
    compare.addFileArg(run.captureStdOut(.{ .basename = b.fmt("{s}-{d}.txt", .{ name, i }) }));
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

  // zig build mat4-inverse-accuracy: accuracy of the mat4 inverse variants (explorations/mat4_inverse).
  const inverse_accuracy = b.addRunArtifact(addProgram(b, "mat4-inverse-accuracy", target, "explorations/mat4_inverse/accuracy.cpp", &.{}));
  inverse_accuracy.has_side_effects = true;
  b.step("mat4-inverse-accuracy", "Accuracy of the mat4 inverse variants in explorations/mat4_inverse").dependOn(&inverse_accuracy.step);

  // zig build mat4-determinant-accuracy: accuracy of the mat4 determinant variants (explorations/mat4_determinant).
  const determinant_accuracy = b.addRunArtifact(addProgram(b, "mat4-determinant-accuracy", target, "explorations/mat4_determinant/accuracy.cpp", &.{}));
  determinant_accuracy.has_side_effects = true;
  b.step("mat4-determinant-accuracy", "Accuracy of the mat4 determinant variants in explorations/mat4_determinant").dependOn(&determinant_accuracy.step);

  // zig build quat-rotate-exact: the SIMD quat rotate against the scalar formula, bit for bit, on
  // the sse4 + avx2 and sse2 + avx paths (explorations/quat_rotate).
  const rotate_exact_step = b.step("quat-rotate-exact", "SIMD quat rotate against the scalar formula in explorations/quat_rotate");
  const rotate_exact_v3 = b.addRunArtifact(addProgram(b, "quat-rotate-exact-sse4-avx2", target, "explorations/quat_rotate/exact.cpp", &.{ "VECMATH_SSE4", "VECMATH_AVX2" }));
  rotate_exact_v3.has_side_effects = true;
  rotate_exact_step.dependOn(&rotate_exact_v3.step);
  const rotate_exact_v1 = b.addRunArtifact(addProgram(b, "quat-rotate-exact-sse2-avx", target, "explorations/quat_rotate/exact.cpp", &.{ "VECMATH_SSE2", "VECMATH_AVX" }));
  rotate_exact_v1.has_side_effects = true;
  rotate_exact_step.dependOn(&rotate_exact_v1.step);

  // zig build mat3-inverse-exact: the SIMD mat3 inverse against the scalar formula, bit for bit, on
  // the sse4 + avx2 and sse2 + avx paths (explorations/mat3_inverse).
  const inverse3_exact_step = b.step("mat3-inverse-exact", "SIMD mat3 inverse against the scalar formula in explorations/mat3_inverse");
  const inverse3_exact_v3 = b.addRunArtifact(addProgram(b, "mat3-inverse-exact-sse4-avx2", target, "explorations/mat3_inverse/exact.cpp", &.{ "VECMATH_SSE4", "VECMATH_AVX2" }));
  inverse3_exact_v3.has_side_effects = true;
  inverse3_exact_step.dependOn(&inverse3_exact_v3.step);
  const inverse3_exact_v1 = b.addRunArtifact(addProgram(b, "mat3-inverse-exact-sse2-avx", target, "explorations/mat3_inverse/exact.cpp", &.{ "VECMATH_SSE2", "VECMATH_AVX" }));
  inverse3_exact_v1.has_side_effects = true;
  inverse3_exact_step.dependOn(&inverse3_exact_v1.step);

  // zig build mat2-mul-vec-exact: the SIMD mat2 * vec2 and vec2 * mat2 against the scalar
  // formulas, bit for bit, on the sse4 + avx2 and sse2 + avx paths (explorations/mat2_mul_vec).
  const mul_vec2_step = b.step("mat2-mul-vec-exact", "SIMD mat2 * vec2 and vec2 * mat2 against the scalar formulas in explorations/mat2_mul_vec");
  const mul_vec2_v3 = b.addRunArtifact(addProgram(b, "mat2-mul-vec-exact-sse4-avx2", target, "explorations/mat2_mul_vec/exact.cpp", &.{ "VECMATH_SSE4", "VECMATH_AVX2" }));
  mul_vec2_v3.has_side_effects = true;
  mul_vec2_step.dependOn(&mul_vec2_v3.step);
  const mul_vec2_v1 = b.addRunArtifact(addProgram(b, "mat2-mul-vec-exact-sse2-avx", target, "explorations/mat2_mul_vec/exact.cpp", &.{ "VECMATH_SSE2", "VECMATH_AVX" }));
  mul_vec2_v1.has_side_effects = true;
  mul_vec2_step.dependOn(&mul_vec2_v1.step);

  // zig build mat2-add-exact: the SIMD mat2f / mat2 a + b, a - b, += and -= against the scalar
  // formulas, bit for bit, on the sse4 + avx2 and sse2 + avx paths (explorations/mat2_add).
  const mat2_add_step = b.step("mat2-add-exact", "SIMD mat2f / mat2 a + b, a - b, += and -= against the scalar formulas in explorations/mat2_add");
  const mat2_add_v2 = b.addRunArtifact(addProgram(b, "mat2-add-exact-sse4-avx2", target, "explorations/mat2_add/exact.cpp", &.{ "VECMATH_SSE4", "VECMATH_AVX2" }));
  mat2_add_v2.has_side_effects = true;
  mat2_add_step.dependOn(&mat2_add_v2.step);
  const mat2_add_v1 = b.addRunArtifact(addProgram(b, "mat2-add-exact-sse2-avx", target, "explorations/mat2_add/exact.cpp", &.{ "VECMATH_SSE2", "VECMATH_AVX" }));
  mat2_add_v1.has_side_effects = true;
  mat2_add_step.dependOn(&mat2_add_v1.step);
  // zig build mat2-add-l1: mat2 a + b loop shapes with the data in L1 and at the bench size,
  // built for x86_64_v3 (explorations/mat2_add/l1.cpp).
  const mat2_add_l1 = b.addRunArtifact(addProgram(b, "mat2-add-l1", benchTarget(b, target, "x86_64_v3"), "explorations/mat2_add/l1.cpp", &.{}));
  mat2_add_l1.has_side_effects = true;
  b.step("mat2-add-l1", "mat2 a + b loop shapes in L1 and at the bench size in explorations/mat2_add").dependOn(&mat2_add_l1.step);

  // zig build mat3-mul-vec-exact: the SIMD mat3 * vec3 and vec3 * mat3 against the scalar
  // formulas, bit for bit, on the sse4 + avx2 and sse2 + avx paths (explorations/mat3_mul_vec).
  const mul_vec3_step = b.step("mat3-mul-vec-exact", "SIMD mat3 * vec3 and vec3 * mat3 against the scalar formulas in explorations/mat3_mul_vec");
  const mul_vec3_v3 = b.addRunArtifact(addProgram(b, "mat3-mul-vec-exact-sse4-avx2", target, "explorations/mat3_mul_vec/exact.cpp", &.{ "VECMATH_SSE4", "VECMATH_AVX2" }));
  mul_vec3_v3.has_side_effects = true;
  mul_vec3_step.dependOn(&mul_vec3_v3.step);
  const mul_vec3_v1 = b.addRunArtifact(addProgram(b, "mat3-mul-vec-exact-sse2-avx", target, "explorations/mat3_mul_vec/exact.cpp", &.{ "VECMATH_SSE2", "VECMATH_AVX" }));
  mul_vec3_v1.has_side_effects = true;
  mul_vec3_step.dependOn(&mul_vec3_v1.step);

  // zig build avx-vec3-dot-exact: the avx / avx2 path's dot / len_sqr( vec3 ) against the scalar
  // formula, bit for bit (explorations/avx_vec3_dot).
  const avx_dot_step = b.step("avx-vec3-dot-exact", "avx / avx2 vec3 dot against the scalar formula in explorations/avx_vec3_dot");
  const avx_dot_v3 = b.addRunArtifact(addProgram(b, "avx-vec3-dot-exact-avx2", target, "explorations/avx_vec3_dot/exact.cpp", &.{ "VECMATH_SSE4", "VECMATH_AVX2" }));
  avx_dot_v3.has_side_effects = true;
  avx_dot_step.dependOn(&avx_dot_v3.step);
  const avx_dot_v1 = b.addRunArtifact(addProgram(b, "avx-vec3-dot-exact-avx", target, "explorations/avx_vec3_dot/exact.cpp", &.{ "VECMATH_SSE4", "VECMATH_AVX" }));
  avx_dot_v1.has_side_effects = true;
  avx_dot_step.dependOn(&avx_dot_v1.step);

  // zig build avx-vec4-dot-exact: the avx / avx2 path's dot, len_sqr, len and norm of vec4 and
  // quat against the scalar formulas, bit for bit (explorations/avx_vec4_dot).
  const avx_dot4_step = b.step("avx-vec4-dot-exact", "avx / avx2 vec4 and quat dot, len and norm against the scalar formulas in explorations/avx_vec4_dot");
  const avx_dot4_v3 = b.addRunArtifact(addProgram(b, "avx-vec4-dot-exact-avx2", target, "explorations/avx_vec4_dot/exact.cpp", &.{ "VECMATH_SSE4", "VECMATH_AVX2" }));
  avx_dot4_v3.has_side_effects = true;
  avx_dot4_step.dependOn(&avx_dot4_v3.step);
  const avx_dot4_v1 = b.addRunArtifact(addProgram(b, "avx-vec4-dot-exact-avx", target, "explorations/avx_vec4_dot/exact.cpp", &.{ "VECMATH_SSE4", "VECMATH_AVX" }));
  avx_dot4_v1.has_side_effects = true;
  avx_dot4_step.dependOn(&avx_dot4_v1.step);

  // zig build sse4-dot-exact: the sse4 path's dot / len_sqr against _mm_dp_ps, bit for bit
  // (explorations/sse4_dot).
  const dot_exact = b.addRunArtifact(addProgram(b, "sse4-dot-exact", target, "explorations/sse4_dot/exact.cpp", &.{ "VECMATH_SSE4", "VECMATH_DOUBLE" }));
  dot_exact.has_side_effects = true;
  b.step("sse4-dot-exact", "sse4 dot / len_sqr against _mm_dp_ps in explorations/sse4_dot").dependOn(&dot_exact.step);

  // zig build sse-norm-exact: the sse4 and sse2 paths' norm of vec4f and quatf against the old
  // formula, bit for bit. sse-norm-speed: dpps, sqrt_ps and sqrt_ss norms timed in one
  // executable, built for x86_64_v3 like the MSVC AVX2 build. Both in explorations/sse_norm.
  const sse_norm_step = b.step("sse-norm-exact", "sse4 / sse2 vec4f and quatf norm against the old formula in explorations/sse_norm");
  const sse_norm_v2 = b.addRunArtifact(addProgram(b, "sse-norm-exact-sse4", target, "explorations/sse_norm/exact.cpp", &.{ "VECMATH_SSE4", "VECMATH_DOUBLE" }));
  sse_norm_v2.has_side_effects = true;
  sse_norm_step.dependOn(&sse_norm_v2.step);
  const sse_norm_v1 = b.addRunArtifact(addProgram(b, "sse-norm-exact-sse2", target, "explorations/sse_norm/exact.cpp", &.{ "VECMATH_SSE2", "VECMATH_DOUBLE" }));
  sse_norm_v1.has_side_effects = true;
  sse_norm_step.dependOn(&sse_norm_v1.step);
  const sse_norm_speed = b.addRunArtifact(addProgram(b, "sse-norm-speed", benchTarget(b, target, "x86_64_v3"), "explorations/sse_norm/speed.cpp", &.{}));
  sse_norm_speed.has_side_effects = true;
  b.step("sse-norm-speed", "dpps, sqrt_ps and sqrt_ss norms timed in one executable in explorations/sse_norm").dependOn(&sse_norm_speed.step);

  // zig build fast-norm-accuracy: VECMATH_FAST_NORM's norm against the exact one on the sse4 and
  // sse2 paths. fast-norm-variants, fast-norm-soft-sqrt, fast-norm-divider: the measurements
  // behind it, built for x86_64_v3 (they use AVX2 and FMA). All in explorations/fast_norm.
  const fast_norm_step = b.step("fast-norm-accuracy", "VECMATH_FAST_NORM norm against the exact one in explorations/fast_norm");
  const fast_norm_v2 = b.addRunArtifact(addProgram(b, "fast-norm-accuracy-sse4", target, "explorations/fast_norm/accuracy.cpp", &.{ "VECMATH_SSE4", "VECMATH_DOUBLE", "VECMATH_FAST_NORM" }));
  fast_norm_v2.has_side_effects = true;
  fast_norm_step.dependOn(&fast_norm_v2.step);
  const fast_norm_v1 = b.addRunArtifact(addProgram(b, "fast-norm-accuracy-sse2", target, "explorations/fast_norm/accuracy.cpp", &.{ "VECMATH_SSE2", "VECMATH_DOUBLE", "VECMATH_FAST_NORM" }));
  fast_norm_v1.has_side_effects = true;
  fast_norm_step.dependOn(&fast_norm_v1.step);
  const v3_target = benchTarget(b, target, "x86_64_v3");
  const fast_norm_programs = [_][2][]const u8{
    .{ "fast-norm-variants", "Precision and speed of the norm variants in explorations/fast_norm" },
    .{ "fast-norm-soft-sqrt", "Divider-free exact sqrt in explorations/fast_norm" },
    .{ "fast-norm-divider", "Throughput and latency of sqrt, div and rsqrt in explorations/fast_norm" },
  };
  const fast_norm_sources = [_][]const u8{ "variants.cpp", "soft_sqrt.cpp", "divider.cpp" };
  for (fast_norm_programs, fast_norm_sources) |p, src| {
    const run = b.addRunArtifact(addProgram(b, p[0], v3_target, b.fmt("explorations/fast_norm/{s}", .{src}), &.{}));
    run.has_side_effects = true;
    b.step(p[0], p[1]).dependOn(&run.step);
  }
}
