const std = @import("std");

// CPU level (see src/vecmath/vecmath.h): which instruction sets the SIMD code may use. Float
// types get the sse code from v1 up, double types the avx code from avx up; each level may use
// the instructions of the levels below it.
const Level = enum { scalar, v1, v2, avx, v3, v4 };
const all_levels = [_]Level{ .scalar, .v1, .v2, .avx, .v3, .v4 };

const cflags = [_][]const u8{
  "-Wc++11-extensions",
  "-std=c++17",
  "-g",
  // No -m<isa> flags: the CPU target (-Dcpu, default native) decides which instructions
  // are allowed. test-min-cpu builds every level for the oldest CPU it supports.
};

fn levelMacro(l: Level) []const u8 {
  return switch (l) {
    .scalar => "VECMATH_SCALAR",
    .v1 => "VECMATH_V1",
    .v2 => "VECMATH_V2",
    .avx => "VECMATH_AVX",
    .v3 => "VECMATH_V3",
    .v4 => "VECMATH_V4",
  };
}

// Whether the CPU has every instruction set the level uses.
fn cpuHasLevel(cpu: std.Target.Cpu, l: Level) bool {
  return switch (l) {
    .scalar => true,
    .v1 => cpu.has(.x86, .sse2),
    .v2 => cpu.hasAll(.x86, &.{ .sse4_2, .ssse3 }),
    .avx => cpu.has(.x86, .avx),
    .v3 => cpu.hasAll(.x86, &.{ .avx2, .fma }),
    .v4 => cpu.hasAll(.x86, &.{ .avx512f, .avx512bw, .avx512cd, .avx512dq, .avx512vl }),
  };
}

// The given target with its CPU replaced by the oldest one the level runs on.
fn minCpuTarget(b: *std.Build, base: std.Build.ResolvedTarget, l: Level) std.Build.ResolvedTarget {
  var q = base.query;
  q.cpu_arch = .x86_64;
  q.cpu_model = switch (l) {
    .scalar, .v1 => .baseline,
    .v2 => .{ .explicit = &std.Target.x86.cpu.x86_64_v2 },
    .avx => .{ .explicit = &std.Target.x86.cpu.sandybridge },
    .v3 => .{ .explicit = &std.Target.x86.cpu.x86_64_v3 },
    .v4 => .{ .explicit = &std.Target.x86.cpu.x86_64_v4 },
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
  level: Level,
  fast_trig: bool,
  fast_norm: bool,
) *std.Build.Step.Compile {
  const module = b.createModule(.{
    .target = target,
    .optimize = optimize,
    .link_libcpp = true
  });
  module.addCMacro(levelMacro(level), "1");
  if (fast_trig) {
    module.addCMacro("VECMATH_FAST_TRIG", "1");
  }
  if (fast_norm) {
    module.addCMacro("VECMATH_FAST_NORM", "1");
  }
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
  for (macros) |m| {
    module.addCMacro(m, "1");
  }
  module.addCSourceFile(.{
    .file = b.path(source),
    .flags = &.{ "-std=c++17" }
  });
  return b.addExecutable(.{
    .name = name,
    .root_module = module
  });
}

// Runs a release program from one source file once per CPU level, as part of the step.
fn addLevelRuns(
  b: *std.Build,
  step: *std.Build.Step,
  name: []const u8,
  target: std.Build.ResolvedTarget,
  source: []const u8,
  levels: []const Level,
  extra: []const []const u8,
) void {
  for (levels) |l| {
    var macros = std.ArrayList([]const u8).empty;
    macros.append(b.allocator, levelMacro(l)) catch @panic("OOM");
    macros.appendSlice(b.allocator, extra) catch @panic("OOM");
    const run = b.addRunArtifact(addProgram(b, b.fmt("{s}-{s}", .{ name, @tagName(l) }), target, source, macros.items));
    run.has_side_effects = true;
    step.dependOn(&run.step);
  }
}

pub fn build(b: *std.Build) void {
  const target = b.standardTargetOptions(.{});
  const optimize = b.standardOptimizeOption(.{});
  const level = b.option(Level, "level", "CPU level: scalar, v1, v2, avx, v3 or v4 (default v3)") orelse .v3;
  const fast_trig = b.option(bool, "fast-trig", "Fast trigonometry (VECMATH_FAST_TRIG) instead of quality (default false)") orelse false;
  const fast_norm = b.option(bool, "fast-norm", "Fast float norm / len (VECMATH_FAST_NORM) instead of exact (default false)") orelse false;

  // zig build / zig build test: one configuration, chosen by -Dlevel (and -Dfast-trig,
  // -Dfast-norm, which apply to every step).
  const cpp_binary = addTests(b, "test", target, optimize, level, fast_trig, fast_norm);
  b.installArtifact(cpp_binary);

  const run_tests = b.addRunArtifact(cpp_binary);
  const test_step = b.step("test", "Build and run the Catch tests");
  test_step.dependOn(&run_tests.step);

  // zig build test-all: every CPU level the target CPU has, built for the target CPU.
  // zig build test-min-cpu: every level, each built for the oldest CPU it runs on.
  const test_all = b.step("test-all", "Build and run the tests for every CPU level the target CPU has");
  const test_min_cpu = b.step("test-min-cpu", "Build and run the tests for every CPU level, each built for the oldest CPU it runs on");
  for (all_levels) |l| {
    if (cpuHasLevel(target.result.cpu, l)) {
      const name = b.fmt("test-{s}", .{@tagName(l)});
      test_all.dependOn(&b.addRunArtifact(addTests(b, name, target, optimize, l, fast_trig, fast_norm)).step);
    }
    const min_name = b.fmt("test-min-{s}", .{@tagName(l)});
    const min_exe = addTests(b, min_name, minCpuTarget(b, target, l), optimize, l, fast_trig, fast_norm);
    test_min_cpu.dependOn(&b.addRunArtifact(min_exe).step);
  }

  // zig build bench: every benchmark in benchmarks/. Each also has its own step.
  const bench_step = b.step("bench", "Run every benchmark in benchmarks/");

  // zig build bench-simd-paths: every SIMD code path, timed in release builds, then compared.
  // Each build times the float types' code and the double types' code of one CPU level: v3
  // (sse4, avx2; v2 when the CPU has no AVX2), avx (sse4 again, avx) and v1 (sse2; the double
  // types' code is scalar there) for the library CPU (-Dbench-cpu), and scalar for the scalar
  // CPU (-Dbench-scalar-cpu), so any path can be compared with scalar code built for any CPU,
  // e.g. sse4 against scalar code that may only use SSE4 too. compare keeps the first time of a
  // path (sse4 from v3) and takes the scalar times only from the scalar build. -Dbench-cpu
  // defaults to the target CPU (-Dcpu, default native), -Dbench-scalar-cpu to -Dbench-cpu. Paths
  // whose instructions the library CPU lacks (e.g. avx2 on x86_64_v2) are left out and named in
  // the title. A build for a CPU this machine doesn't have fails when it runs. The runs go one
  // after another so they don't compete for the CPU, and always run again (no cached results).
  const simd_paths_step = b.step("bench-simd-paths", "Benchmark every SIMD path (release builds) and compare them");
  const bench_cpu = b.option([]const u8, "bench-cpu", "bench-simd-paths: CPU for the SIMD levels' builds, e.g. x86_64_v2 (default: the target CPU)");
  const bench_scalar_cpu = b.option([]const u8, "bench-scalar-cpu", "bench-simd-paths: CPU for the scalar build (default: -Dbench-cpu)");
  const lib_target = benchTarget(b, target, bench_cpu);
  const scalar_target = benchTarget(b, target, bench_scalar_cpu orelse bench_cpu);
  const compare = b.addRunArtifact(addProgram(b, "bench-compare", target, "benchmarks/simd_paths/compare.cpp", &.{}));
  compare.has_side_effects = true;
  const lib_cpu = lib_target.result.cpu;
  var bench_levels = std.ArrayList(Level).empty;
  var skipped = std.ArrayList(u8).empty;
  if (cpuHasLevel(lib_cpu, .v3)) {
    bench_levels.append(b.allocator, .v3) catch @panic("OOM");
  } else {
    skipped.appendSlice(b.allocator, " avx2") catch @panic("OOM");
    if (cpuHasLevel(lib_cpu, .v2)) {
      bench_levels.append(b.allocator, .v2) catch @panic("OOM");
    } else {
      skipped.appendSlice(b.allocator, " sse4") catch @panic("OOM");
    }
  }
  if (cpuHasLevel(lib_cpu, .avx)) {
    bench_levels.append(b.allocator, .avx) catch @panic("OOM");
  } else {
    skipped.appendSlice(b.allocator, " avx") catch @panic("OOM");
  }
  bench_levels.append(b.allocator, .v1) catch @panic("OOM");
  compare.addArg("--title");
  compare.addArg(b.fmt("SIMD levels built for {s}, scalar code built for {s}{s}{s}", .{
    lib_cpu.model.name,
    scalar_target.result.cpu.model.name,
    if (skipped.items.len > 0) "; left out (CPU lacks their instructions):" else "",
    skipped.items,
  }));
  const BenchBuild = struct { level: Level, target: std.Build.ResolvedTarget };
  var bench_builds = std.ArrayList(BenchBuild).empty;
  for (bench_levels.items) |l| {
    bench_builds.append(b.allocator, .{ .level = l, .target = lib_target }) catch @panic("OOM");
  }
  bench_builds.append(b.allocator, .{ .level = .scalar, .target = scalar_target }) catch @panic("OOM");
  var previous: ?*std.Build.Step = null;
  for (bench_builds.items) |c| {
    var macros = std.ArrayList([]const u8).empty;
    macros.append(b.allocator, levelMacro(c.level)) catch @panic("OOM");
    if (fast_trig) {
      macros.append(b.allocator, "VECMATH_FAST_TRIG") catch @panic("OOM");
    }
    if (fast_norm) {
      macros.append(b.allocator, "VECMATH_FAST_NORM") catch @panic("OOM");
    }
    const name = b.fmt("bench-{s}", .{@tagName(c.level)});
    const exe = addProgram(b, name, c.target, "benchmarks/simd_paths/simd_paths.cpp", macros.items);
    const run = b.addRunArtifact(exe);
    run.has_side_effects = true;
    if (previous) |p| {
      run.step.dependOn(p);
    }
    previous = &run.step;
    if (c.level == .scalar) {
      compare.addArg("--scalar");
    }
    compare.addFileArg(run.captureStdOut(.{ .basename = b.fmt("{s}.txt", .{name}) }));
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

  // The exact checks below run once per CPU level that has different code for them: v3 (sse4,
  // avx2), avx (sse4, avx) and v1 (sse2; the double types' code is scalar there).
  const pair_levels = [_]Level{ .v3, .avx, .v1 };

  // zig build quat-rotate-exact: the SIMD quat rotate against the scalar formula, bit for bit
  // (explorations/quat_rotate).
  const rotate_exact_step = b.step("quat-rotate-exact", "SIMD quat rotate against the scalar formula in explorations/quat_rotate");
  addLevelRuns(b, rotate_exact_step, "quat-rotate-exact", target, "explorations/quat_rotate/exact.cpp", &pair_levels, &.{});

  // zig build mat3-inverse-exact: the SIMD mat3 inverse against the scalar formula, bit for bit
  // (explorations/mat3_inverse).
  const inverse3_exact_step = b.step("mat3-inverse-exact", "SIMD mat3 inverse against the scalar formula in explorations/mat3_inverse");
  addLevelRuns(b, inverse3_exact_step, "mat3-inverse-exact", target, "explorations/mat3_inverse/exact.cpp", &pair_levels, &.{});

  // zig build mat2-mul-vec-exact: the SIMD mat2 * vec2 and vec2 * mat2 against the scalar
  // formulas, bit for bit (explorations/mat2_mul_vec).
  const mul_vec2_step = b.step("mat2-mul-vec-exact", "SIMD mat2 * vec2 and vec2 * mat2 against the scalar formulas in explorations/mat2_mul_vec");
  addLevelRuns(b, mul_vec2_step, "mat2-mul-vec-exact", target, "explorations/mat2_mul_vec/exact.cpp", &pair_levels, &.{});

  // zig build mat2-add-exact: the SIMD mat2f / mat2 a + b, a - b, += and -= against the scalar
  // formulas, bit for bit (explorations/mat2_add).
  const mat2_add_step = b.step("mat2-add-exact", "SIMD mat2f / mat2 a + b, a - b, += and -= against the scalar formulas in explorations/mat2_add");
  addLevelRuns(b, mat2_add_step, "mat2-add-exact", target, "explorations/mat2_add/exact.cpp", &pair_levels, &.{});
  // zig build mat2-add-l1: mat2 a + b loop shapes with the data in L1 and at the bench size,
  // built for x86_64_v3 (explorations/mat2_add/l1.cpp).
  const mat2_add_l1 = b.addRunArtifact(addProgram(b, "mat2-add-l1", benchTarget(b, target, "x86_64_v3"), "explorations/mat2_add/l1.cpp", &.{}));
  mat2_add_l1.has_side_effects = true;
  b.step("mat2-add-l1", "mat2 a + b loop shapes in L1 and at the bench size in explorations/mat2_add").dependOn(&mat2_add_l1.step);

  // zig build mat3-mul-vec-exact: the SIMD mat3 * vec3 and vec3 * mat3 against the scalar
  // formulas, bit for bit (explorations/mat3_mul_vec).
  const mul_vec3_step = b.step("mat3-mul-vec-exact", "SIMD mat3 * vec3 and vec3 * mat3 against the scalar formulas in explorations/mat3_mul_vec");
  addLevelRuns(b, mul_vec3_step, "mat3-mul-vec-exact", target, "explorations/mat3_mul_vec/exact.cpp", &pair_levels, &.{});

  // zig build avx-vec3-dot-exact: the avx code's dot / len_sqr( vec3 ) against the scalar
  // formula, bit for bit, at the v3 (avx2) and avx levels (explorations/avx_vec3_dot).
  const avx_dot_step = b.step("avx-vec3-dot-exact", "avx / avx2 vec3 dot against the scalar formula in explorations/avx_vec3_dot");
  addLevelRuns(b, avx_dot_step, "avx-vec3-dot-exact", target, "explorations/avx_vec3_dot/exact.cpp", &.{ .v3, .avx }, &.{});

  // zig build avx-vec4-dot-exact: the avx code's dot, len_sqr, len and norm of vec4 and quat
  // against the scalar formulas, bit for bit, at the v3 (avx2) and avx levels
  // (explorations/avx_vec4_dot).
  const avx_dot4_step = b.step("avx-vec4-dot-exact", "avx / avx2 vec4 and quat dot, len and norm against the scalar formulas in explorations/avx_vec4_dot");
  addLevelRuns(b, avx_dot4_step, "avx-vec4-dot-exact", target, "explorations/avx_vec4_dot/exact.cpp", &.{ .v3, .avx }, &.{});

  // zig build sse4-dot-exact: the sse4 code's dot / len_sqr against _mm_dp_ps, bit for bit
  // (explorations/sse4_dot).
  const dot_exact = b.addRunArtifact(addProgram(b, "sse4-dot-exact", target, "explorations/sse4_dot/exact.cpp", &.{"VECMATH_V2"}));
  dot_exact.has_side_effects = true;
  b.step("sse4-dot-exact", "sse4 dot / len_sqr against _mm_dp_ps in explorations/sse4_dot").dependOn(&dot_exact.step);

  // zig build sse-norm-exact: the sse4 and sse2 code's norm of vec4f and quatf against the old
  // formula, bit for bit (levels v2 and v1). sse-norm-speed: dpps, sqrt_ps and sqrt_ss norms timed in one
  // executable, built for x86_64_v3 like the MSVC AVX2 build. Both in explorations/sse_norm.
  const sse_norm_step = b.step("sse-norm-exact", "sse4 / sse2 vec4f and quatf norm against the old formula in explorations/sse_norm");
  addLevelRuns(b, sse_norm_step, "sse-norm-exact", target, "explorations/sse_norm/exact.cpp", &.{ .v2, .v1 }, &.{});
  const sse_norm_speed = b.addRunArtifact(addProgram(b, "sse-norm-speed", benchTarget(b, target, "x86_64_v3"), "explorations/sse_norm/speed.cpp", &.{}));
  sse_norm_speed.has_side_effects = true;
  b.step("sse-norm-speed", "dpps, sqrt_ps and sqrt_ss norms timed in one executable in explorations/sse_norm").dependOn(&sse_norm_speed.step);

  // zig build fast-norm-accuracy: VECMATH_FAST_NORM's norm against the exact one on the sse4 and
  // sse2 code (levels v2 and v1). fast-norm-variants, fast-norm-soft-sqrt, fast-norm-divider: the
  // measurements behind it, built for x86_64_v3 (they use AVX2 and FMA). All in
  // explorations/fast_norm.
  const fast_norm_step = b.step("fast-norm-accuracy", "VECMATH_FAST_NORM norm against the exact one in explorations/fast_norm");
  addLevelRuns(b, fast_norm_step, "fast-norm-accuracy", target, "explorations/fast_norm/accuracy.cpp", &.{ .v2, .v1 }, &.{"VECMATH_FAST_NORM"});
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
