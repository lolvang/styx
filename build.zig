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
  fast_trig: ?bool,
  fast_norm: ?bool,
  fast_simd: bool,
) *std.Build.Step.Compile {
  const module = b.createModule(.{
    .target = target,
    .optimize = optimize,
    .link_libcpp = true
  });
  module.addCMacro(levelMacro(level), "1");
  if (fast_trig) |on| {
    module.addCMacro("VECMATH_FAST_TRIG", if (on) "1" else "0");
  }
  if (fast_norm) |on| {
    module.addCMacro("VECMATH_FAST_NORM", if (on) "1" else "0");
  }
  if (fast_simd) {
    module.addCMacro("VECMATH_FAST_SIMD", "1");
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
    // "NAME=VALUE" or "NAME" (value 1)
    if (std.mem.indexOfScalar(u8, m, '=')) |i| {
      module.addCMacro(m[0..i], m[i + 1 ..]);
    } else {
      module.addCMacro(m, "1");
    }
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

// One SIMD level's build and the scalar build it is compared with (zig build bench-*).
const BenchPair = struct {
  level: Level,
  level_target: std.Build.ResolvedTarget,
  scalar_target: std.Build.ResolvedTarget,
};

// A benchmark built per level and scalar: its program name prefix, source, extra include
// directory and the title of its comparison.
const BenchSpec = struct {
  prefix: []const u8,
  source: []const u8,
  include: ?std.Build.LazyPath,
  title: []const u8,
};

// Runs of a benchmark for every pair, one after another, then compare. Programs are built once
// per (prefix, level, CPU) and shared by the chains that run them; within a chain a scalar build
// shared by several levels runs once.
const BenchChains = struct {
  b: *std.Build,
  compare: *std.Build.Step.Compile,
  pairs: []const BenchPair,
  macros: []const []const u8,
  optimize: std.builtin.OptimizeMode,
  exes: std.StringHashMap(*std.Build.Step.Compile),

  fn exe(self: *BenchChains, spec: BenchSpec, name: []const u8, l: Level, t: std.Build.ResolvedTarget) *std.Build.Step.Compile {
    if (self.exes.get(name)) |e| {
      return e;
    }
    var macros = std.ArrayList([]const u8).empty;
    macros.append(self.b.allocator, levelMacro(l)) catch @panic("OOM");
    macros.appendSlice(self.b.allocator, self.macros) catch @panic("OOM");
    const e = addProgram(self.b, name, t, spec.source, macros.items);
    e.root_module.optimize = self.optimize;
    if (spec.include) |dir| {
      e.root_module.addIncludePath(dir);
    }
    self.exes.put(name, e) catch @panic("OOM");
    return e;
  }

  // The chain's compare step; its first run waits for `after`, if given.
  fn chain(self: *BenchChains, spec: BenchSpec, after: ?*std.Build.Step) *std.Build.Step {
    const b = self.b;
    const compare = b.addRunArtifact(self.compare);
    compare.has_side_effects = true;
    var outputs = std.StringHashMap(std.Build.LazyPath).init(b.allocator);
    var previous: ?*std.Build.Step = after;
    for (self.pairs) |p| {
      for ([_]Level{ p.level, .scalar }) |l| {
        const t = if (l == .scalar) p.scalar_target else p.level_target;
        const name = b.fmt("{s}-{s}-{s}", .{ spec.prefix, @tagName(l), t.result.cpu.model.name });
        if (outputs.get(name)) |out| {
          compare.addFileArg(out);
          continue;
        }
        const run = b.addRunArtifact(self.exe(spec, name, l, t));
        run.has_side_effects = true;
        if (previous) |prev| {
          run.step.dependOn(prev);
        }
        previous = &run.step;
        const out = run.captureStdOut(.{ .basename = b.fmt("{s}.txt", .{name}) });
        outputs.put(name, out) catch @panic("OOM");
        compare.addFileArg(out);
      }
    }
    compare.addArg("--title");
    compare.addArg(spec.title);
    if (previous) |prev| {
      compare.step.dependOn(prev);
    }
    return &compare.step;
  }
};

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
  const fast_trig = b.option(bool, "fast-trig", "Fast trigonometry (VECMATH_FAST_TRIG) instead of quality (default: on with -Dfast-simd, else off)");
  // fast_trig and fast_norm are null when not given: then -Dfast-simd decides. =false defines the
  // macro as 0, which keeps quality trig / the exact norm even with -Dfast-simd.
  const fast_norm = b.option(bool, "fast-norm", "Fast float norm (VECMATH_FAST_NORM) instead of exact (default: on with -Dfast-simd, else off)");
  const fast_simd = b.option(bool, "fast-simd", "Fastest SIMD algorithm per operation, not bit-identical between levels (VECMATH_FAST_SIMD; default false)") orelse false;

  // zig build / zig build test: one configuration, chosen by -Dlevel (and -Dfast-trig,
  // -Dfast-norm, -Dfast-simd, which apply to every step).
  const cpp_binary = addTests(b, "test", target, optimize, level, fast_trig, fast_norm, fast_simd);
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
      test_all.dependOn(&b.addRunArtifact(addTests(b, name, target, optimize, l, fast_trig, fast_norm, fast_simd)).step);
    }
    const min_name = b.fmt("test-min-{s}", .{@tagName(l)});
    const min_exe = addTests(b, min_name, minCpuTarget(b, target, l), optimize, l, fast_trig, fast_norm, fast_simd);
    test_min_cpu.dependOn(&b.addRunArtifact(min_exe).step);
  }

  // zig build bench: every benchmark in benchmarks/, one after another. Each also has its own step.
  const bench_step = b.step("bench", "Run every benchmark in benchmarks/");

  // zig build bench-simd-paths: every SIMD level's code timed against scalar code, in release
  // builds, then compared. By default each level (v1, v2, avx, v3, v4) is built for the oldest
  // CPU it runs on, next to a scalar build (VECMATH_SCALAR) for the same CPU: the fair pair, where
  // the compiler has the same instructions for the scalar code as the level's code uses.
  // -Dbench-cpu builds every level for that CPU instead (levels it lacks are left out), and
  // -Dbench-scalar-cpu builds the scalar code for that CPU (default: the level's CPU), e.g. native
  // to see what the compiler gains with AVX-512. Levels this machine can't run are left out and
  // named at the top of the output. The runs go one after another so they don't compete for the
  // CPU, and always run again (no cached results).
  //
  // zig build bench-mixed: the same pairs of builds for benchmarks/mixed, generated straight-line
  // programs of mixed operations timed whole, with each operation's cost fitted by least squares.
  // The generator runs on the host; its output (mixed_programs.inl) is included by mixed.cpp.
  const simd_paths_step = b.step("bench-simd-paths", "Benchmark every SIMD level against scalar code (release builds) and compare them");
  const mixed_step = b.step("bench-mixed", "Benchmark generated programs of mixed operations per SIMD level against scalar code, with fitted per-operation costs");
  const bench_cpu = b.option([]const u8, "bench-cpu", "bench-simd-paths and bench-mixed: CPU for every SIMD level's build, e.g. native (default: each level's oldest CPU)");
  const bench_scalar_cpu = b.option([]const u8, "bench-scalar-cpu", "bench-simd-paths and bench-mixed: CPU for the scalar builds (default: the CPU of the level they are compared with)");
  // The timed programs (per level and scalar) use the same optimize mode as the rest of the
  // build (--release=..., -Doptimize=...), but default to fast when none is given; compare and the
  // generator are always fast. -Doptimize=debug times debug builds.
  const optimize_given = b.graph.release_mode != .off or b.user_input_options.get("optimize") != null;
  const bench_optimize: std.builtin.Optimize = if (optimize_given) optimize else .fast;
  const host_cpu = b.graph.host.result.cpu;
  var bench_macros = std.ArrayList([]const u8).empty;
  if (fast_trig) |on| {
    bench_macros.append(b.allocator, if (on) "VECMATH_FAST_TRIG" else "VECMATH_FAST_TRIG=0") catch @panic("OOM");
  }
  if (fast_norm) |on| {
    bench_macros.append(b.allocator, if (on) "VECMATH_FAST_NORM" else "VECMATH_FAST_NORM=0") catch @panic("OOM");
  }
  if (fast_simd) {
    bench_macros.append(b.allocator, "VECMATH_FAST_SIMD") catch @panic("OOM");
  }
  // The (level, scalar) pairs of builds, and the levels left out.
  var pairs = std.ArrayList(BenchPair).empty;
  var skipped = std.ArrayList(u8).empty;
  for ([_]Level{ .v1, .v2, .avx, .v3, .v4 }) |l| {
    const level_target = if (bench_cpu != null) benchTarget(b, target, bench_cpu) else minCpuTarget(b, target, l);
    if (!cpuHasLevel(level_target.result.cpu, l)) {
      skipped.appendSlice(b.allocator, b.fmt(" {s} (-Dbench-cpu lacks its instructions)", .{@tagName(l)})) catch @panic("OOM");
      continue;
    }
    if (!cpuHasLevel(host_cpu, l)) {
      skipped.appendSlice(b.allocator, b.fmt(" {s} (this machine lacks its instructions)", .{@tagName(l)})) catch @panic("OOM");
      continue;
    }
    const scalar_target = if (bench_scalar_cpu != null) benchTarget(b, target, bench_scalar_cpu) else level_target;
    pairs.append(b.allocator, .{ .level = l, .level_target = level_target, .scalar_target = scalar_target }) catch @panic("OOM");
  }
  const title = b.fmt("SIMD levels built for {s}, scalar code built for {s}{s}{s}{s}", .{
    bench_cpu orelse "each level's oldest CPU",
    bench_scalar_cpu orelse "the same CPU as the level",
    if (bench_optimize != .fast) b.fmt(", {s} builds", .{@tagName(bench_optimize)}) else "",
    if (skipped.items.len > 0) "; left out:" else "",
    skipped.items,
  });
  const generate = b.addRunArtifact(addProgram(b, "mixed-generate", b.graph.host, "benchmarks/mixed/generate.cpp", &.{}));
  const mixed_dir = generate.addOutputFileArg("mixed_programs.inl").dirname();
  var bench = BenchChains{
    .b = b,
    .compare = addProgram(b, "bench-compare", target, "benchmarks/simd_paths/compare.cpp", &.{}),
    .pairs = pairs.items,
    .macros = bench_macros.items,
    .optimize = bench_optimize,
    .exes = std.StringHashMap(*std.Build.Step.Compile).init(b.allocator),
  };
  const simd_paths_spec = BenchSpec{ .prefix = "bench", .source = "benchmarks/simd_paths/simd_paths.cpp", .include = null, .title = title };
  const mixed_spec = BenchSpec{ .prefix = "mixed", .source = "benchmarks/mixed/mixed.cpp", .include = mixed_dir, .title = b.fmt("Mixed programs. {s}", .{title}) };
  // Each step on its own runs only its own benchmark; zig build bench runs mixed after simd_paths.
  simd_paths_step.dependOn(bench.chain(simd_paths_spec, null));
  mixed_step.dependOn(bench.chain(mixed_spec, null));
  const all_simd_paths = bench.chain(simd_paths_spec, null);
  bench_step.dependOn(bench.chain(mixed_spec, all_simd_paths));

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

  // zig build quat-mul-order-accuracy: accuracy of the quat product's summation orders (explorations/quat_mul_order).
  const quat_mul_order_accuracy = b.addRunArtifact(addProgram(b, "quat-mul-order-accuracy", target, "explorations/quat_mul_order/accuracy.cpp", &.{}));
  quat_mul_order_accuracy.has_side_effects = true;
  b.step("quat-mul-order-accuracy", "Accuracy of the quat product's summation orders in explorations/quat_mul_order").dependOn(&quat_mul_order_accuracy.step);

  // zig build fma-accuracy: accuracy of the plain and fused forms of the vector operations (explorations/fma).
  const fma_accuracy = b.addRunArtifact(addProgram(b, "fma-accuracy", target, "explorations/fma/accuracy.cpp", &.{}));
  fma_accuracy.has_side_effects = true;
  b.step("fma-accuracy", "Accuracy of the plain and fused forms of the vector operations in explorations/fma").dependOn(&fma_accuracy.step);

  // zig build mat4-avx-paired-exact / mat4-avx-paired-speed: the mat4 (double) determinant and
  // inverse variants against the cofactor formulas the scalar code used until 2026-12-04, bit for
  // bit, and their speed, at avx, v3 and v4, each built for its oldest CPU
  // (explorations/mat4_avx_paired).
  const mat4_avx_paired_exact_step = b.step("mat4-avx-paired-exact", "mat4 determinant and inverse variants against the former scalar (cofactor) formulas in explorations/mat4_avx_paired");
  const mat4_avx_paired_speed_step = b.step("mat4-avx-paired-speed", "mat4 determinant and inverse variants timed in explorations/mat4_avx_paired");
  for ([_]Level{ .avx, .v3, .v4 }) |l| {
    if (!cpuHasLevel(b.graph.host.result.cpu, l)) {
      continue;
    }
    const exact = b.addRunArtifact(addProgram(b, b.fmt("mat4-avx-paired-exact-{s}", .{@tagName(l)}), minCpuTarget(b, target, l), "explorations/mat4_avx_paired/exact.cpp", &.{}));
    exact.has_side_effects = true;
    mat4_avx_paired_exact_step.dependOn(&exact.step);
    const speed = b.addRunArtifact(addProgram(b, b.fmt("mat4-avx-paired-speed-{s}", .{@tagName(l)}), minCpuTarget(b, target, l), "explorations/mat4_avx_paired/speed.cpp", &.{}));
    speed.has_side_effects = true;
    mat4_avx_paired_speed_step.dependOn(&speed.step);
  }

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

  // zig build fast-norm-accuracy: VECMATH_FAST_NORM's norm against the exact one at levels v4,
  // v3, v2 and v1. fast-norm-variants, fast-norm-soft-sqrt, fast-norm-divider: the
  // measurements behind it, built for x86_64_v3 (they use AVX2 and FMA). All in
  // explorations/fast_norm.
  const fast_norm_step = b.step("fast-norm-accuracy", "VECMATH_FAST_NORM norm against the exact one in explorations/fast_norm");
  addLevelRuns(b, fast_norm_step, "fast-norm-accuracy", target, "explorations/fast_norm/accuracy.cpp", &.{ .v4, .v3, .v2, .v1 }, &.{"VECMATH_FAST_NORM"});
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

  // zig build mat4f-avx-exact: every mat4f operation against its scalar formula, bit for bit, and
  // the plain and fused a * b's accuracy, at v4, v3, avx, v2 and v1, each built for its oldest
  // CPU (levels this machine lacks are left out). mat4f-avx-speed: a * b on scalar, sse4 and zmm
  // code timed in one executable built for x86_64_v4. Both in explorations/mat4f_avx.
  const mat4f_avx_step = b.step("mat4f-avx-exact", "mat4f operations against the scalar formulas in explorations/mat4f_avx");
  for ([_]Level{ .v4, .v3, .avx, .v2, .v1 }) |l| {
    if (!cpuHasLevel(b.graph.host.result.cpu, l)) {
      continue;
    }
    const run = b.addRunArtifact(addProgram(b, b.fmt("mat4f-avx-exact-{s}", .{@tagName(l)}), minCpuTarget(b, target, l), "explorations/mat4f_avx/exact.cpp", &.{levelMacro(l)}));
    run.has_side_effects = true;
    mat4f_avx_step.dependOn(&run.step);
  }
  // zig build double-sse-exact: the double vec2, vec3 and vec4 operations against the scalar
  // formulas, bit for bit, at v2, v1 and the scalar level (explorations/double_sse).
  const double_sse_step = b.step("double-sse-exact", "double vector operations against the scalar formulas in explorations/double_sse");
  for ([_]Level{ .v2, .v1, .scalar }) |l| {
    if (!cpuHasLevel(b.graph.host.result.cpu, l)) {
      continue;
    }
    const run = b.addRunArtifact(addProgram(b, b.fmt("double-sse-exact-{s}", .{@tagName(l)}), minCpuTarget(b, target, l), "explorations/double_sse/exact.cpp", &.{levelMacro(l)}));
    run.has_side_effects = true;
    double_sse_step.dependOn(&run.step);
  }
  const mat4f_avx_speed_step = b.step("mat4f-avx-speed", "mat4f a * b on scalar, sse4 and zmm code timed in explorations/mat4f_avx");
  if (cpuHasLevel(b.graph.host.result.cpu, .v4)) {
    const mat4f_avx_speed = b.addRunArtifact(addProgram(b, "mat4f-avx-speed", benchTarget(b, target, "x86_64_v4"), "explorations/mat4f_avx/speed.cpp", &.{}));
    mat4f_avx_speed.has_side_effects = true;
    mat4f_avx_speed_step.dependOn(&mat4f_avx_speed.step);
  }
  // zig build mat4f-avx-align: mat4f a + b, a * b and transpose with the matrices at different
  // offsets from a 64-byte boundary, at v4 (explorations/mat4f_avx/align.cpp).
  const mat4f_avx_align_step = b.step("mat4f-avx-align", "mat4f operations at different offsets from a 64-byte boundary in explorations/mat4f_avx");
  if (cpuHasLevel(b.graph.host.result.cpu, .v4)) {
    const mat4f_avx_align = b.addRunArtifact(addProgram(b, "mat4f-avx-align", minCpuTarget(b, target, .v4), "explorations/mat4f_avx/align.cpp", &.{levelMacro(.v4)}));
    mat4f_avx_align.has_side_effects = true;
    mat4f_avx_align_step.dependOn(&mat4f_avx_align.step);
  }
  // zig build mat4-align: mat4 (double) a + b, a * b and transpose with the matrices at different
  // offsets from a 64-byte boundary, at v4 and v3 (explorations/mat4_align/align.cpp).
  const mat4_align_step = b.step("mat4-align", "mat4 (double) operations at different offsets from a 64-byte boundary in explorations/mat4_align");
  for ([_]Level{ .v4, .v3 }) |l| {
    if (cpuHasLevel(b.graph.host.result.cpu, l)) {
      const mat4_align = b.addRunArtifact(addProgram(b, b.fmt("mat4-align-{s}", .{@tagName(l)}), minCpuTarget(b, target, l), "explorations/mat4_align/align.cpp", &.{levelMacro(l)}));
      mat4_align.has_side_effects = true;
      mat4_align_step.dependOn(&mat4_align.step);
    }
  }
}
