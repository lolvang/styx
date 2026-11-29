const std = @import("std");

// SIMD path for the float types (vec2f..mat4f) and for the double types (vec2..mat4).
const FloatSimd = enum { sse4, sse2, float };
const DoubleSimd = enum { avx2, avx, double };

const cflags = [_][]const u8{
  "-Wc++11-extensions",
  "-std=c++17",
  "-g",
  // No -m<isa> flags: the CPU target (-Dcpu, default native) decides which instructions
  // are allowed. Each SIMD path needs a CPU that has it, e.g. -Dcpu=sandybridge for avx,
  // -Dcpu=x86_64_v2 for sse4, -Dcpu=baseline for sse2/float/double.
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

fn addTests(
  b: *std.Build,
  name: []const u8,
  target: std.Build.ResolvedTarget,
  optimize: std.builtin.OptimizeMode,
  fs: FloatSimd,
  ds: DoubleSimd,
) *std.Build.Step.Compile {
  const module = b.createModule(.{
    .target = target,
    .optimize = optimize,
    .link_libcpp = true
  });
  module.addCMacro(floatMacro(fs), "1");
  module.addCMacro(doubleMacro(ds), "1");
  module.addCSourceFile(.{
    .file = b.path("test/tests.cpp"),
    .flags = &cflags
  });
  return b.addExecutable(.{
    .name = name,
    .root_module = module
  });
}

pub fn build(b: *std.Build) void {
  const target = b.standardTargetOptions(.{});
  const optimize = b.standardOptimizeOption(.{});
  const float_simd = b.option(FloatSimd, "float-simd", "SIMD path for float types (default sse4)") orelse .sse4;
  const double_simd = b.option(DoubleSimd, "double-simd", "SIMD path for double types (default avx2)") orelse .avx2;

  // zig build / zig build test: one configuration, chosen by the options above.
  const cpp_binary = addTests(b, "test", target, optimize, float_simd, double_simd);
  b.installArtifact(cpp_binary);

  const run_tests = b.addRunArtifact(cpp_binary);
  const test_step = b.step("test", "Build and run the Catch tests");
  test_step.dependOn(&run_tests.step);

  // zig build test-all: every float path x every double path.
  const test_all = b.step("test-all", "Build and run the tests for every SIMD combination");
  for ([_]FloatSimd{ .sse4, .sse2, .float }) |fs| {
    for ([_]DoubleSimd{ .avx2, .avx, .double }) |ds| {
      const name = b.fmt("test-{s}-{s}", .{ @tagName(fs), @tagName(ds) });
      const exe = addTests(b, name, target, optimize, fs, ds);
      const run = b.addRunArtifact(exe);
      test_all.dependOn(&run.step);
    }
  }
}
