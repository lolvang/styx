const std = @import("std");

// CPU level (see src/vecmath/vecmath.h): which instruction sets the SIMD code may use. Float
// types get the sse code from v1 up, double types the avx code from avx up; each level may use
// the instructions of the levels below it. ARM64 has scalar and neon.
const Level = enum { scalar, v1, v2, avx, v3, v4, neon };
const all_levels = [_]Level{ .scalar, .v1, .v2, .avx, .v3, .v4, .neon };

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
    .neon => "VECMATH_NEON",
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
    .neon => cpu.has(.aarch64, .neon),
  };
}

// Whether the level belongs to the architecture: scalar to every one, neon to ARM64, the others
// to x86-64.
fn archHasLevel(arch: std.Target.Cpu.Arch, l: Level) bool {
  return switch (l) {
    .scalar => true,
    .neon => arch == .aarch64,
    else => arch == .x86_64,
  };
}

// Whether the level's programs may be built for the target: this machine has the level, or the
// target is another architecture's, whose programs can't run here at all (-Drun=false).
fn machineAllowsLevel(b: *std.Build, target: std.Build.ResolvedTarget, l: Level) bool {
  const host = b.graph.host.result.cpu;
  return target.result.cpu.arch != host.arch or cpuHasLevel(host, l);
}

// The highest level the CPU has.
fn topLevel(cpu: std.Target.Cpu) Level {
  var top: Level = .scalar;
  for (all_levels) |l| {
    if (cpuHasLevel(cpu, l)) {
      top = l;
    }
  }
  return top;
}

// Fails unless this machine runs code built for the CPU that the -D<option> chose (owner
// 2026-12-05: the defaults follow this machine, and an explicit CPU must run here).
// A CPU of another architecture, chosen with -Dtarget, is only built for.
fn checkRunsHere(b: *std.Build, option: []const u8, cpu: std.Target.Cpu) void {
  if (cpu.arch != b.graph.host.result.cpu.arch) {
    return;
  }
  const host_top = topLevel(b.graph.host.result.cpu);
  const top = topLevel(cpu);
  if (@intFromEnum(top) > @intFromEnum(host_top)) {
    std.process.fatal("-D{s}: this machine lacks {t} (it has up to {t})", .{ option, top, host_top });
  }
}

// The given target with its CPU replaced by the oldest one the level runs on. That CPU's
// instruction set, but not two of its tuning flags, which are wrong on the CPUs that run these
// levels today: slow_unaligned_mem_32 (x86_64_v2, sandybridge) splits every unaligned 32-byte
// access in two, and fast_variable_crosslane_shuffle (x86_64_v3, v4) takes vpermps for cheap (Zen 5
// chains, v3 float FEM tetrahedron 16.6 against 9.6 ns, avx double kernels 5% slower). Clang takes
// its tuning from the CPU's feature list, so removing them here is how to change it; zig reads
// -mtune as the CPU.
fn minCpuTarget(b: *std.Build, base: std.Build.ResolvedTarget, l: Level) std.Build.ResolvedTarget {
  const x86 = std.Target.x86;
  var q = base.query;
  if (base.result.cpu.arch == .aarch64) {
    // Every ARM64 CPU has NEON: the baseline (zig's CPU generic) runs both levels.
    q.cpu_arch = .aarch64;
    q.cpu_model = .baseline;
    q.cpu_features_add = .empty;
    q.cpu_features_sub = .empty;
    return b.resolveTargetQuery(q);
  }
  q.cpu_arch = .x86_64;
  q.cpu_model = switch (l) {
    .scalar, .v1 => .baseline,
    .neon => unreachable, // ARM64, above
    .v2 => .{ .explicit = &x86.cpu.x86_64_v2 },
    .avx => .{ .explicit = &x86.cpu.sandybridge },
    .v3 => .{ .explicit = &x86.cpu.x86_64_v3 },
    .v4 => .{ .explicit = &x86.cpu.x86_64_v4 },
  };
  q.cpu_features_add = .empty;
  q.cpu_features_sub = switch (l) {
    .scalar, .v1, .neon => .empty,
    .v2, .avx => x86.featureSet(&.{.slow_unaligned_mem_32}),
    .v3, .v4 => x86.featureSet(&.{.fast_variable_crosslane_shuffle}),
  };
  return b.resolveTargetQuery(q);
}

// Every tests' source: the layers, each an object of its own, so that they compile in parallel.
const all_tests = "all";

// The names of the .cpp files in a folder, sorted, so that every build has the same command line.
fn sourcesIn(b: *std.Build, folder: []const u8) []const []const u8 {
  const io = b.graph.io;
  const path = b.root.joinString(b.allocator, folder) catch @panic("OOM");
  var dir = std.Io.Dir.cwd().openDir(io, path, .{ .iterate = true }) catch |err| {
    std.debug.panic("cannot open {s}: {t}", .{ path, err });
  };
  defer dir.close(io);
  b.dependOnDirectoryContents(b.path(folder));
  var names = std.ArrayList([]const u8).empty;
  var it = dir.iterate();
  while (it.next(io) catch |err| std.debug.panic("cannot list {s}: {t}", .{ path, err })) |entry| {
    if (entry.kind == .file and std.mem.endsWith(u8, entry.name, ".cpp")) {
      names.append(b.allocator, b.dupe(entry.name)) catch @panic("OOM");
    }
  }
  std.mem.sort([]const u8, names.items, {}, struct {
    fn before(_: void, x: []const u8, y: []const u8) bool {
      return std.mem.lessThan(u8, x, y);
    }
  }.before);
  return names.items;
}

// A program of tests from one source, or from every layer's when source is all_tests. Catch is an
// object of its own, unless the source doesn't use it.
fn addTests(
  b: *std.Build,
  name: []const u8,
  source: []const u8,
  target: std.Build.ResolvedTarget,
  optimize: std.builtin.OptimizeMode,
  level: Level,
  fast_trig: ?bool,
  fast_simd: bool,
  mem_poison: bool,
) *std.Build.Step.Compile {
  const module = b.createModule(.{
    .target = target,
    .optimize = optimize,
    .link_libcpp = true
  });
  // As flags of the tests' sources and not the module's macros, so that every level shares Catch's
  // object.
  var flags = std.ArrayList([]const u8).empty;
  flags.appendSlice(b.allocator, &cflags) catch @panic("OOM");
  flags.append(b.allocator, b.fmt("-D{s}=1", .{levelMacro(level)})) catch @panic("OOM");
  if (fast_trig) |on| {
    flags.append(b.allocator, if (on) "-DVECMATH_FAST_TRIG=1" else "-DVECMATH_FAST_TRIG=0") catch @panic("OOM");
  }
  if (fast_simd) {
    flags.append(b.allocator, "-DVECMATH_FAST_SIMD=1") catch @panic("OOM");
  }
  if (mem_poison) {
    flags.append(b.allocator, "-DSTYX_MEM_POISON=1") catch @panic("OOM");
  }
  if (!std.mem.startsWith(u8, source, "test/single_headers/")) {
    flags.append(b.allocator, "-DSTYX_TEST_CATCH_APART") catch @panic("OOM");
    module.addCSourceFile(.{
      .file = b.path("test/catch.cpp"),
      .flags = &cflags
    });
  }
  if (std.mem.eql(u8, source, all_tests)) {
    flags.append(b.allocator, "-DSTYX_TEST_PART") catch @panic("OOM");
    for (sourcesIn(b, "test/layers")) |file| {
      module.addCSourceFile(.{
        .file = b.path(b.fmt("test/layers/{s}", .{file})),
        .flags = flags.items
      });
    }
  } else {
    module.addCSourceFile(.{
      .file = b.path(source),
      .flags = flags.items
    });
  }
  const exe = b.addExecutable(.{
    .name = name,
    .root_module = module
  });
  return exe;
}

// The given target with its CPU replaced by the named one ("native", "baseline" or a zig CPU
// name such as x86_64_v2), or unchanged when no name is given.
fn benchTarget(b: *std.Build, base: std.Build.ResolvedTarget, cpu: ?[]const u8) std.Build.ResolvedTarget {
  const name = cpu orelse return base;
  const arch = base.result.cpu.arch;
  var q = base.query;
  q.cpu_arch = arch;
  if (std.mem.eql(u8, name, "native")) {
    q.cpu_model = .native;
  } else if (std.mem.eql(u8, name, "baseline")) {
    q.cpu_model = .baseline;
  } else {
    const model = std.Target.Cpu.Arch.parseCpuModel(arch, name) orelse
      std.debug.panic("unknown CPU '{s}' (see zig targets for the {t} CPU names)", .{ name, arch });
    q.cpu_model = .{ .explicit = model };
  }
  q.cpu_features_add = .empty;
  q.cpu_features_sub = .empty;
  return b.resolveTargetQuery(q);
}

// -Dpargs as program arguments, split as msvc.py's program_args does: spaces separate them, a
// '...' or "..." part keeps its spaces and loses its quotes (--foo='1 2 3' is the one argument
// --foo=1 2 3), and there are no escapes.
fn splitArgs(b: *std.Build, s: []const u8) []const []const u8 {
  var args = std.ArrayList([]const u8).empty;
  var arg = std.ArrayList(u8).empty;
  var in_arg = false;
  var quote: ?u8 = null;
  for (s) |c| {
    if (quote) |q| {
      if (c == q) {
        quote = null;
      } else {
        arg.append(b.allocator, c) catch @panic("OOM");
      }
    } else if (c == ' ' or c == '\t') {
      if (in_arg) {
        args.append(b.allocator, arg.toOwnedSlice(b.allocator) catch @panic("OOM")) catch @panic("OOM");
        in_arg = false;
      }
    } else if (c == '\'' or c == '"') {
      quote = c;
      in_arg = true;
    } else {
      arg.append(b.allocator, c) catch @panic("OOM");
      in_arg = true;
    }
  }
  if (quote) |q| {
    std.process.fatal("-Dpargs: unterminated {c}", .{q});
  }
  if (in_arg) {
    args.append(b.allocator, arg.toOwnedSlice(b.allocator) catch @panic("OOM")) catch @panic("OOM");
  }
  return args.items;
}

// What the steps that run things by name (explore, validate, simulate) are asked for: -Dlist
// lists what there is, -Dnames names what to run (separated by commas), and -Dpargs holds the
// programs' arguments. zig.py writes them from python zig.py explore <names> <arguments>: zig
// 0.17's build.zig can't see the words after --, and the names decide what is built.
const Named = struct {
  list: bool,
  text: ?[]const u8, // -Dnames as given
  names: []const []const u8,
  rest: []const []const u8,
};

fn namedArgs(b: *std.Build, text: ?[]const u8, list: bool, rest: []const []const u8) Named {
  var names = std.ArrayList([]const u8).empty;
  if (text) |t| {
    var it = std.mem.splitScalar(u8, t, ',');
    while (it.next()) |n| {
      const name = std.mem.trim(u8, n, " \t");
      if (name.len > 0) {
        names.append(b.allocator, name) catch @panic("OOM");
      }
    }
  }
  return .{ .list = list, .text = text, .names = names.items, .rest = rest };
}

// Where the programs go and whether they run. Every step copies its programs with their PDBs to
// build/clang/<step>/ (msvc.py: build/msvc/<step>/), fixed paths for a debugger; zig's cache
// paths change with every change to the build. -Drun=false builds and copies without running.
const Out = struct {
  b: *std.Build,
  run: bool,
  // -Dpargs split by splitArgs: the arguments for each program run.
  pargs: []const []const u8,
  placed: std.StringHashMap(*std.Build.Step),

  // The step that copies exe (and its PDB, on Windows) to build/clang/<dir>/, made once per path.
  fn place(self: *Out, dir: []const u8, exe: *std.Build.Step.Compile) *std.Build.Step {
    const b = self.b;
    const path = b.fmt("build/clang/{s}/{s}", .{ dir, exe.out_filename });
    if (self.placed.get(path)) |s| {
      return s;
    }
    const copy = b.addUpdateSourceFiles();
    copy.addCopyFileToSource(exe.getEmittedBin(), path);
    if (exe.rootModuleTarget().os.tag == .windows) {
      copy.addCopyFileToSource(exe.getEmittedPdb(), b.fmt("build/clang/{s}/{s}.pdb", .{ dir, exe.name }));
    }
    self.placed.put(path, &copy.step) catch @panic("OOM");
    return &copy.step;
  }

  // Adds exe to step: copied to build/clang/<dir>/ and, unless -Drun=false, run (always, no
  // cached result) with the -Dpargs arguments.
  fn add(self: *Out, step: *std.Build.Step, dir: []const u8, exe: *std.Build.Step.Compile) void {
    self.addWith(step, dir, exe, self.pargs);
  }

  // One of several test programs of a step: they run at the same time, which programs that write
  // to the terminal can't. So what they write is not shown: run one that failed again by the command
  // that zig prints, to see the check.
  fn addTest(self: *Out, step: *std.Build.Step, dir: []const u8, exe: *std.Build.Step.Compile) void {
    step.dependOn(self.place(dir, exe));
    if (self.run) {
      const run = self.b.addRunArtifact(exe);
      run.addArgs(self.pargs);
      run.has_side_effects = true;
      run.expectExitCode(0);
      step.dependOn(&run.step);
    }
  }

  // As add, with the given arguments instead of -Dpargs.
  fn addWith(self: *Out, step: *std.Build.Step, dir: []const u8, exe: *std.Build.Step.Compile, args: []const []const u8) void {
    step.dependOn(self.place(dir, exe));
    if (self.run) {
      const run = self.b.addRunArtifact(exe);
      run.addArgs(args);
      run.has_side_effects = true;
      step.dependOn(&run.step);
    }
  }
};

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
// directory, the title of its comparison and the arguments each program runs with.
const BenchSpec = struct {
  prefix: []const u8,
  source: []const u8,
  include: ?std.Build.LazyPath,
  title: []const u8,
  dir: []const u8,
  args: []const []const u8 = &.{},
};

// Runs of a benchmark for every pair, one after another, then compare. Programs are built once
// per (prefix, level, CPU) and shared by the chains that run them; within a chain a scalar build
// shared by several levels runs once.
const BenchChains = struct {
  b: *std.Build,
  out: *Out,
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

  // A step that builds the benchmark's programs and copies them to build/clang/<spec.dir>/.
  fn builds(self: *BenchChains, spec: BenchSpec) *std.Build.Step {
    const b = self.b;
    // An empty copy step as the group (zig 0.17 has no plain custom steps).
    const step = &b.addUpdateSourceFiles().step;
    step.dependOn(self.out.place(spec.dir, self.compare));
    for (self.pairs) |p| {
      for ([_]Level{ p.level, .scalar }) |l| {
        const t = if (l == .scalar) p.scalar_target else p.level_target;
        const name = b.fmt("{s}-{s}-{s}", .{ spec.prefix, @tagName(l), t.result.cpu.model.name });
        step.dependOn(self.out.place(spec.dir, self.exe(spec, name, l, t)));
      }
    }
    return step;
  }

  // The chain's compare step. Its first run waits for every program of the benchmark to be built,
  // so no compile shares the CPUs with a timed run, and for `after` and `wait`, if given. With
  // -Drun=false the step only builds the programs (see builds).
  fn chain(self: *BenchChains, spec: BenchSpec, after: ?*std.Build.Step, wait: ?*std.Build.Step) *std.Build.Step {
    const b = self.b;
    const all_built = self.builds(spec);
    if (!self.out.run) {
      return all_built;
    }
    const compare = b.addRunArtifact(self.compare);
    compare.step.dependOn(self.out.place(spec.dir, self.compare));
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
        const e = self.exe(spec, name, l, t);
        compare.step.dependOn(self.out.place(spec.dir, e));
        const run = b.addRunArtifact(e);
        run.addArgs(spec.args);
        run.has_side_effects = true;
        run.step.dependOn(all_built);
        if (wait) |w| {
          run.step.dependOn(w);
        }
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

// One entry of programs.json: a program a step builds and runs. See addPrograms.
const ProgramSpec = struct {
  step: []const u8,
  description: []const u8,
  source: []const u8,
  levels: []const Level = &.{},
  level_macro: bool = true,
  cpu: []const u8 = "target",
  min_level: ?Level = null,
  macros: []const []const u8 = &.{},
  single_header: bool = false,
  kit: ?std.json.Value = null, // the benchmark kit's entry, read by tools/kit (msvc.py checks it)
};

// An option of the build (both tools): its help text and default, for zig build --help, msvc.py
// -h and the README. Options marked standard are declared by zig itself (its own help text).
const OptionSpec = struct {
  name: []const u8,
  type: []const u8,
  values: ?std.json.Value = null,
  default: []const u8,
  help: []const u8,
  standard: bool = false,
  zig_only: bool = false,
  msvc_only: bool = false,
};

// A step of the build other than the programs.json ones: its description, and for the README the
// group it is listed in and what it builds.
const StepSpec = struct {
  step: []const u8,
  group: []const u8,
  description: []const u8,
  builds: []const u8,
  kit: ?std.json.Value = null, // as ProgramSpec's
};

// programs.json: the options, the steps and the programs, read by build.zig and msvc.py.
const Spec = struct {
  options: []const OptionSpec,
  steps: []const StepSpec,
  programs: []const ProgramSpec,

  fn load(b: *std.Build) Spec {
    b.dependOnFileContents(b.path("programs.json"));
    const file = b.root.joinString(b.allocator, "programs.json") catch @panic("OOM");
    const text = std.Io.Dir.cwd().readFileAlloc(b.graph.io, file, b.allocator, .limited(1 << 20)) catch |err| {
      std.debug.panic("cannot read {s}: {t}", .{ file, err });
    };
    return std.json.parseFromSliceLeaky(Spec, b.allocator, text, .{}) catch |err| {
      std.debug.panic("{s}: {t}", .{ file, err });
    };
  }

  // The option's help text with its default, as zig build --help and msvc.py -h show it.
  fn option(self: Spec, b: *std.Build, name: []const u8) []const u8 {
    for (self.options) |o| {
      if (std.mem.eql(u8, o.name, name)) {
        return b.fmt("{s} (default: {s})", .{ o.help, o.default });
      }
    }
    std.process.fatal("programs.json: no option {s}", .{name});
  }

  // A step declared with its description from programs.json.
  fn step(self: Spec, b: *std.Build, name: []const u8) *std.Build.Step {
    for (self.steps) |s| {
      if (std.mem.eql(u8, s.step, name)) {
        return b.step(name, s.description);
      }
    }
    std.process.fatal("programs.json: no step {s}", .{name});
  }
};

// The explorations listed in programs.json (msvc.py reads the same file for MSVC), run by name:
// zig build explore -Dnames=<name>[,<name>...] [-Dpargs=<arguments>], and -Dlist lists them
// (python zig.py explore <names> <arguments> and python zig.py explore -l write those). Each entry builds its source in release and runs it, once per level if it has levels
// (with VECMATH_<LEVEL> unless level_macro is false, the program named <name>-<level>), else once
// (named <name>). cpu: "target" builds for the target CPU (default: this machine), "oldest" for
// each level's oldest CPU (levels this machine lacks are left out, and always those of another
// architecture than the target's). -Dprogram-cpu sets cpu for
// every entry; with oldest, a program without levels is built for the oldest CPU of the target's
// highest level. min_level: the level the program needs at least; the entry is left out when the
// target CPU lacks it. Entries with the same name run together. The name all chooses every entry.
fn addPrograms(b: *std.Build, spec: Spec, out: *Out, target: std.Build.ResolvedTarget, program_cpu: ?[]const u8, named: Named) void {
  const explore = spec.step(b, "explore");
  if (program_cpu) |c| {
    if (!std.mem.eql(u8, c, "oldest") and !std.mem.eql(u8, c, "target")) {
      std.process.fatal("-Dprogram-cpu must be target or oldest, not {s}", .{c});
    }
  }
  if (named.list) {
    // The list, by a small host program: zig 0.17's steps can't print on their own.
    const list = b.addRunArtifact(addProgram(b, "list", b.graph.host, "tools/list.cpp", &.{}));
    list.addArg("Explorations (python zig.py explore <name>[,<name>...] [program arguments]; all runs every one):");
    var seen = std.StringHashMap(void).init(b.allocator);
    for (spec.programs) |p| {
      if (seen.contains(p.step)) {
        continue;
      }
      seen.put(p.step, {}) catch @panic("OOM");
      list.addArgs(&.{ p.step, p.description });
    }
    list.has_side_effects = true;
    explore.dependOn(&list.step);
    return;
  }
  if (named.names.len == 0) {
    explore.dependOn(&b.addFail("explore needs a name: python zig.py explore <name>[,<name>...] [program arguments] (zig build explore -Dnames=...); python zig.py explore -l lists them").step);
    return;
  }
  // all: every exploration (with -Drun=false, a check that they all still build).
  var every = false;
  for (named.names) |name| {
    every = every or std.mem.eql(u8, name, "all");
  }
  for (named.names) |name| {
    var found = std.mem.eql(u8, name, "all");
    for (spec.programs) |p| {
      found = found or std.mem.eql(u8, p.step, name);
    }
    if (!found) {
      explore.dependOn(&b.addFail(b.fmt("no exploration named {s}; python zig.py explore -l lists them", .{name})).step);
    }
  }
  for (spec.programs) |p| {
    var chosen = every;
    for (named.names) |name| {
      chosen = chosen or std.mem.eql(u8, p.step, name);
    }
    if (!chosen) {
      continue;
    }
    const cpu = program_cpu orelse p.cpu;
    const oldest = std.mem.eql(u8, cpu, "oldest");
    if (!oldest and !std.mem.eql(u8, cpu, "target")) {
      std.process.fatal("programs.json: {s}: cpu must be target or oldest, not {s} (min_level names a level the program needs)", .{ p.step, p.cpu });
    }
    if (p.min_level) |m| {
      if (!cpuHasLevel(target.result.cpu, m)) {
        continue;
      }
    }
    if (p.levels.len == 0) {
      const t = if (oldest) minCpuTarget(b, target, topLevel(target.result.cpu)) else target;
      out.addWith(explore, p.step, addProgram(b, p.step, t, p.source, p.macros), named.rest);
      continue;
    }
    for (p.levels) |l| {
      if (!archHasLevel(target.result.cpu.arch, l) or (oldest and !machineAllowsLevel(b, target, l))) {
        continue;
      }
      const t = if (oldest) minCpuTarget(b, target, l) else target;
      var macros = std.ArrayList([]const u8).empty;
      if (p.level_macro) {
        macros.append(b.allocator, levelMacro(l)) catch @panic("OOM");
      }
      macros.appendSlice(b.allocator, p.macros) catch @panic("OOM");
      out.addWith(explore, p.step, addProgram(b, b.fmt("{s}-{s}", .{ p.step, @tagName(l) }), t, p.source, macros.items), named.rest);
    }
  }
}

pub fn build(b: *std.Build) void {
  const spec = Spec.load(b);
  const target = b.standardTargetOptions(.{});
  const optimize = b.standardOptimizeOption(.{});
  // The target CPU defaults to this machine (native); -Dlevel to the highest level it has.
  if (b.user_input_options.get("cpu") != null) {
    checkRunsHere(b, "cpu", target.result.cpu);
  }
  const target_top = topLevel(target.result.cpu);
  const level = b.option(Level, "level", spec.option(b, "level")) orelse target_top;
  if (!cpuHasLevel(target.result.cpu, level)) {
    std.process.fatal("-Dlevel={t}: the target CPU ({s}) lacks it (it has up to {t})", .{ level, target.result.cpu.model.name, target_top });
  }
  const fast_trig = b.option(bool, "fast-trig", spec.option(b, "fast-trig"));
  // fast_trig is null when not given: then -Dfast-simd decides. =false defines the macro as 0,
  // which keeps quality trig even with -Dfast-simd.
  // zig.py regenerates the single headers before it runs zig build, as msvc.py does; the option
  // is taken here too, so both have the same command line.
  _ = b.option(bool, "single-header", spec.option(b, "single-header"));
  const fast_simd = b.option(bool, "fast-simd", spec.option(b, "fast-simd")) orelse false;
  const mem_poison = b.option(bool, "mem-poison", spec.option(b, "mem-poison")) orelse false;
  const run = b.option(bool, "run", spec.option(b, "run")) orelse true;
  const pargs = splitArgs(b, b.option([]const u8, "pargs", spec.option(b, "pargs")) orelse "");
  // The test steps build one program per level: every test, or with -Dlayer one layer's.
  const layer = b.option([]const u8, "layer", spec.option(b, "layer"));
  const test_name = if (layer) |l| b.fmt("test-{s}", .{l}) else "test";
  const test_source = if (layer) |l| b.fmt("test/layers/{s}.cpp", .{l}) else all_tests;
  var out = Out{ .b = b, .run = run, .pargs = pargs, .placed = std.StringHashMap(*std.Build.Step).init(b.allocator) };
  const named = namedArgs(
    b,
    b.option([]const u8, "names", spec.option(b, "names")),
    b.option(bool, "list", spec.option(b, "list")) orelse false,
    pargs,
  );

  // zig build / zig build test: one configuration, chosen by -Dlevel (and -Dfast-trig and
  // -Dfast-simd, which apply to every step). zig build (install) copies the test
  // program to build/clang/test/ without running it; zig-out is not used.
  const cpp_binary = addTests(b, test_name, test_source, target, optimize, level, fast_trig, fast_simd, mem_poison);
  b.getInstallStep().dependOn(out.place("test", cpp_binary));

  const test_step = spec.step(b, "test");
  out.add(test_step, "test", cpp_binary);

  // zig build test-all: every CPU level the target CPU has, built for the target CPU.
  // zig build test-min-cpu: every level, each built for the oldest CPU it runs on.
  const test_all = spec.step(b, "test-all");
  const test_min_cpu = spec.step(b, "test-min-cpu");
  for (all_levels) |l| {
    if (!archHasLevel(target.result.cpu.arch, l)) {
      continue;
    }
    if (cpuHasLevel(target.result.cpu, l)) {
      const name = b.fmt("{s}-{s}", .{ test_name, @tagName(l) });
      out.addTest(test_all, "test-all", addTests(b, name, test_source, target, optimize, l, fast_trig, fast_simd, mem_poison));
    }
    const min_name = b.fmt("{s}-min-{s}", .{ test_name, @tagName(l) });
    const min_exe = addTests(b, min_name, test_source, minCpuTarget(b, target, l), optimize, l, fast_trig, fast_simd, mem_poison);
    out.addTest(test_min_cpu, "test-min-cpu", min_exe);
  }

  // zig build test-headers: every source in test/single_headers/, each including one single
  // header or a mix, built at -Dlevel and at scalar for the target CPU and run. A source checks
  // that its headers compile alone and hold every layer they should.
  const test_headers = spec.step(b, "test-headers");
  for (sourcesIn(b, "test/single_headers")) |file| {
    const stem = file[0 .. file.len - 4];
    const source = b.fmt("test/single_headers/{s}", .{file});
    const levels = [_]Level{ level, .scalar };
    for (levels, 0..) |l, i| {
      if (i == 1 and l == level) {
        continue;
      }
      const name = b.fmt("{s}-{s}", .{ stem, @tagName(l) });
      out.addTest(test_headers, "test-headers", addTests(b, name, source, target, optimize, l, fast_trig, fast_simd, mem_poison));
    }
  }

  // zig build validate -Dnames=<name>[,<name>...]: the validations (validations/), exhaustive
  // checks run only by name; -Dlist lists them (python zig.py validate <names> / -l). One program
  // for -Dlevel, built for the target CPU, in release unless an optimize mode is given (the checks
  // are the tests' own, on large inputs). It runs with the names, then -Dpargs (Catch's).
  const validate_step = spec.step(b, "validate");
  {
    const optimize_given = b.graph.release_mode != .off or b.user_input_options.get("optimize") != null;
    const validations = addTests(b, "validations", "validations/validations.cpp", target, if (optimize_given) optimize else .ReleaseFast, level, fast_trig, fast_simd, mem_poison);
    if (named.list) {
      out.addWith(validate_step, "validate", validations, &.{"-l"});
    } else if (named.names.len == 0 and out.run) {
      validate_step.dependOn(&b.addFail("validate needs a name: python zig.py validate <name>[,<name>...] (zig build validate -Dnames=...); python zig.py validate -l lists them").step);
    } else {
      var args = std.ArrayList([]const u8).empty;
      args.append(b.allocator, named.text orelse "") catch @panic("OOM");
      args.appendSlice(b.allocator, named.rest) catch @panic("OOM");
      out.addWith(validate_step, "validate", validations, args.items);
    }
  }

  // zig build bench: every benchmark in benchmarks/, one after another. Each also has its own step.
  const bench_step = spec.step(b, "bench");

  // zig build bench-simd-paths: every SIMD level's code timed against scalar code, in release
  // builds, then compared. By default each level (v1, v2, avx, v3, v4; neon on ARM64) is built for the oldest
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
  //
  // zig build bench-chains: the same pairs of builds for benchmarks/chains, real kernels timed
  // whole, next to models built from each operation timed alone and a fit of each operation's cost.
  //
  // zig build simulate -Dnames=<name>[,<name>...] [-Dpargs="--runs <n>"]: the same pairs of
  // builds for benchmarks/simulation, long-running simulations named (required), each run --runs
  // times (default 3) and reported alone; -Dlist lists them (python zig.py simulate <names>
  // --runs <n> / -l). Not part of zig build bench: it runs what it is told to.
  const simd_paths_step = spec.step(b, "bench-simd-paths");
  const mixed_step = spec.step(b, "bench-mixed");
  const chains_step = spec.step(b, "bench-chains");
  const simulation_step = spec.step(b, "simulate");
  const bench_cpu = b.option([]const u8, "bench-cpu", spec.option(b, "bench-cpu"));
  const bench_scalar_cpu = b.option([]const u8, "bench-scalar-cpu", spec.option(b, "bench-scalar-cpu"));
  if (bench_cpu != null) {
    checkRunsHere(b, "bench-cpu", benchTarget(b, target, bench_cpu).result.cpu);
  }
  if (bench_scalar_cpu != null) {
    checkRunsHere(b, "bench-scalar-cpu", benchTarget(b, target, bench_scalar_cpu).result.cpu);
  }
  // Declared so both builds take the same options; only msvc.py (cl -Fa) writes listings.
  _ = b.option(bool, "bench-asm", spec.option(b, "bench-asm"));
  const sim = named;
  var sim_args = std.ArrayList([]const u8).empty;
  if (named.text) |t| {
    sim_args.append(b.allocator, t) catch @panic("OOM");
  }
  sim_args.appendSlice(b.allocator, named.rest) catch @panic("OOM");
  // The timed programs (per level and scalar) use the same optimize mode as the rest of the
  // build (--release=..., -Doptimize=...), but default to fast when none is given; compare and the
  // generator are always fast. -Doptimize=debug times debug builds.
  const optimize_given = b.graph.release_mode != .off or b.user_input_options.get("optimize") != null;
  const bench_optimize: std.builtin.Optimize = if (optimize_given) optimize else .fast;
  var bench_macros = std.ArrayList([]const u8).empty;
  if (fast_trig) |on| {
    bench_macros.append(b.allocator, if (on) "VECMATH_FAST_TRIG" else "VECMATH_FAST_TRIG=0") catch @panic("OOM");
  }
  if (fast_simd) {
    bench_macros.append(b.allocator, "VECMATH_FAST_SIMD") catch @panic("OOM");
  }
  // The (level, scalar) pairs of builds, and the levels left out.
  var pairs = std.ArrayList(BenchPair).empty;
  var skipped = std.ArrayList(u8).empty;
  for ([_]Level{ .v1, .v2, .avx, .v3, .v4, .neon }) |l| {
    if (!archHasLevel(target.result.cpu.arch, l)) {
      continue;
    }
    const level_target = if (bench_cpu != null) benchTarget(b, target, bench_cpu) else minCpuTarget(b, target, l);
    if (!cpuHasLevel(level_target.result.cpu, l)) {
      skipped.appendSlice(b.allocator, b.fmt(" {s} (-Dbench-cpu lacks its instructions)", .{@tagName(l)})) catch @panic("OOM");
      continue;
    }
    if (!machineAllowsLevel(b, target, l)) {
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
  const generator = addProgram(b, "mixed-generate", b.graph.host, "benchmarks/mixed/generate.cpp", &.{});
  const generate = b.addRunArtifact(generator);
  const mixed_dir = generate.addOutputFileArg("mixed_programs.inl").dirname();
  // The generator always runs (mixed.cpp includes its output); it is copied next to the programs.
  mixed_step.dependOn(out.place("bench-mixed", generator));
  bench_step.dependOn(out.place("bench-mixed", generator));
  var bench = BenchChains{
    .b = b,
    .out = &out,
    .compare = addProgram(b, "compare", target, "benchmarks/simd_paths/compare.cpp", &.{}),
    .pairs = pairs.items,
    .macros = bench_macros.items,
    .optimize = bench_optimize,
    .exes = std.StringHashMap(*std.Build.Step.Compile).init(b.allocator),
  };
  const simd_paths_spec = BenchSpec{ .prefix = "bench", .source = "benchmarks/simd_paths/simd_paths.cpp", .include = null, .title = title, .dir = "bench-simd-paths" };
  const mixed_spec = BenchSpec{ .prefix = "mixed", .source = "benchmarks/mixed/mixed.cpp", .include = mixed_dir, .title = b.fmt("Mixed programs. {s}", .{title}), .dir = "bench-mixed" };
  const chains_spec = BenchSpec{ .prefix = "chains", .source = "benchmarks/chains/chains.cpp", .include = null, .title = b.fmt("Kernels. {s}", .{title}), .dir = "bench-chains" };
  const simulation_spec = BenchSpec{ .prefix = "simulation", .source = "benchmarks/simulation/simulation.cpp", .include = null, .title = b.fmt("Simulations. {s}", .{title}), .dir = "simulate", .args = sim_args.items };
  // Each step on its own runs only its own benchmark; zig build bench runs simd_paths, mixed and
  // chains one after another, and simd_paths' first run waits for the others' programs to be
  // built. simulate needs names (the programs list them with -l).
  simd_paths_step.dependOn(bench.chain(simd_paths_spec, null, null));
  mixed_step.dependOn(bench.chain(mixed_spec, null, null));
  chains_step.dependOn(bench.chain(chains_spec, null, null));
  if (sim.list) {
    // One program lists them: the highest level's, for its CPU.
    if (pairs.items.len > 0) {
      const p = pairs.items[pairs.items.len - 1];
      const name = b.fmt("simulation-{s}-{s}", .{ @tagName(p.level), p.level_target.result.cpu.model.name });
      out.addWith(simulation_step, "simulate", bench.exe(simulation_spec, name, p.level, p.level_target), &.{"-l"});
    }
  } else if (sim.names.len > 0 or !out.run) {
    simulation_step.dependOn(bench.chain(simulation_spec, null, null));
  } else {
    simulation_step.dependOn(&b.addFail("simulate needs a name: python zig.py simulate <name>[,<name>...] [--runs <n>] (zig build simulate -Dnames=...); python zig.py simulate -l lists them").step);
  }
  const later_builds = &b.addUpdateSourceFiles().step;
  later_builds.dependOn(bench.builds(mixed_spec));
  later_builds.dependOn(bench.builds(chains_spec));
  const all_simd_paths = bench.chain(simd_paths_spec, null, later_builds);
  const all_mixed = bench.chain(mixed_spec, all_simd_paths, null);
  bench_step.dependOn(bench.chain(chains_spec, all_mixed, null));

  // Explorations (explorations/): zig build explore -Dnames=<name>, the programs listed in programs.json.
  addPrograms(b, spec, &out, target, b.option([]const u8, "program-cpu", spec.option(b, "program-cpu")), named);
}
