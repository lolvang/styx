# Apple M5 NEON Benchmarks (Phase 3 — `VECMATH_NEON`)

- **Date:** 2026-12-23
- **Machine:** MacBook Pro, Apple M5 (`arm64-apple-darwin27.3.0`, 4 Super + 6 Efficiency cores, 128 B cache lines, 16 KiB pages)
- **Compiler:** Apple clang 17.0.0 (`clang-1700.6.3.2`)
- **Flags:** `-std=c++17 -O3 -DNDEBUG -mcpu=native` comparing `VECMATH_NEON` vs `VECMATH_SCALAR` (`fma=yes`, `trig=quality`, `simd=exact`)
- **Scheduling:** `QOS_CLASS_USER_INTERACTIVE` (Super core)

All times are in **ns per operation** (lower is better); **Speedup** is `scalar / neon` (higher is better).


## Per-Operation Microbenchmarks (`bench-simd-paths`)


### float (batch)

| Operation | Code | Scalar (ns) | NEON (ns) | Speedup |
|---|---|---:|---:|---:|
| `vec2 a+b` | `neon` | 0.38 | 0.36 | 1.04× |
| `vec2 a*s` | `neon` | 0.37 | 0.35 | 1.06× |
| `vec2 a/b` | `neon` | 0.46 | 0.40 | 1.15× |
| `vec2 dot` | `neon` | 0.37 | 0.39 | 0.96× |
| `vec2 len` | `neon` | 0.25 | 0.81 | 0.31× |
| `vec2 norm` | `neon` | 0.53 | 1.08 | 0.49× |
| `vec2 clamp` | `neon` | 0.89 | 0.41 | 2.18× |
| `vec3 a+b` | `neon` | 0.37 | 0.36 | 1.02× |
| `vec3 a*s` | `neon` | 0.43 | 0.36 | 1.20× |
| `vec3 a/b` | `neon` | 0.35 | 0.38 | 0.92× |
| `vec3 dot` | `neon` | 0.36 | 0.38 | 0.94× |
| `vec3 cross` | `neon` | 0.58 | 0.50 | 1.16× |
| `vec3 len` | `neon` | 0.22 | 0.54 | 0.41× |
| `vec3 norm` | `neon` | 0.50 | 0.76 | 0.65× |
| `vec3 clamp` | `neon` | 0.67 | 0.31 | 2.13× |
| `vec4 a+b` | `neon` | 0.18 | 0.26 | 0.69× |
| `vec4 a*s` | `neon` | 0.30 | 0.25 | 1.19× |
| `vec4 a/b` | `neon` | 0.24 | 0.26 | 0.94× |
| `vec4 dot` | `neon` | 0.31 | 0.41 | 0.77× |
| `vec4 len` | `neon` | 0.22 | 0.47 | 0.46× |
| `vec4 norm` | `neon` | 0.44 | 0.71 | 0.62× |
| `vec4 clamp` | `neon` | 0.71 | 0.29 | 2.41× |
| `quat a*b` | `neon` | 0.68 | 0.65 | 1.05× |
| `quat norm` | `neon` | 0.43 | 0.72 | 0.60× |
| `quat rotate` | `neon` | 0.76 | 1.29 | 0.58× |
| `quat rotate_fast` | `neon` | 0.73 | 0.87 | 0.83× |
| `mat2 a+b` | `neon` | 0.18 | 0.26 | 0.71× |
| `mat2 a*s` | `neon` | 0.29 | 0.25 | 1.17× |
| `mat2 a*b` | `neon` | 0.47 | 0.35 | 1.33× |
| `mat2 m*v` | `neon` | 0.41 | 0.32 | 1.26× |
| `mat2 v*m` | `neon` | 0.41 | 0.26 | 1.58× |
| `mat2 transpose` | `neon` | 0.12 | 0.25 | 0.49× |
| `mat2 determinant` | `neon` | 0.16 | 0.30 | 0.54× |
| `mat2 inverse` | `neon` | 0.39 | 0.61 | 0.63× |
| `mat3 a+b` | `neon` | 1.43 | 0.56 | 2.58× |
| `mat3 a*s` | `neon` | 1.42 | 0.60 | 2.35× |
| `mat3 a*b` | `neon` | 1.60 | 0.74 | 2.16× |
| `mat3 m*v` | `neon` | 0.64 | 0.65 | 0.99× |
| `mat3 v*m` | `neon` | 0.64 | 0.40 | 1.62× |
| `mat3 transpose` | `neon` | 1.42 | 0.42 | 3.34× |
| `mat3 determinant` | `neon` | 0.65 | 0.64 | 1.03× |
| `mat3 inverse` | `neon` | 2.15 | 2.11 | 1.02× |
| `mat4 a+b` | `neon` | 0.74 | 0.73 | 1.01× |
| `mat4 a*s` | `neon` | 0.56 | 0.56 | 0.98× |
| `mat4 a*b` | `neon` | 1.03 | 0.95 | 1.08× |
| `mat4 m*v` | `neon` | 1.27 | 0.70 | 1.81× |
| `mat4 v*m` | `neon` | 1.18 | 0.40 | 2.95× |
| `mat4 transpose` | `neon` | 0.94 | 0.58 | 1.62× |
| `mat4 determinant` | `neon` | 1.34 | 1.62 | 0.82× |
| `mat4 inverse` | `neon` | 3.54 | 4.89 | 0.72× |

### float (single)

| Operation | Code | Scalar (ns) | NEON (ns) | Speedup |
|---|---|---:|---:|---:|
| `vec2 a+b` | `neon` | 0.25 | 0.26 | 0.96× |
| `vec2 a*s` | `neon` | 0.25 | 0.40 | 0.63× |
| `vec2 a/b` | `neon` | 0.33 | 0.36 | 0.92× |
| `vec2 dot` | `neon` | 0.28 | 0.28 | 0.99× |
| `vec2 len` | `neon` | 0.72 | 0.73 | 0.99× |
| `vec2 norm` | `neon` | 1.08 | 0.99 | 1.09× |
| `vec2 clamp` | `neon` | 0.36 | 0.35 | 1.04× |
| `vec3 a+b` | `neon` | 0.49 | 0.26 | 1.90× |
| `vec3 a*s` | `neon` | 0.42 | 0.34 | 1.24× |
| `vec3 a/b` | `neon` | 0.61 | 0.32 | 1.95× |
| `vec3 dot` | `neon` | 0.40 | 0.36 | 1.10× |
| `vec3 cross` | `neon` | 0.61 | 0.50 | 1.21× |
| `vec3 len` | `neon` | 0.53 | 0.54 | 0.98× |
| `vec3 norm` | `neon` | 0.96 | 0.76 | 1.25× |
| `vec3 clamp` | `neon` | 0.51 | 0.25 | 2.06× |
| `vec4 a+b` | `neon` | 0.18 | 0.18 | 1.02× |
| `vec4 a*s` | `neon` | 0.18 | 0.18 | 1.02× |
| `vec4 a/b` | `neon` | 0.24 | 0.24 | 1.02× |
| `vec4 dot` | `neon` | 0.37 | 0.41 | 0.90× |
| `vec4 len` | `neon` | 0.48 | 0.47 | 1.02× |
| `vec4 norm` | `neon` | 0.72 | 0.72 | 1.00× |
| `vec4 clamp` | `neon` | 0.25 | 0.25 | 1.00× |
| `quat a*b` | `neon` | 1.16 | 0.65 | 1.79× |
| `quat norm` | `neon` | 0.71 | 0.72 | 0.99× |
| `quat rotate` | `neon` | 1.45 | 1.27 | 1.14× |
| `quat rotate_fast` | `neon` | 1.22 | 0.87 | 1.40× |
| `mat2 a+b` | `neon` | 0.17 | 0.18 | 0.95× |
| `mat2 a*s` | `neon` | 0.18 | 0.18 | 1.02× |
| `mat2 a*b` | `neon` | 0.47 | 0.35 | 1.34× |
| `mat2 m*v` | `neon` | 0.32 | 0.23 | 1.36× |
| `mat2 v*m` | `neon` | 0.20 | 0.18 | 1.10× |
| `mat2 transpose` | `neon` | 0.14 | 0.15 | 0.96× |
| `mat2 determinant` | `neon` | 0.20 | 0.29 | 0.67× |
| `mat2 inverse` | `neon` | 0.55 | 0.61 | 0.90× |
| `mat3 a+b` | `neon` | 1.42 | 0.52 | 2.74× |
| `mat3 a*s` | `neon` | 1.42 | 0.58 | 2.45× |
| `mat3 a*b` | `neon` | 1.60 | 0.71 | 2.26× |
| `mat3 m*v` | `neon` | 0.63 | 0.64 | 0.99× |
| `mat3 v*m` | `neon` | 0.63 | 0.40 | 1.59× |
| `mat3 transpose` | `neon` | 1.44 | 0.42 | 3.47× |
| `mat3 determinant` | `neon` | 0.71 | 0.69 | 1.02× |
| `mat3 inverse` | `neon` | 2.15 | 2.10 | 1.02× |
| `mat4 a+b` | `neon` | 0.68 | 0.69 | 0.99× |
| `mat4 a*s` | `neon` | 0.52 | 0.51 | 1.01× |
| `mat4 a*b` | `neon` | 0.97 | 0.95 | 1.03× |
| `mat4 m*v` | `neon` | 0.93 | 0.70 | 1.33× |
| `mat4 v*m` | `neon` | 0.48 | 0.40 | 1.20× |
| `mat4 transpose` | `neon` | 0.92 | 0.52 | 1.78× |
| `mat4 determinant` | `neon` | 1.82 | 1.65 | 1.10× |
| `mat4 inverse` | `neon` | 5.94 | 4.88 | 1.22× |

### double (batch)

| Operation | Code | Scalar (ns) | NEON (ns) | Speedup |
|---|---|---:|---:|---:|
| `vec2 a+b` | `neon` | 0.31 | 0.32 | 1.00× |
| `vec2 a*s` | `neon` | 0.50 | 0.32 | 1.57× |
| `vec2 a/b` | `neon` | 0.32 | 0.33 | 0.99× |
| `vec2 dot` | `neon` | 0.51 | 0.27 | 1.90× |
| `vec2 len` | `neon` | 0.33 | 0.46 | 0.72× |
| `vec2 norm` | `neon` | 0.72 | 0.72 | 1.00× |
| `vec2 clamp` | `neon` | 0.42 | 0.33 | 1.26× |
| `vec3 a+b` | `neon` | 0.37 | 0.37 | 1.01× |
| `vec3 a*s` | `neon` | 0.41 | 0.32 | 1.31× |
| `vec3 a/b` | `neon` | 0.48 | 0.48 | 1.00× |
| `vec3 dot` | `neon` | 0.58 | 0.33 | 1.74× |
| `vec3 cross` | `neon` | 0.82 | 0.76 | 1.09× |
| `vec3 len` | `neon` | 0.40 | 0.46 | 0.87× |
| `vec3 norm` | `neon` | 0.65 | 0.98 | 0.67× |
| `vec3 clamp` | `neon` | 1.13 | 0.49 | 2.30× |
| `vec4 a+b` | `neon` | 0.36 | 0.37 | 1.00× |
| `vec4 a*s` | `neon` | 0.58 | 0.32 | 1.82× |
| `vec4 a/b` | `neon` | 0.48 | 0.49 | 0.99× |
| `vec4 dot` | `neon` | 0.64 | 0.41 | 1.54× |
| `vec4 len` | `neon` | 0.46 | 0.50 | 0.91× |
| `vec4 norm` | `neon` | 0.91 | 0.98 | 0.93× |
| `vec4 clamp` | `neon` | 1.40 | 0.49 | 2.84× |
| `quat a*b` | `neon` | 1.36 | 0.87 | 1.56× |
| `quat norm` | `neon` | 0.91 | 0.98 | 0.93× |
| `quat rotate` | `neon` | 1.29 | 1.69 | 0.77× |
| `quat rotate_fast` | `neon` | 1.26 | 1.57 | 0.81× |
| `mat2 a+b` | `neon` | 0.37 | 0.37 | 1.00× |
| `mat2 a*s` | `neon` | 0.58 | 0.31 | 1.86× |
| `mat2 a*b` | `neon` | 0.93 | 0.37 | 2.55× |
| `mat2 m*v` | `neon` | 0.35 | 0.34 | 1.05× |
| `mat2 v*m` | `neon` | 0.34 | 0.33 | 1.01× |
| `mat2 transpose` | `neon` | 0.25 | 0.29 | 0.85× |
| `mat2 determinant` | `neon` | 0.32 | 0.30 | 1.07× |
| `mat2 inverse` | `neon` | 0.81 | 0.73 | 1.11× |
| `mat3 a+b` | `neon` | 1.42 | 1.00 | 1.42× |
| `mat3 a*s` | `neon` | 1.44 | 0.92 | 1.56× |
| `mat3 a*b` | `neon` | 1.58 | 1.25 | 1.27× |
| `mat3 m*v` | `neon` | 0.66 | 0.65 | 1.01× |
| `mat3 v*m` | `neon` | 0.66 | 0.64 | 1.04× |
| `mat3 transpose` | `neon` | 1.44 | 0.87 | 1.65× |
| `mat3 determinant` | `neon` | 0.70 | 0.69 | 1.01× |
| `mat3 inverse` | `neon` | 2.12 | 2.56 | 0.83× |
| `mat4 a+b` | `neon` | 1.37 | 1.37 | 1.00× |
| `mat4 a*s` | `neon` | 1.02 | 0.99 | 1.02× |
| `mat4 a*b` | `neon` | 3.73 | 1.89 | 1.97× |
| `mat4 m*v` | `neon` | 0.97 | 1.17 | 0.83× |
| `mat4 v*m` | `neon` | 0.88 | 0.81 | 1.08× |
| `mat4 transpose` | `neon` | 0.92 | 0.95 | 0.97× |
| `mat4 determinant` | `neon` | 2.20 | 1.97 | 1.12× |
| `mat4 inverse` | `neon` | 5.62 | 6.59 | 0.85× |

### double (single)

| Operation | Code | Scalar (ns) | NEON (ns) | Speedup |
|---|---|---:|---:|---:|
| `vec2 a+b` | `neon` | 0.30 | 0.26 | 1.16× |
| `vec2 a*s` | `neon` | 0.30 | 0.26 | 1.15× |
| `vec2 a/b` | `neon` | 0.30 | 0.27 | 1.12× |
| `vec2 dot` | `neon` | 0.21 | 0.18 | 1.18× |
| `vec2 len` | `neon` | 0.46 | 0.46 | 1.00× |
| `vec2 norm` | `neon` | 0.73 | 0.73 | 1.00× |
| `vec2 clamp` | `neon` | 0.31 | 0.29 | 1.08× |
| `vec3 a+b` | `neon` | 0.35 | 0.34 | 1.03× |
| `vec3 a*s` | `neon` | 0.31 | 0.30 | 1.01× |
| `vec3 a/b` | `neon` | 0.48 | 0.48 | 1.00× |
| `vec3 dot` | `neon` | 0.33 | 0.32 | 1.03× |
| `vec3 cross` | `neon` | 0.53 | 0.76 | 0.70× |
| `vec3 len` | `neon` | 0.46 | 0.46 | 1.00× |
| `vec3 norm` | `neon` | 0.97 | 0.97 | 1.00× |
| `vec3 clamp` | `neon` | 0.49 | 0.48 | 1.03× |
| `vec4 a+b` | `neon` | 0.34 | 0.34 | 1.00× |
| `vec4 a*s` | `neon` | 0.30 | 0.86 | 0.35× |
| `vec4 a/b` | `neon` | 0.48 | 0.48 | 0.98× |
| `vec4 dot` | `neon` | 0.38 | 0.41 | 0.91× |
| `vec4 len` | `neon` | 0.47 | 0.50 | 0.93× |
| `vec4 norm` | `neon` | 0.97 | 0.97 | 1.00× |
| `vec4 clamp` | `neon` | 0.48 | 0.48 | 1.01× |
| `quat a*b` | `neon` | 1.16 | 0.87 | 1.33× |
| `quat norm` | `neon` | 0.97 | 0.97 | 1.00× |
| `quat rotate` | `neon` | 1.45 | 1.69 | 0.86× |
| `quat rotate_fast` | `neon` | 1.22 | 1.57 | 0.78× |
| `mat2 a+b` | `neon` | 0.34 | 0.34 | 0.99× |
| `mat2 a*s` | `neon` | 0.30 | 0.29 | 1.06× |
| `mat2 a*b` | `neon` | 0.35 | 0.35 | 1.00× |
| `mat2 m*v` | `neon` | 0.31 | 0.29 | 1.08× |
| `mat2 v*m` | `neon` | 0.30 | 0.29 | 1.05× |
| `mat2 transpose` | `neon` | 0.36 | 0.29 | 1.25× |
| `mat2 determinant` | `neon` | 0.18 | 0.29 | 0.64× |
| `mat2 inverse` | `neon` | 0.70 | 0.73 | 0.96× |
| `mat3 a+b` | `neon` | 1.48 | 1.03 | 1.43× |
| `mat3 a*s` | `neon` | 1.44 | 0.85 | 1.69× |
| `mat3 a*b` | `neon` | 1.61 | 1.25 | 1.29× |
| `mat3 m*v` | `neon` | 0.65 | 0.65 | 1.00× |
| `mat3 v*m` | `neon` | 0.66 | 0.64 | 1.02× |
| `mat3 transpose` | `neon` | 1.44 | 0.75 | 1.93× |
| `mat3 determinant` | `neon` | 0.71 | 0.69 | 1.02× |
| `mat3 inverse` | `neon` | 2.12 | 2.55 | 0.83× |
| `mat4 a+b` | `neon` | 1.38 | 1.38 | 1.00× |
| `mat4 a*s` | `neon` | 1.00 | 1.00 | 1.00× |
| `mat4 a*b` | `neon` | 3.73 | 1.89 | 1.98× |
| `mat4 m*v` | `neon` | 0.93 | 1.36 | 0.69× |
| `mat4 v*m` | `neon` | 0.82 | 0.81 | 1.01× |
| `mat4 transpose` | `neon` | 0.92 | 1.04 | 0.89× |
| `mat4 determinant` | `neon` | 1.79 | 1.97 | 0.91× |
| `mat4 inverse` | `neon` | 5.67 | 6.58 | 0.86× |

## Mixed Programs (`bench-mixed`)


### float (mixed)

| Operation | Code | Scalar (ns) | NEON (ns) | Speedup |
|---|---|---:|---:|---:|
| `vec2 a+b` | `neon` | -0.07 | -0.10 | — |
| `vec2 a*s` | `neon` | -0.05 | 0.04 | — |
| `vec2 a/b` | `neon` | 0.01 | 0.07 | 0.07× |
| `vec2 dot` | `neon` | -0.10 | -0.06 | — |
| `vec2 len` | `neon` | 0.07 | 0.09 | 0.73× |
| `vec2 norm` | `neon` | 0.26 | 0.35 | 0.74× |
| `vec2 clamp` | `neon` | 0.12 | -0.14 | — |
| `vec3 a+b` | `neon` | -0.02 | -0.05 | — |
| `vec3 a*s` | `neon` | 0.14 | 0.08 | 1.81× |
| `vec3 a/b` | `neon` | -0.01 | -0.05 | — |
| `vec3 dot` | `neon` | 0.13 | 0.39 | 0.34× |
| `vec3 cross` | `neon` | 0.27 | 0.45 | 0.60× |
| `vec3 len` | `neon` | 0.25 | 0.39 | 0.63× |
| `vec3 norm` | `neon` | 0.53 | 0.61 | 0.86× |
| `vec3 clamp` | `neon` | 0.42 | 0.17 | 2.47× |
| `vec4 a+b` | `neon` | 0.01 | 0.00 | 3.50× |
| `vec4 a*s` | `neon` | 0.15 | 0.11 | 1.33× |
| `vec4 a/b` | `neon` | 0.05 | 0.03 | 1.35× |
| `vec4 dot` | `neon` | 0.26 | 0.35 | 0.73× |
| `vec4 len` | `neon` | 0.37 | 0.50 | 0.74× |
| `vec4 norm` | `neon` | 0.52 | 0.77 | 0.68× |
| `vec4 clamp` | `neon` | 0.25 | 0.07 | 3.69× |
| `quat a*b` | `neon` | 0.87 | 0.49 | 1.77× |
| `quat norm` | `neon` | 0.47 | 0.78 | 0.60× |
| `quat rotate` | `neon` | 1.29 | 1.38 | 0.94× |
| `mat2 a+b` | `neon` | 0.05 | 0.08 | 0.64× |
| `mat2 a*s` | `neon` | 0.17 | 0.11 | 1.57× |
| `mat2 a*b` | `neon` | 0.35 | 0.30 | 1.17× |
| `mat2 m*v` | `neon` | 0.17 | 0.17 | 0.96× |
| `mat2 v*m` | `neon` | 0.17 | 0.25 | 0.71× |
| `mat2 transpose` | `neon` | -0.10 | -0.15 | — |
| `mat2 determinant` | `neon` | -0.04 | 0.20 | — |
| `mat2 inverse` | `neon` | 0.33 | 0.61 | 0.54× |
| `mat3 a+b` | `neon` | 0.80 | 0.30 | 2.67× |
| `mat3 a*s` | `neon` | 0.68 | 0.44 | 1.54× |
| `mat3 a*b` | `neon` | 1.55 | 0.73 | 2.11× |
| `mat3 m*v` | `neon` | 0.59 | 0.71 | 0.83× |
| `mat3 v*m` | `neon` | 0.33 | 0.34 | 0.98× |
| `mat3 transpose` | `neon` | 0.54 | 0.25 | 2.19× |
| `mat3 determinant` | `neon` | 0.34 | 0.75 | 0.46× |
| `mat3 inverse` | `neon` | 2.12 | 2.42 | 0.88× |
| `mat4 a+b` | `neon` | 0.30 | 0.11 | 2.69× |
| `mat4 a*s` | `neon` | 0.17 | 0.16 | 1.07× |
| `mat4 a*b` | `neon` | 2.29 | 1.01 | 2.27× |
| `mat4 m*v` | `neon` | 0.76 | 0.70 | 1.09× |
| `mat4 v*m` | `neon` | 0.50 | 0.35 | 1.45× |
| `mat4 transpose` | `neon` | 0.94 | 0.41 | 2.31× |
| `mat4 determinant` | `neon` | 1.77 | 1.80 | 0.98× |
| `mat4 inverse` | `neon` | 5.62 | 5.65 | 0.99× |
| `(input load)` | `neon` | -0.03 | -0.01 | — |
| `(result store)` | `neon` | 0.20 | 0.08 | 2.48× |
| `(per program run)` | `neon` | 0.38 | 0.29 | 1.32× |
| `(whole program)` | `neon` | 4.28 | 3.57 | 1.20× |

### double (mixed)

| Operation | Code | Scalar (ns) | NEON (ns) | Speedup |
|---|---|---:|---:|---:|
| `vec2 a+b` | `neon` | 0.03 | 0.02 | 1.63× |
| `vec2 a*s` | `neon` | -0.01 | -0.01 | — |
| `vec2 a/b` | `neon` | 0.08 | 0.05 | 1.56× |
| `vec2 dot` | `neon` | -0.05 | 0.04 | — |
| `vec2 len` | `neon` | 0.16 | 0.15 | 1.03× |
| `vec2 norm` | `neon` | 0.30 | 0.32 | 0.95× |
| `vec2 clamp` | `neon` | 0.12 | 0.02 | 7.06× |
| `vec3 a+b` | `neon` | 0.05 | 0.06 | 0.89× |
| `vec3 a*s` | `neon` | 0.15 | 0.12 | 1.21× |
| `vec3 a/b` | `neon` | 0.14 | 0.13 | 1.09× |
| `vec3 dot` | `neon` | 0.09 | 0.16 | 0.53× |
| `vec3 cross` | `neon` | 0.25 | 0.40 | 0.64× |
| `vec3 len` | `neon` | 0.20 | 0.23 | 0.85× |
| `vec3 norm` | `neon` | 0.56 | 0.54 | 1.05× |
| `vec3 clamp` | `neon` | 0.28 | 0.11 | 2.68× |
| `vec4 a+b` | `neon` | 0.04 | 0.09 | 0.51× |
| `vec4 a*s` | `neon` | 0.07 | 0.08 | 0.92× |
| `vec4 a/b` | `neon` | 0.23 | 0.12 | 1.98× |
| `vec4 dot` | `neon` | 0.13 | 0.18 | 0.69× |
| `vec4 len` | `neon` | 0.26 | 0.32 | 0.81× |
| `vec4 norm` | `neon` | 0.54 | 0.59 | 0.92× |
| `vec4 clamp` | `neon` | 0.34 | 0.16 | 2.17× |
| `quat a*b` | `neon` | 0.77 | 0.61 | 1.26× |
| `quat norm` | `neon` | 0.55 | 0.58 | 0.93× |
| `quat rotate` | `neon` | 1.13 | 1.32 | 0.85× |
| `mat2 a+b` | `neon` | 0.07 | 0.07 | 1.14× |
| `mat2 a*s` | `neon` | 0.12 | 0.10 | 1.19× |
| `mat2 a*b` | `neon` | 0.19 | 0.14 | 1.36× |
| `mat2 m*v` | `neon` | 0.12 | 0.12 | 1.00× |
| `mat2 v*m` | `neon` | 0.14 | 0.06 | 2.31× |
| `mat2 transpose` | `neon` | 0.00 | -0.01 | — |
| `mat2 determinant` | `neon` | 0.03 | 0.13 | 0.20× |
| `mat2 inverse` | `neon` | 0.32 | 0.57 | 0.57× |
| `mat3 a+b` | `neon` | 0.61 | 0.43 | 1.43× |
| `mat3 a*s` | `neon` | 0.67 | 0.61 | 1.09× |
| `mat3 a*b` | `neon` | 1.45 | 1.02 | 1.43× |
| `mat3 m*v` | `neon` | 0.36 | 0.39 | 0.92× |
| `mat3 v*m` | `neon` | 0.34 | 0.28 | 1.21× |
| `mat3 transpose` | `neon` | 0.59 | 0.41 | 1.44× |
| `mat3 determinant` | `neon` | 0.40 | 0.57 | 0.71× |
| `mat3 inverse` | `neon` | 2.00 | 2.23 | 0.89× |
| `mat4 a+b` | `neon` | 0.63 | 0.57 | 1.10× |
| `mat4 a*s` | `neon` | 0.57 | 0.55 | 1.04× |
| `mat4 a*b` | `neon` | 3.51 | 1.62 | 2.16× |
| `mat4 m*v` | `neon` | 0.71 | 0.74 | 0.96× |
| `mat4 v*m` | `neon` | 0.54 | 0.35 | 1.55× |
| `mat4 transpose` | `neon` | 0.79 | 0.57 | 1.38× |
| `mat4 determinant` | `neon` | 1.39 | 1.63 | 0.85× |
| `mat4 inverse` | `neon` | 5.42 | 6.28 | 0.86× |
| `(input load)` | `neon` | 0.00 | 0.02 | 0.05× |
| `(result store)` | `neon` | 0.17 | 0.07 | 2.24× |
| `(per program run)` | `neon` | 0.24 | 0.38 | 0.65× |
| `(whole program)` | `neon` | 4.33 | 4.01 | 1.08× |

### Notes

- `neon (mixed-neon-native.txt): float: 1920 programs fitted (0 left out: inf, NaN or denormal outputs), program 3.6 ns on average, R^2 0.6486, residual 1.67 ns, standard error per cost 0.101-0.276 ns`
- `neon (mixed-neon-native.txt): double: 1920 programs fitted (0 left out: inf, NaN or denormal outputs), program 4.0 ns on average, R^2 0.9796, residual 0.36 ns, standard error per cost 0.021-0.059 ns`
- `scalar (mixed-scalar-native.txt): float: 1920 programs fitted (0 left out: inf, NaN or denormal outputs), program 4.3 ns on average, R^2 0.7881, residual 1.24 ns, standard error per cost 0.074-0.204 ns`
- `scalar (mixed-scalar-native.txt): double: 1920 programs fitted (0 left out: inf, NaN or denormal outputs), program 4.3 ns on average, R^2 0.9412, residual 0.61 ns, standard error per cost 0.037-0.101 ns`

## Kernels (`bench-chains`)


### float (kernels)

| Operation | Code | Scalar (ns) | NEON (ns) | Speedup |
|---|---|---:|---:|---:|
| `vertex transform` | `neon` | 2.13 | 1.92 | 1.11× |
| `vertex transform (quat)` | `neon` | 3.26 | 2.62 | 1.25× |
| `vertex transform (quat, rotate_fast)` | `neon` | 2.80 | 1.76 | 1.59× |
| `skinning, 4 bones` | `neon` | 11.23 | 3.52 | 3.19× |
| `skinning (quat, no sqrt)` | `neon` | 5.97 | 4.33 | 1.38× |
| `skinning, orthonormal` | `neon` | 7.00 | 7.24 | 0.97× |
| `skinning, 4 bones (quat)` | `neon` | 8.36 | 7.55 | 1.11× |
| `normal matrix` | `neon` | 3.63 | 4.09 | 0.89× |
| `normal by inverse (row vector)` | `neon` | 3.49 | 3.17 | 1.10× |
| `tangent to world (mirroring)` | `neon` | 3.34 | 3.18 | 1.05× |
| `plane-sphere cull` | `neon` | 7.43 | 7.18 | 1.03× |
| `levels (RGBA)` | `neon` | 1.39 | 0.63 | 2.21× |
| `tone map (Reinhard)` | `neon` | 1.11 | 0.67 | 1.66× |
| `texture coordinates and vignette` | `neon` | 1.12 | 0.99 | 1.14× |
| `face normal and area` | `neon` | 1.35 | 1.19 | 1.14× |
| `ray-triangle` | `neon` | 2.43 | 2.72 | 0.89× |
| `ray-box` | `neon` | 1.36 | 1.33 | 1.03× |
| `ray-sphere` | `neon` | 1.03 | 1.09 | 0.94× |
| `Blinn-Phong` | `neon` | 3.98 | 4.09 | 0.97× |
| `look-at` | `neon` | 3.66 | 4.05 | 0.90× |
| `orbit camera` | `neon` | 11.13 | 12.06 | 0.92× |
| `model-view-projection` | `neon` | 11.60 | 7.24 | 1.60× |
| `project to screen` | `neon` | 1.45 | 1.20 | 1.20× |
| `camera ray` | `neon` | 1.98 | 1.99 | 1.00× |
| `bone chain, quat` | `neon` | 9.05 | 6.57 | 1.38× |
| `bone chain, mat4` | `neon` | 7.10 | 5.89 | 1.20× |
| `pose blend (nlerp)` | `neon` | 1.67 | 1.57 | 1.06× |
| `pose blend (nlerp, vec4)` | `neon` | 1.67 | 1.58 | 1.06× |
| `dual quaternion skinning (vec4)` | `neon` | 10.80 | 7.88 | 1.37× |
| `rigid body step` | `neon` | 3.41 | 2.09 | 1.63× |
| `world inertia` | `neon` | 3.67 | 2.30 | 1.60× |
| `world inertia (quat)` | `neon` | 3.63 | 3.47 | 1.05× |
| `re-orthonormalise` | `neon` | 3.16 | 2.71 | 1.17× |
| `n-body, 3 bodies` | `neon` | 12.51 | 9.88 | 1.27× |
| `damped spring` | `neon` | 1.44 | 1.33 | 1.09× |
| `FEM triangle` | `neon` | 2.66 | 2.38 | 1.12× |
| `FEM tetrahedron` | `neon` | 9.47 | 7.19 | 1.32× |
| `polar decomposition 3x3` | `neon` | 11.50 | 11.86 | 0.97× |
| `polar decomposition 2x2` | `neon` | 3.24 | 2.98 | 1.09× |
| `2D collision` | `neon` | 1.04 | 1.06 | 0.98× |
| `2D normal by inverse` | `neon` | 2.07 | 1.66 | 1.25× |
| `Kalman filter, 4 states` | `neon` | 33.72 | 13.18 | 2.56× |
| `Kalman filter, 2 states` | `neon` | 4.08 | 3.25 | 1.26× |
| `barycentric` | `neon` | 2.38 | 2.36 | 1.01× |
| `closest point on segment` | `neon` | 1.89 | 1.56 | 1.21× |
| `project onto plane` | `neon` | 2.08 | 1.73 | 1.20× |
| `tangent frame` | `neon` | 4.03 | 3.46 | 1.16× |
| `2D scene graph (mat3)` | `neon` | 2.80 | 1.38 | 2.03× |
| `2D scene graph (vec2)` | `neon` | 1.16 | 1.31 | 0.88× |
| `sprite corners (mat2)` | `neon` | 1.41 | 0.83 | 1.70× |
| `sprite corners (vec2)` | `neon` | 1.86 | 1.60 | 1.17× |
| `(all kernels, mean)` | `neon` | 4.82 | 3.70 | 1.30× |
| `(all kernels, geomean)` | `neon` | 3.33 | 2.73 | 1.22× |

### float (throughput model)

| Operation | Code | Scalar (ns) | NEON (ns) | Speedup |
|---|---|---:|---:|---:|
| `vertex transform` | `neon` | 1.28 | 0.08 | 15.95× |
| `vertex transform (quat)` | `neon` | 1.84 | 0.08 | 22.96× |
| `vertex transform (quat, rotate_fast)` | `neon` | 1.38 | 0.08 | 17.22× |
| `skinning, 4 bones` | `neon` | 1.97 | 0.26 | 7.59× |
| `skinning (quat, no sqrt)` | `neon` | 2.51 | 0.42 | 5.98× |
| `skinning, orthonormal` | `neon` | 5.76 | 0.52 | 11.08× |
| `skinning, 4 bones (quat)` | `neon` | 3.97 | 0.54 | 7.35× |
| `normal matrix` | `neon` | 1.56 | 0.08 | 19.48× |
| `normal by inverse (row vector)` | `neon` | 1.54 | 0.06 | 25.65× |
| `tangent to world (mirroring)` | `neon` | 3.35 | 0.93 | 3.59× |
| `plane-sphere cull` | `neon` | 5.17 | 2.44 | 2.12× |
| `levels (RGBA)` | `neon` | 0.20 | 0.20 | 1.00× |
| `tone map (Reinhard)` | `neon` | 0.55 | 0.16 | 3.43× |
| `texture coordinates and vignette` | `neon` | 0.91 | 0.20 | 4.54× |
| `face normal and area` | `neon` | 0.80 | 0.12 | 6.69× |
| `ray-triangle` | `neon` | 1.39 | 0.28 | 4.98× |
| `ray-box` | `neon` | 0.59 | 0.34 | 1.74× |
| `ray-sphere` | `neon` | 1.88 | 0.22 | 8.52× |
| `Blinn-Phong` | `neon` | 2.20 | 0.32 | 6.86× |
| `look-at` | `neon` | 1.73 | 0.32 | 5.41× |
| `orbit camera` | `neon` | 8.02 | 4.57 | 1.76× |
| `model-view-projection` | `neon` | 4.21 | 2.30 | 1.83× |
| `project to screen` | `neon` | 1.03 | 0.22 | 4.69× |
| `camera ray` | `neon` | 1.32 | 0.10 | 13.20× |
| `bone chain, quat` | `neon` | 5.75 | 0.30 | 19.15× |
| `bone chain, mat4` | `neon` | 0.12 | 0.12 | 1.00× |
| `pose blend (nlerp)` | `neon` | 1.25 | 0.18 | 6.96× |
| `pose blend (nlerp, vec4)` | `neon` | 1.22 | 0.18 | 6.79× |
| `dual quaternion skinning (vec4)` | `neon` | 2.52 | 1.00 | 2.52× |
| `rigid body step` | `neon` | 1.52 | 0.24 | 6.32× |
| `world inertia` | `neon` | 1.40 | 0.08 | 17.50× |
| `world inertia (quat)` | `neon` | 2.11 | 0.08 | 26.35× |
| `re-orthonormalise` | `neon` | 1.12 | 0.14 | 8.00× |
| `n-body, 3 bodies` | `neon` | 8.52 | 1.70 | 5.01× |
| `damped spring` | `neon` | 1.24 | 0.22 | 5.62× |
| `FEM triangle` | `neon` | 1.84 | 0.40 | 4.61× |
| `FEM tetrahedron` | `neon` | 6.17 | 0.42 | 14.69× |
| `polar decomposition 3x3` | `neon` | 6.51 | 0.24 | 27.12× |
| `polar decomposition 2x2` | `neon` | 0.78 | 0.24 | 3.25× |
| `2D collision` | `neon` | 0.57 | 0.14 | 4.05× |
| `2D normal by inverse` | `neon` | 0.81 | 0.14 | 5.76× |
| `Kalman filter, 4 states` | `neon` | 5.78 | 2.50 | 2.31× |
| `Kalman filter, 2 states` | `neon` | 1.39 | 0.26 | 5.36× |
| `barycentric` | `neon` | 3.16 | 0.46 | 6.87× |
| `closest point on segment` | `neon` | 0.93 | 0.22 | 4.24× |
| `project onto plane` | `neon` | 0.65 | 0.16 | 4.05× |
| `tangent frame` | `neon` | 1.32 | 0.50 | 2.63× |
| `2D scene graph (mat3)` | `neon` | 0.84 | 0.10 | 8.44× |
| `2D scene graph (vec2)` | `neon` | 0.64 | 0.40 | 1.60× |
| `sprite corners (mat2)` | `neon` | 0.63 | 0.16 | 3.93× |
| `sprite corners (vec2)` | `neon` | 0.76 | 0.50 | 1.52× |
| `(all kernels, mean)` | `neon` | 2.25 | 0.51 | 4.43× |
| `(all kernels, geomean)` | `neon` | 1.56 | 0.27 | 5.68× |

### float (latency model)

| Operation | Code | Scalar (ns) | NEON (ns) | Speedup |
|---|---|---:|---:|---:|
| `vertex transform` | `neon` | 9.02 | 9.79 | 0.92× |
| `vertex transform (quat)` | `neon` | 6.19 | 9.03 | 0.69× |
| `vertex transform (quat, rotate_fast)` | `neon` | 5.49 | 7.19 | 0.76× |
| `skinning, 4 bones` | `neon` | 12.21 | 11.77 | 1.04× |
| `skinning (quat, no sqrt)` | `neon` | 8.45 | 11.28 | 0.75× |
| `skinning, orthonormal` | `neon` | 22.48 | 23.67 | 0.95× |
| `skinning, 4 bones (quat)` | `neon` | 19.12 | 22.21 | 0.86× |
| `normal matrix` | `neon` | 15.81 | 20.05 | 0.79× |
| `normal by inverse (row vector)` | `neon` | 16.01 | 18.79 | 0.85× |
| `tangent to world (mirroring)` | `neon` | 9.58 | 9.14 | 1.05× |
| `plane-sphere cull` | `neon` | 24.81 | 26.88 | 0.92× |
| `levels (RGBA)` | `neon` | 5.36 | 4.25 | 1.26× |
| `tone map (Reinhard)` | `neon` | 9.87 | 8.98 | 1.10× |
| `texture coordinates and vignette` | `neon` | 12.47 | 12.35 | 1.01× |
| `face normal and area` | `neon` | 7.48 | 9.73 | 0.77× |
| `ray-triangle` | `neon` | 6.36 | 8.45 | 0.75× |
| `ray-box` | `neon` | 4.73 | 4.32 | 1.10× |
| `ray-sphere` | `neon` | 9.45 | 9.52 | 0.99× |
| `Blinn-Phong` | `neon` | 21.95 | 22.24 | 0.99× |
| `look-at` | `neon` | 17.52 | 22.15 | 0.79× |
| `orbit camera` | `neon` | 29.07 | 31.69 | 0.92× |
| `model-view-projection` | `neon` | 17.65 | 19.65 | 0.90× |
| `project to screen` | `neon` | 7.69 | 6.72 | 1.14× |
| `camera ray` | `neon` | 11.62 | 14.19 | 0.82× |
| `bone chain, quat` | `neon` | 10.32 | 12.57 | 0.82× |
| `bone chain, mat4` | `neon` | 14.20 | 13.98 | 1.02× |
| `pose blend (nlerp)` | `neon` | 12.63 | 13.25 | 0.95× |
| `pose blend (nlerp, vec4)` | `neon` | 12.12 | 13.32 | 0.91× |
| `dual quaternion skinning (vec4)` | `neon` | 17.00 | 22.14 | 0.77× |
| `rigid body step` | `neon` | 12.34 | 11.40 | 1.08× |
| `world inertia` | `neon` | 7.25 | 9.11 | 0.80× |
| `world inertia (quat)` | `neon` | 12.07 | 18.38 | 0.66× |
| `re-orthonormalise` | `neon` | 17.12 | 19.76 | 0.87× |
| `n-body, 3 bodies` | `neon` | 30.34 | 32.03 | 0.95× |
| `damped spring` | `neon` | 12.67 | 13.11 | 0.97× |
| `FEM triangle` | `neon` | 13.93 | 13.83 | 1.01× |
| `FEM tetrahedron` | `neon` | 17.99 | 20.62 | 0.87× |
| `polar decomposition 3x3` | `neon` | 24.72 | 36.26 | 0.68× |
| `polar decomposition 2x2` | `neon` | 19.62 | 20.84 | 0.94× |
| `2D collision` | `neon` | 10.28 | 12.60 | 0.82× |
| `2D normal by inverse` | `neon` | 12.18 | 12.97 | 0.94× |
| `Kalman filter, 4 states` | `neon` | 26.63 | 28.51 | 0.93× |
| `Kalman filter, 2 states` | `neon` | 14.12 | 14.54 | 0.97× |
| `barycentric` | `neon` | 10.60 | 10.06 | 1.05× |
| `closest point on segment` | `neon` | 12.32 | 12.73 | 0.97× |
| `project onto plane` | `neon` | 10.80 | 13.51 | 0.80× |
| `tangent frame` | `neon` | 17.68 | 21.07 | 0.84× |
| `2D scene graph (mat3)` | `neon` | 4.77 | 6.07 | 0.79× |
| `2D scene graph (vec2)` | `neon` | 4.82 | 7.47 | 0.64× |
| `sprite corners (mat2)` | `neon` | 2.17 | 2.40 | 0.90× |
| `sprite corners (vec2)` | `neon` | 2.41 | 3.74 | 0.64× |
| `(all kernels, mean)` | `neon` | 13.21 | 14.91 | 0.89× |
| `(all kernels, geomean)` | `neon` | 11.44 | 12.91 | 0.89× |

### float (op throughput)

| Operation | Code | Scalar (ns) | NEON (ns) | Speedup |
|---|---|---:|---:|---:|
| `scalar +-*` | `neon` | 0.16 | -0.52 | — |
| `scalar /` | `neon` | 0.12 | -0.52 | — |
| `scalar sqrt` | `neon` | 0.46 | -0.21 | — |
| `scalar min/max` | `neon` | 0.08 | -0.45 | — |
| `vec2 a+b` | `neon` | 0.05 | -0.91 | — |
| `vec2 -a` | `neon` | 0.02 | -0.93 | — |
| `vec2 a*s` | `neon` | 0.02 | -0.61 | — |
| `vec2 a/s` | `neon` | 0.04 | -0.61 | — |
| `vec2 a*b` | `neon` | -0.03 | -0.99 | — |
| `vec2 a/b` | `neon` | -0.04 | -0.92 | — |
| `vec2 dot` | `neon` | 0.01 | -0.50 | — |
| `vec2 len` | `neon` | 0.20 | -0.37 | — |
| `vec2 norm` | `neon` | 0.33 | -0.58 | — |
| `vec2 clamp` | `neon` | -0.08 | -1.04 | — |
| `vec2 emin/emax` | `neon` | -0.07 | -1.04 | — |
| `vec2 element` | `neon` | -0.01 | -0.62 | — |
| `vec2 build` | `neon` | -0.13 | -0.98 | — |
| `vec2 rot_90` | `neon` | 0.05 | -1.04 | — |
| `vec3 a+b` | `neon` | -0.11 | -1.11 | — |
| `vec3 -a` | `neon` | -0.08 | -1.10 | — |
| `vec3 a*s` | `neon` | -0.08 | -1.04 | — |
| `vec3 a/s` | `neon` | -0.07 | -1.10 | — |
| `vec3 a*b` | `neon` | -0.08 | -1.12 | — |
| `vec3 a/b` | `neon` | -0.07 | -1.10 | — |
| `vec3 dot` | `neon` | 0.17 | -0.55 | — |
| `vec3 len` | `neon` | 0.22 | -0.40 | — |
| `vec3 norm` | `neon` | 0.36 | -0.65 | — |
| `vec3 clamp` | `neon` | -0.05 | -1.10 | — |
| `vec3 emin/emax` | `neon` | -0.08 | -1.11 | — |
| `vec3 element` | `neon` | -0.01 | -0.62 | — |
| `vec3 build` | `neon` | -0.21 | -1.05 | — |
| `vec3 cross` | `neon` | -0.03 | -0.94 | — |
| `vec4 a+b` | `neon` | -0.11 | -1.02 | — |
| `vec4 -a` | `neon` | -0.10 | -1.01 | — |
| `vec4 a*s` | `neon` | -0.03 | -0.94 | — |
| `vec4 a/s` | `neon` | -0.05 | -0.94 | — |
| `vec4 a*b` | `neon` | -0.12 | -1.01 | — |
| `vec4 a/b` | `neon` | -0.11 | -1.02 | — |
| `vec4 dot` | `neon` | 0.23 | -0.46 | — |
| `vec4 len` | `neon` | 0.21 | -0.40 | — |
| `vec4 norm` | `neon` | 0.36 | -0.55 | — |
| `vec4 clamp` | `neon` | -0.11 | -1.01 | — |
| `vec4 emin/emax` | `neon` | -0.10 | -1.02 | — |
| `vec4 element` | `neon` | -0.01 | -0.62 | — |
| `vec4 build` | `neon` | 0.00 | -0.93 | — |
| `vec4 from vec3` | `neon` | -0.00 | -0.96 | — |
| `vec3 from vec4` | `neon` | -0.25 | -1.11 | — |
| `quat a+b` | `neon` | -0.10 | -0.76 | — |
| `quat a*s` | `neon` | -0.04 | -0.76 | — |
| `quat a*b` | `neon` | 0.81 | -0.37 | — |
| `quat dot` | `neon` | 0.26 | -0.46 | — |
| `quat norm` | `neon` | 0.36 | -0.30 | — |
| `quat rotate` | `neon` | 0.90 | -0.08 | — |
| `quat rotate_fast` | `neon` | 0.67 | -0.47 | — |
| `quat conj` | `neon` | 0.12 | -0.76 | — |
| `quat build` | `neon` | -0.00 | -0.70 | — |
| `quat from angle` | `neon` | 2.73 | 2.20 | 1.24× |
| `mat2 a+b` | `neon` | -0.10 | -0.85 | — |
| `mat2 a*s` | `neon` | -0.04 | -0.78 | — |
| `mat2 a*b` | `neon` | 0.20 | -0.74 | — |
| `mat2 m*v` | `neon` | 0.11 | -1.01 | — |
| `mat2 v*m` | `neon` | -0.02 | -1.04 | — |
| `mat2 transpose` | `neon` | -0.10 | -0.85 | — |
| `mat2 determinant` | `neon` | 0.05 | -0.57 | — |
| `mat2 inverse` | `neon` | 0.20 | -0.48 | — |
| `mat2 build` | `neon` | -0.10 | -0.85 | — |
| `mat3 a+b` | `neon` | 0.58 | -1.64 | — |
| `mat3 a*s` | `neon` | 0.58 | -1.61 | — |
| `mat3 a*b` | `neon` | 0.60 | -1.55 | — |
| `mat3 m*v` | `neon` | 0.19 | -0.71 | — |
| `mat3 v*m` | `neon` | 0.19 | -0.95 | — |
| `mat3 transpose` | `neon` | -0.10 | -1.66 | — |
| `mat3 determinant` | `neon` | 0.43 | -0.17 | — |
| `mat3 inverse` | `neon` | 0.99 | -0.23 | — |
| `mat3 row` | `neon` | -0.31 | -1.05 | — |
| `mat3 build` | `neon` | 0.17 | -1.66 | — |
| `mat4 a+b` | `neon` | -0.96 | -1.93 | — |
| `mat4 a*s` | `neon` | -1.08 | -2.06 | — |
| `mat4 a*b` | `neon` | -0.66 | -1.68 | — |
| `mat4 m*v` | `neon` | 0.70 | -0.56 | — |
| `mat4 v*m` | `neon` | 0.13 | -0.86 | — |
| `mat4 transpose` | `neon` | -0.72 | -2.08 | — |
| `mat4 determinant` | `neon` | 1.94 | 0.75 | 2.57× |
| `mat4 inverse` | `neon` | 4.17 | 2.26 | 1.85× |
| `mat4 build` | `neon` | -1.12 | -2.08 | — |

### float (op latency)

| Operation | Code | Scalar (ns) | NEON (ns) | Speedup |
|---|---|---:|---:|---:|
| `scalar +-*` | `neon` | 1.10 | 1.02 | 1.09× |
| `scalar /` | `neon` | 2.48 | 2.28 | 1.09× |
| `scalar sqrt` | `neon` | 2.82 | 2.92 | 0.97× |
| `scalar min/max` | `neon` | 0.72 | 0.86 | 0.84× |
| `vec2 a+b` | `neon` | 0.68 | 0.79 | 0.87× |
| `vec2 -a` | `neon` | 0.00 | 0.89 | — |
| `vec2 a*s` | `neon` | 0.85 | 1.66 | 0.51× |
| `vec2 a/s` | `neon` | 1.91 | 2.56 | 0.75× |
| `vec2 a*b` | `neon` | 0.82 | 0.89 | 0.93× |
| `vec2 a/b` | `neon` | 1.77 | 2.42 | 0.73× |
| `vec2 dot` | `neon` | 1.31 | 1.36 | 0.97× |
| `vec2 len` | `neon` | 3.42 | 3.20 | 1.07× |
| `vec2 norm` | `neon` | 5.87 | 6.72 | 0.87× |
| `vec2 clamp` | `neon` | 1.84 | 0.95 | 1.94× |
| `vec2 emin/emax` | `neon` | 0.92 | 0.43 | 2.14× |
| `vec2 element` | `neon` | -0.01 | -0.62 | — |
| `vec2 build` | `neon` | -0.13 | -0.98 | — |
| `vec2 rot_90` | `neon` | 0.88 | 1.29 | 0.68× |
| `vec3 a+b` | `neon` | 0.57 | 0.51 | 1.11× |
| `vec3 -a` | `neon` | 0.00 | 0.66 | — |
| `vec3 a*s` | `neon` | 0.72 | 1.08 | 0.67× |
| `vec3 a/s` | `neon` | 1.66 | 1.95 | 0.85× |
| `vec3 a*b` | `neon` | 0.72 | 0.72 | 1.00× |
| `vec3 a/b` | `neon` | 1.64 | 2.08 | 0.79× |
| `vec3 dot` | `neon` | 2.02 | 2.18 | 0.93× |
| `vec3 len` | `neon` | 3.94 | 3.93 | 1.00× |
| `vec3 norm` | `neon` | 6.73 | 6.76 | 0.99× |
| `vec3 clamp` | `neon` | 1.87 | 0.90 | 2.07× |
| `vec3 emin/emax` | `neon` | 0.95 | 0.43 | 2.19× |
| `vec3 element` | `neon` | -0.01 | -0.62 | — |
| `vec3 build` | `neon` | -0.21 | -1.05 | — |
| `vec3 cross` | `neon` | 0.18 | 2.46 | 0.08× |
| `vec4 a+b` | `neon` | 0.51 | 0.52 | 0.98× |
| `vec4 -a` | `neon` | 0.00 | 0.00 | — |
| `vec4 a*s` | `neon` | 0.72 | 0.73 | 0.98× |
| `vec4 a/s` | `neon` | 1.52 | 1.64 | 0.93× |
| `vec4 a*b` | `neon` | 0.68 | 0.72 | 0.94× |
| `vec4 a/b` | `neon` | 1.61 | 1.59 | 1.01× |
| `vec4 dot` | `neon` | 2.07 | 3.23 | 0.64× |
| `vec4 len` | `neon` | 4.32 | 5.30 | 0.82× |
| `vec4 norm` | `neon` | 6.99 | 6.97 | 1.00× |
| `vec4 clamp` | `neon` | 1.80 | 0.95 | 1.90× |
| `vec4 emin/emax` | `neon` | 0.94 | 0.43 | 2.18× |
| `vec4 element` | `neon` | -0.01 | -0.62 | — |
| `vec4 build` | `neon` | 0.00 | -0.93 | — |
| `vec4 from vec3` | `neon` | -0.00 | -0.96 | — |
| `vec3 from vec4` | `neon` | -0.25 | -1.11 | — |
| `quat a+b` | `neon` | 0.51 | 0.51 | 1.00× |
| `quat a*s` | `neon` | 0.72 | 0.72 | 1.00× |
| `quat a*b` | `neon` | 2.43 | 2.31 | 1.05× |
| `quat dot` | `neon` | 2.19 | 3.18 | 0.69× |
| `quat norm` | `neon` | 7.39 | 6.96 | 1.06× |
| `quat rotate` | `neon` | 4.89 | 7.43 | 0.66× |
| `quat rotate_fast` | `neon` | 4.20 | 5.60 | 0.75× |
| `quat conj` | `neon` | 0.00 | 0.49 | 0.00× |
| `quat build` | `neon` | -0.00 | -0.70 | — |
| `quat from angle` | `neon` | 18.97 | 19.40 | 0.98× |
| `mat2 a+b` | `neon` | 0.51 | 0.51 | 1.00× |
| `mat2 a*s` | `neon` | 0.72 | 0.72 | 1.00× |
| `mat2 a*b` | `neon` | 2.10 | 2.10 | 1.00× |
| `mat2 m*v` | `neon` | 1.48 | 1.61 | 0.92× |
| `mat2 v*m` | `neon` | 2.13 | 1.64 | 1.30× |
| `mat2 transpose` | `neon` | 1.13 | 1.10 | 1.02× |
| `mat2 determinant` | `neon` | 1.65 | 2.52 | 0.65× |
| `mat2 inverse` | `neon` | 4.18 | 4.61 | 0.91× |
| `mat2 build` | `neon` | -0.10 | -0.85 | — |
| `mat3 a+b` | `neon` | 0.68 | 0.63 | 1.08× |
| `mat3 a*s` | `neon` | 0.77 | 1.19 | 0.64× |
| `mat3 a*b` | `neon` | 2.48 | 3.04 | 0.82× |
| `mat3 m*v` | `neon` | 2.29 | 3.03 | 0.76× |
| `mat3 v*m` | `neon` | 3.01 | 3.03 | 0.99× |
| `mat3 transpose` | `neon` | 0.52 | 1.26 | 0.41× |
| `mat3 determinant` | `neon` | 5.13 | 5.68 | 0.90× |
| `mat3 inverse` | `neon` | 6.27 | 9.00 | 0.70× |
| `mat3 row` | `neon` | -0.31 | -1.05 | — |
| `mat3 build` | `neon` | 0.17 | -1.66 | — |
| `mat4 a+b` | `neon` | 0.63 | 0.63 | 1.00× |
| `mat4 a*s` | `neon` | 0.75 | 0.75 | 1.00× |
| `mat4 a*b` | `neon` | 3.55 | 3.49 | 1.02× |
| `mat4 m*v` | `neon` | 3.11 | 3.49 | 0.89× |
| `mat4 v*m` | `neon` | 3.48 | 3.28 | 1.06× |
| `mat4 transpose` | `neon` | 0.72 | 1.32 | 0.55× |
| `mat4 determinant` | `neon` | 5.82 | 6.96 | 0.84× |
| `mat4 inverse` | `neon` | 10.55 | 12.66 | 0.83× |
| `mat4 build` | `neon` | -1.12 | -2.08 | — |

### float (op in kernels)

| Operation | Code | Scalar (ns) | NEON (ns) | Speedup |
|---|---|---:|---:|---:|
| `scalar +-*` | `neon` | -0.02 | 0.03 | — |
| `scalar /` | `neon` | 0.15 | 0.02 | 7.55× |
| `scalar sqrt` | `neon` | 0.15 | 0.02 | 7.55× |
| `scalar min/max` | `neon` | 0.07 | 0.02 | 3.38× |
| `vec2 a+b` | `neon` | 0.02 | 0.01 | 3.80× |
| `vec2 a*s` | `neon` | 0.01 | 0.01 | 1.00× |
| `vec2 a/b` | `neon` | 0.02 | 0.02 | 1.05× |
| `vec2 dot` | `neon` | 0.02 | 0.02 | 1.00× |
| `vec2 len` | `neon` | 0.19 | 0.02 | 9.95× |
| `vec2 norm` | `neon` | 0.32 | 0.02 | 15.10× |
| `vec2 clamp` | `neon` | 0.02 | 0.02 | 1.05× |
| `vec2 element` | `neon` | 0.02 | 0.02 | 0.81× |
| `vec2 build` | `neon` | 0.02 | 0.02 | 1.06× |
| `vec2 rot_90` | `neon` | 0.04 | 0.02 | 1.84× |
| `vec3 a+b` | `neon` | 0.03 | 0.04 | 0.57× |
| `vec3 -a` | `neon` | 0.02 | 0.02 | 0.95× |
| `vec3 a*s` | `neon` | 0.03 | 0.02 | 1.12× |
| `vec3 a*b` | `neon` | 0.02 | 0.02 | 1.05× |
| `vec3 a/b` | `neon` | 0.02 | 0.02 | 1.00× |
| `vec3 dot` | `neon` | 0.25 | 0.03 | 9.62× |
| `vec3 len` | `neon` | 0.10 | 0.02 | 5.21× |
| `vec3 norm` | `neon` | 0.65 | 0.03 | 21.50× |
| `vec3 clamp` | `neon` | 0.02 | 0.02 | 1.25× |
| `vec3 emin/emax` | `neon` | 0.02 | 0.02 | 1.25× |
| `vec3 element` | `neon` | 0.02 | 0.02 | 1.06× |
| `vec3 build` | `neon` | 0.02 | 0.02 | 1.11× |
| `vec3 cross` | `neon` | 0.02 | 0.03 | 0.85× |
| `vec4 a+b` | `neon` | 0.02 | 0.01 | 3.14× |
| `vec4 a*s` | `neon` | 0.02 | 0.02 | 1.38× |
| `vec4 a/b` | `neon` | 0.02 | 0.01 | 1.67× |
| `vec4 dot` | `neon` | 0.32 | 0.02 | 14.41× |
| `vec4 len` | `neon` | 0.23 | 0.02 | 11.50× |
| `vec4 norm` | `neon` | 0.44 | 0.02 | 21.10× |
| `vec4 clamp` | `neon` | 0.02 | 0.01 | 1.67× |
| `vec4 element` | `neon` | 0.02 | 0.01 | 1.50× |
| `vec4 build` | `neon` | 0.02 | 0.01 | 1.54× |
| `vec4 from vec3` | `neon` | 0.02 | 0.02 | 1.25× |
| `vec3 from vec4` | `neon` | 0.02 | 0.01 | 1.50× |
| `quat a+b` | `neon` | 0.02 | 0.02 | 0.87× |
| `quat a*s` | `neon` | 0.02 | 0.02 | 0.88× |
| `quat a*b` | `neon` | 1.06 | 0.02 | 50.33× |
| `quat dot` | `neon` | 0.32 | 0.02 | 14.50× |
| `quat norm` | `neon` | 0.47 | 0.02 | 22.62× |
| `quat rotate` | `neon` | 1.09 | 0.03 | 41.92× |
| `quat rotate_fast` | `neon` | 0.80 | 0.02 | 38.14× |
| `quat conj` | `neon` | 0.13 | 0.02 | 6.10× |
| `quat build` | `neon` | 0.02 | 0.02 | 1.00× |
| `quat from angle` | `neon` | 3.59 | 3.95 | 0.91× |
| `mat2 a+b` | `neon` | 0.02 | 0.03 | 0.88× |
| `mat2 a*s` | `neon` | 0.02 | 0.02 | 0.92× |
| `mat2 a*b` | `neon` | 0.30 | 0.02 | 13.09× |
| `mat2 m*v` | `neon` | 0.08 | 0.01 | 9.50× |
| `mat2 v*m` | `neon` | 0.02 | 0.02 | 0.95× |
| `mat2 transpose` | `neon` | 0.02 | 0.02 | 0.92× |
| `mat2 determinant` | `neon` | 0.05 | 0.02 | 2.33× |
| `mat2 inverse` | `neon` | 0.42 | 0.02 | 17.38× |
| `mat2 build` | `neon` | 0.02 | 0.02 | 0.95× |
| `mat3 a+b` | `neon` | 0.47 | 0.02 | 21.18× |
| `mat3 a*s` | `neon` | 0.44 | 0.02 | 18.96× |
| `mat3 a*b` | `neon` | 1.17 | 0.02 | 51.04× |
| `mat3 m*v` | `neon` | 0.21 | 0.02 | 8.67× |
| `mat3 v*m` | `neon` | 0.19 | 0.02 | 9.24× |
| `mat3 transpose` | `neon` | 0.02 | 0.02 | 0.88× |
| `mat3 determinant` | `neon` | 0.46 | 0.02 | 22.90× |
| `mat3 inverse` | `neon` | 1.96 | 0.02 | 85.39× |
| `mat3 row` | `neon` | 0.02 | 0.02 | 0.95× |
| `mat3 build` | `neon` | 0.19 | 0.02 | 8.50× |
| `mat4 a+b` | `neon` | 0.02 | 0.02 | 0.95× |
| `mat4 a*s` | `neon` | 0.02 | 0.02 | 0.95× |
| `mat4 a*b` | `neon` | 0.02 | 0.02 | 0.96× |
| `mat4 m*v` | `neon` | 0.55 | 0.02 | 25.18× |
| `mat4 v*m` | `neon` | 0.13 | 0.02 | 6.35× |
| `mat4 transpose` | `neon` | 0.02 | 0.02 | 1.00× |
| `mat4 determinant` | `neon` | 1.58 | 1.24 | 1.27× |
| `mat4 inverse` | `neon` | 7.35 | 5.38 | 1.36× |
| `mat4 build` | `neon` | 0.02 | 0.02 | 0.95× |
| `(input load)` | `neon` | 0.16 | 0.10 | 1.62× |
| `(result store)` | `neon` | 0.04 | 0.03 | 1.54× |
| `(per kernel run)` | `neon` | 0.17 | 0.68 | 0.25× |

### double (kernels)

| Operation | Code | Scalar (ns) | NEON (ns) | Speedup |
|---|---|---:|---:|---:|
| `vertex transform` | `neon` | 2.15 | 2.65 | 0.81× |
| `vertex transform (quat)` | `neon` | 3.27 | 3.50 | 0.93× |
| `vertex transform (quat, rotate_fast)` | `neon` | 2.80 | 3.12 | 0.90× |
| `skinning, 4 bones` | `neon` | 6.89 | 5.55 | 1.24× |
| `skinning (quat, no sqrt)` | `neon` | 6.14 | 5.82 | 1.06× |
| `skinning, orthonormal` | `neon` | 7.32 | 6.79 | 1.08× |
| `skinning, 4 bones (quat)` | `neon` | 9.48 | 9.06 | 1.05× |
| `normal matrix` | `neon` | 3.93 | 3.70 | 1.06× |
| `normal by inverse (row vector)` | `neon` | 3.72 | 3.47 | 1.07× |
| `tangent to world (mirroring)` | `neon` | 3.37 | 3.80 | 0.89× |
| `plane-sphere cull` | `neon` | 7.96 | 9.22 | 0.86× |
| `levels (RGBA)` | `neon` | 1.46 | 0.97 | 1.51× |
| `tone map (Reinhard)` | `neon` | 1.11 | 1.05 | 1.06× |
| `texture coordinates and vignette` | `neon` | 1.20 | 1.10 | 1.10× |
| `face normal and area` | `neon` | 1.38 | 1.50 | 0.92× |
| `ray-triangle` | `neon` | 2.43 | 2.56 | 0.95× |
| `ray-box` | `neon` | 1.37 | 1.63 | 0.84× |
| `ray-sphere` | `neon` | 1.03 | 1.09 | 0.95× |
| `Blinn-Phong` | `neon` | 4.24 | 4.50 | 0.94× |
| `look-at` | `neon` | 4.61 | 4.35 | 1.06× |
| `orbit camera` | `neon` | 10.63 | 11.26 | 0.94× |
| `model-view-projection` | `neon` | 15.42 | 10.88 | 1.42× |
| `project to screen` | `neon` | 1.46 | 1.60 | 0.91× |
| `camera ray` | `neon` | 2.00 | 2.20 | 0.91× |
| `bone chain, quat` | `neon` | 9.05 | 8.83 | 1.03× |
| `bone chain, mat4` | `neon` | 26.26 | 11.36 | 2.31× |
| `pose blend (nlerp)` | `neon` | 1.86 | 1.86 | 1.00× |
| `pose blend (nlerp, vec4)` | `neon` | 1.86 | 1.86 | 1.00× |
| `dual quaternion skinning (vec4)` | `neon` | 11.18 | 11.30 | 0.99× |
| `rigid body step` | `neon` | 3.43 | 2.95 | 1.16× |
| `world inertia` | `neon` | 3.67 | 2.71 | 1.36× |
| `world inertia (quat)` | `neon` | 3.64 | 4.13 | 0.88× |
| `re-orthonormalise` | `neon` | 3.53 | 3.17 | 1.11× |
| `n-body, 3 bodies` | `neon` | 12.98 | 12.51 | 1.04× |
| `damped spring` | `neon` | 1.48 | 1.52 | 0.97× |
| `FEM triangle` | `neon` | 2.60 | 2.51 | 1.03× |
| `FEM tetrahedron` | `neon` | 9.64 | 8.79 | 1.10× |
| `polar decomposition 3x3` | `neon` | 11.82 | 12.60 | 0.94× |
| `polar decomposition 2x2` | `neon` | 3.56 | 3.97 | 0.90× |
| `2D collision` | `neon` | 1.07 | 0.95 | 1.12× |
| `2D normal by inverse` | `neon` | 2.22 | 1.69 | 1.32× |
| `Kalman filter, 4 states` | `neon` | 35.50 | 19.29 | 1.84× |
| `Kalman filter, 2 states` | `neon` | 4.21 | 2.98 | 1.41× |
| `barycentric` | `neon` | 2.38 | 2.32 | 1.02× |
| `closest point on segment` | `neon` | 1.91 | 1.81 | 1.05× |
| `project onto plane` | `neon` | 2.14 | 2.29 | 0.93× |
| `tangent frame` | `neon` | 4.09 | 4.02 | 1.02× |
| `2D scene graph (mat3)` | `neon` | 2.84 | 2.21 | 1.29× |
| `2D scene graph (vec2)` | `neon` | 1.17 | 0.99 | 1.18× |
| `sprite corners (mat2)` | `neon` | 1.41 | 1.20 | 1.17× |
| `sprite corners (vec2)` | `neon` | 1.85 | 1.21 | 1.54× |
| `(all kernels, mean)` | `neon` | 5.35 | 4.56 | 1.17× |
| `(all kernels, geomean)` | `neon` | 3.52 | 3.27 | 1.08× |

### double (throughput model)

| Operation | Code | Scalar (ns) | NEON (ns) | Speedup |
|---|---|---:|---:|---:|
| `vertex transform` | `neon` | 1.37 | 1.38 | 0.99× |
| `vertex transform (quat)` | `neon` | 1.99 | 2.26 | 0.88× |
| `vertex transform (quat, rotate_fast)` | `neon` | 1.53 | 1.86 | 0.82× |
| `skinning, 4 bones` | `neon` | 1.87 | 2.06 | 0.91× |
| `skinning (quat, no sqrt)` | `neon` | 2.81 | 3.08 | 0.91× |
| `skinning, orthonormal` | `neon` | 2.26 | 2.14 | 1.05× |
| `skinning, 4 bones (quat)` | `neon` | 4.69 | 4.94 | 0.95× |
| `normal matrix` | `neon` | 1.07 | 1.23 | 0.87× |
| `normal by inverse (row vector)` | `neon` | 1.04 | 1.16 | 0.90× |
| `tangent to world (mirroring)` | `neon` | 3.61 | 3.51 | 1.03× |
| `plane-sphere cull` | `neon` | 5.22 | 6.06 | 0.86× |
| `levels (RGBA)` | `neon` | 0.31 | 0.36 | 0.85× |
| `tone map (Reinhard)` | `neon` | 0.67 | 0.54 | 1.23× |
| `texture coordinates and vignette` | `neon` | 0.95 | 0.93 | 1.03× |
| `face normal and area` | `neon` | 1.05 | 1.19 | 0.89× |
| `ray-triangle` | `neon` | 1.87 | 1.78 | 1.05× |
| `ray-box` | `neon` | 1.40 | 1.79 | 0.78× |
| `ray-sphere` | `neon` | 1.83 | 1.61 | 1.14× |
| `Blinn-Phong` | `neon` | 2.79 | 2.54 | 1.10× |
| `look-at` | `neon` | 2.36 | 2.34 | 1.01× |
| `orbit camera` | `neon` | 7.09 | 6.74 | 1.05× |
| `model-view-projection` | `neon` | 7.38 | 4.72 | 1.57× |
| `project to screen` | `neon` | 1.32 | 1.63 | 0.81× |
| `camera ray` | `neon` | 1.85 | 1.94 | 0.95× |
| `bone chain, quat` | `neon` | 5.46 | 4.96 | 1.10× |
| `bone chain, mat4` | `neon` | 10.98 | 0.12 | 91.48× |
| `pose blend (nlerp)` | `neon` | 1.46 | 1.44 | 1.01× |
| `pose blend (nlerp, vec4)` | `neon` | 1.46 | 1.33 | 1.10× |
| `dual quaternion skinning (vec4)` | `neon` | 3.60 | 4.17 | 0.86× |
| `rigid body step` | `neon` | 1.48 | 1.17 | 1.26× |
| `world inertia` | `neon` | 0.33 | 0.26 | 1.29× |
| `world inertia (quat)` | `neon` | 2.24 | 2.43 | 0.92× |
| `re-orthonormalise` | `neon` | 1.38 | 1.41 | 0.98× |
| `n-body, 3 bodies` | `neon` | 7.91 | 7.24 | 1.09× |
| `damped spring` | `neon` | 1.34 | 1.23 | 1.09× |
| `FEM triangle` | `neon` | 1.43 | 1.38 | 1.04× |
| `FEM tetrahedron` | `neon` | 1.88 | 2.11 | 0.89× |
| `polar decomposition 3x3` | `neon` | 1.06 | 1.81 | 0.59× |
| `polar decomposition 2x2` | `neon` | 0.85 | 0.89 | 0.96× |
| `2D collision` | `neon` | 0.42 | 0.43 | 0.97× |
| `2D normal by inverse` | `neon` | 0.52 | 0.49 | 1.06× |
| `Kalman filter, 4 states` | `neon` | 12.35 | 6.26 | 1.97× |
| `Kalman filter, 2 states` | `neon` | 0.49 | 0.48 | 1.03× |
| `barycentric` | `neon` | 3.31 | 2.77 | 1.20× |
| `closest point on segment` | `neon` | 1.41 | 1.21 | 1.16× |
| `project onto plane` | `neon` | 0.94 | 0.98 | 0.95× |
| `tangent frame` | `neon` | 2.49 | 2.35 | 1.06× |
| `2D scene graph (mat3)` | `neon` | 0.68 | 0.58 | 1.18× |
| `2D scene graph (vec2)` | `neon` | 1.38 | 1.30 | 1.06× |
| `sprite corners (mat2)` | `neon` | 0.16 | 0.16 | 1.00× |
| `sprite corners (vec2)` | `neon` | 1.81 | 1.70 | 1.06× |
| `(all kernels, mean)` | `neon` | 2.49 | 2.13 | 1.17× |
| `(all kernels, geomean)` | `neon` | 1.68 | 1.51 | 1.11× |

### double (latency model)

| Operation | Code | Scalar (ns) | NEON (ns) | Speedup |
|---|---|---:|---:|---:|
| `vertex transform` | `neon` | 9.74 | 9.99 | 0.98× |
| `vertex transform (quat)` | `neon` | 6.21 | 8.36 | 0.74× |
| `vertex transform (quat, rotate_fast)` | `neon` | 5.49 | 7.46 | 0.74× |
| `skinning, 4 bones` | `neon` | 13.22 | 13.66 | 0.97× |
| `skinning (quat, no sqrt)` | `neon` | 8.65 | 10.89 | 0.79× |
| `skinning, orthonormal` | `neon` | 24.18 | 25.20 | 0.96× |
| `skinning, 4 bones (quat)` | `neon` | 19.71 | 21.83 | 0.90× |
| `normal matrix` | `neon` | 16.84 | 18.42 | 0.91× |
| `normal by inverse (row vector)` | `neon` | 17.02 | 17.82 | 0.95× |
| `tangent to world (mirroring)` | `neon` | 10.34 | 10.77 | 0.96× |
| `plane-sphere cull` | `neon` | 25.29 | 27.66 | 0.91× |
| `levels (RGBA)` | `neon` | 6.15 | 5.76 | 1.07× |
| `tone map (Reinhard)` | `neon` | 9.05 | 8.70 | 1.04× |
| `texture coordinates and vignette` | `neon` | 12.28 | 12.02 | 1.02× |
| `face normal and area` | `neon` | 8.98 | 9.21 | 0.98× |
| `ray-triangle` | `neon` | 6.39 | 6.64 | 0.96× |
| `ray-box` | `neon` | 4.89 | 5.08 | 0.96× |
| `ray-sphere` | `neon` | 7.99 | 8.04 | 0.99× |
| `Blinn-Phong` | `neon` | 21.95 | 22.45 | 0.98× |
| `look-at` | `neon` | 20.09 | 20.59 | 0.98× |
| `orbit camera` | `neon` | 27.34 | 28.52 | 0.96× |
| `model-view-projection` | `neon` | 20.22 | 19.36 | 1.04× |
| `project to screen` | `neon` | 7.15 | 7.75 | 0.92× |
| `camera ray` | `neon` | 12.37 | 14.04 | 0.88× |
| `bone chain, quat` | `neon` | 10.34 | 12.24 | 0.85× |
| `bone chain, mat4` | `neon` | 19.11 | 14.05 | 1.36× |
| `pose blend (nlerp)` | `neon` | 13.09 | 13.47 | 0.97× |
| `pose blend (nlerp, vec4)` | `neon` | 12.69 | 13.70 | 0.93× |
| `dual quaternion skinning (vec4)` | `neon` | 18.41 | 20.66 | 0.89× |
| `rigid body step` | `neon` | 13.00 | 13.34 | 0.97× |
| `world inertia` | `neon` | 7.30 | 7.75 | 0.94× |
| `world inertia (quat)` | `neon` | 12.15 | 16.22 | 0.75× |
| `re-orthonormalise` | `neon` | 19.10 | 19.84 | 0.96× |
| `n-body, 3 bodies` | `neon` | 27.11 | 30.41 | 0.89× |
| `damped spring` | `neon` | 12.06 | 13.38 | 0.90× |
| `FEM triangle` | `neon` | 11.45 | 11.75 | 0.97× |
| `FEM tetrahedron` | `neon` | 15.82 | 17.31 | 0.91× |
| `polar decomposition 3x3` | `neon` | 25.59 | 30.97 | 0.83× |
| `polar decomposition 2x2` | `neon` | 19.77 | 20.48 | 0.97× |
| `2D collision` | `neon` | 11.30 | 12.01 | 0.94× |
| `2D normal by inverse` | `neon` | 13.27 | 13.61 | 0.97× |
| `Kalman filter, 4 states` | `neon` | 31.83 | 28.45 | 1.12× |
| `Kalman filter, 2 states` | `neon` | 12.74 | 13.29 | 0.96× |
| `barycentric` | `neon` | 8.28 | 8.30 | 1.00× |
| `closest point on segment` | `neon` | 12.10 | 12.96 | 0.93× |
| `project onto plane` | `neon` | 12.28 | 13.00 | 0.94× |
| `tangent frame` | `neon` | 18.40 | 20.53 | 0.90× |
| `2D scene graph (mat3)` | `neon` | 4.82 | 5.16 | 0.93× |
| `2D scene graph (vec2)` | `neon` | 4.61 | 4.66 | 0.99× |
| `sprite corners (mat2)` | `neon` | 2.10 | 2.15 | 0.98× |
| `sprite corners (vec2)` | `neon` | 2.31 | 2.33 | 0.99× |
| `(all kernels, mean)` | `neon` | 13.58 | 14.36 | 0.95× |
| `(all kernels, geomean)` | `neon` | 11.67 | 12.37 | 0.94× |

### double (op throughput)

| Operation | Code | Scalar (ns) | NEON (ns) | Speedup |
|---|---|---:|---:|---:|
| `scalar +-*` | `neon` | 0.13 | 0.12 | 1.04× |
| `scalar /` | `neon` | 0.12 | 0.12 | 0.99× |
| `scalar sqrt` | `neon` | 0.34 | 0.34 | 1.01× |
| `scalar min/max` | `neon` | 0.13 | 0.12 | 1.02× |
| `vec2 a+b` | `neon` | -0.23 | -0.23 | — |
| `vec2 -a` | `neon` | -0.22 | -0.23 | — |
| `vec2 a*s` | `neon` | -0.19 | -0.21 | — |
| `vec2 a/s` | `neon` | -0.00 | -0.23 | — |
| `vec2 a*b` | `neon` | -0.24 | -0.23 | — |
| `vec2 a/b` | `neon` | -0.23 | -0.23 | — |
| `vec2 dot` | `neon` | 0.13 | 0.18 | 0.70× |
| `vec2 len` | `neon` | 0.35 | 0.34 | 1.03× |
| `vec2 norm` | `neon` | 0.19 | 0.15 | 1.27× |
| `vec2 clamp` | `neon` | -0.21 | -0.23 | — |
| `vec2 emin/emax` | `neon` | -0.22 | -0.24 | — |
| `vec2 element` | `neon` | 0.18 | 0.17 | 1.08× |
| `vec2 build` | `neon` | -0.26 | -0.22 | — |
| `vec2 rot_90` | `neon` | -0.09 | -0.23 | — |
| `vec3 a+b` | `neon` | -0.00 | -0.14 | — |
| `vec3 -a` | `neon` | -0.00 | -0.23 | — |
| `vec3 a*s` | `neon` | -0.00 | -0.01 | — |
| `vec3 a/s` | `neon` | -0.00 | -0.00 | — |
| `vec3 a*b` | `neon` | -0.00 | -0.14 | — |
| `vec3 a/b` | `neon` | -0.00 | -0.01 | — |
| `vec3 dot` | `neon` | 0.29 | 0.20 | 1.49× |
| `vec3 len` | `neon` | 0.34 | 0.34 | 1.01× |
| `vec3 norm` | `neon` | 0.48 | 0.47 | 1.03× |
| `vec3 clamp` | `neon` | 0.04 | -0.01 | — |
| `vec3 emin/emax` | `neon` | -0.01 | -0.14 | — |
| `vec3 element` | `neon` | 0.13 | 0.19 | 0.65× |
| `vec3 build` | `neon` | -0.13 | -0.14 | — |
| `vec3 cross` | `neon` | 0.06 | 0.21 | 0.27× |
| `vec4 a+b` | `neon` | -0.14 | -0.14 | — |
| `vec4 -a` | `neon` | -0.23 | -0.23 | — |
| `vec4 a*s` | `neon` | -0.13 | -0.14 | — |
| `vec4 a/s` | `neon` | 0.00 | -0.01 | — |
| `vec4 a*b` | `neon` | -0.15 | -0.14 | — |
| `vec4 a/b` | `neon` | -0.00 | -0.01 | — |
| `vec4 dot` | `neon` | 0.40 | 0.29 | 1.38× |
| `vec4 len` | `neon` | 0.35 | 0.38 | 0.91× |
| `vec4 norm` | `neon` | 0.50 | 0.49 | 1.01× |
| `vec4 clamp` | `neon` | 0.01 | -0.03 | — |
| `vec4 emin/emax` | `neon` | -0.14 | -0.14 | — |
| `vec4 element` | `neon` | 0.13 | 0.18 | 0.70× |
| `vec4 build` | `neon` | -0.09 | -0.09 | — |
| `vec4 from vec3` | `neon` | -0.18 | -0.14 | — |
| `vec3 from vec4` | `neon` | -0.18 | -0.19 | — |
| `quat a+b` | `neon` | -0.14 | -0.14 | — |
| `quat a*s` | `neon` | -0.14 | -0.15 | — |
| `quat a*b` | `neon` | 0.68 | 0.38 | 1.77× |
| `quat dot` | `neon` | 0.40 | 0.40 | 0.99× |
| `quat norm` | `neon` | 0.50 | 0.49 | 1.02× |
| `quat rotate` | `neon` | 0.98 | 1.11 | 0.88× |
| `quat rotate_fast` | `neon` | 0.75 | 0.91 | 0.82× |
| `quat conj` | `neon` | -0.01 | -0.23 | — |
| `quat build` | `neon` | -0.14 | -0.19 | — |
| `quat from angle` | `neon` | 2.39 | 2.31 | 1.04× |
| `mat2 a+b` | `neon` | -0.14 | -0.14 | — |
| `mat2 a*s` | `neon` | -0.13 | -0.14 | — |
| `mat2 a*b` | `neon` | 0.03 | -0.14 | — |
| `mat2 m*v` | `neon` | -0.04 | -0.22 | — |
| `mat2 v*m` | `neon` | -0.17 | -0.23 | — |
| `mat2 transpose` | `neon` | -0.05 | -0.24 | — |
| `mat2 determinant` | `neon` | 0.20 | 0.17 | 1.19× |
| `mat2 inverse` | `neon` | 0.23 | 0.24 | 0.95× |
| `mat2 build` | `neon` | -0.22 | -0.23 | — |
| `mat3 a+b` | `neon` | -0.09 | -0.69 | — |
| `mat3 a*s` | `neon` | -0.09 | -0.09 | — |
| `mat3 a*b` | `neon` | -0.09 | -0.09 | — |
| `mat3 m*v` | `neon` | 0.27 | 0.20 | 1.38× |
| `mat3 v*m` | `neon` | 0.27 | 0.15 | 1.78× |
| `mat3 transpose` | `neon` | -0.59 | -0.24 | — |
| `mat3 determinant` | `neon` | 0.57 | 0.57 | 1.00× |
| `mat3 inverse` | `neon` | 0.29 | 0.54 | 0.54× |
| `mat3 row` | `neon` | -0.17 | -0.20 | — |
| `mat3 build` | `neon` | -0.47 | -0.84 | — |
| `mat4 a+b` | `neon` | -0.52 | -0.52 | — |
| `mat4 a*s` | `neon` | -0.84 | -0.87 | — |
| `mat4 a*b` | `neon` | 1.83 | -0.02 | — |
| `mat4 m*v` | `neon` | 0.59 | 0.69 | 0.86× |
| `mat4 v*m` | `neon` | 0.32 | 0.32 | 0.98× |
| `mat4 transpose` | `neon` | -0.94 | -0.92 | — |
| `mat4 determinant` | `neon` | 2.08 | 1.84 | 1.13× |
| `mat4 inverse` | `neon` | 3.73 | 4.68 | 0.80× |
| `mat4 build` | `neon` | -0.89 | -0.89 | — |

### double (op latency)

| Operation | Code | Scalar (ns) | NEON (ns) | Speedup |
|---|---|---:|---:|---:|
| `scalar +-*` | `neon` | 0.72 | 0.72 | 1.00× |
| `scalar /` | `neon` | 2.10 | 2.10 | 1.00× |
| `scalar sqrt` | `neon` | 2.75 | 2.75 | 1.00× |
| `scalar min/max` | `neon` | 0.51 | 0.54 | 0.94× |
| `vec2 a+b` | `neon` | 0.50 | 0.51 | 0.99× |
| `vec2 -a` | `neon` | 0.00 | 0.00 | — |
| `vec2 a*s` | `neon` | 0.69 | 0.71 | 0.97× |
| `vec2 a/s` | `neon` | 2.10 | 2.09 | 1.00× |
| `vec2 a*b` | `neon` | 0.68 | 0.71 | 0.95× |
| `vec2 a/b` | `neon` | 2.08 | 2.08 | 1.00× |
| `vec2 dot` | `neon` | 1.52 | 2.08 | 0.73× |
| `vec2 len` | `neon` | 4.47 | 4.60 | 0.97× |
| `vec2 norm` | `neon` | 6.97 | 7.09 | 0.98× |
| `vec2 clamp` | `neon` | 1.86 | 0.95 | 1.97× |
| `vec2 emin/emax` | `neon` | 0.94 | 0.41 | 2.33× |
| `vec2 element` | `neon` | 0.18 | 0.17 | 1.08× |
| `vec2 build` | `neon` | -0.26 | -0.22 | — |
| `vec2 rot_90` | `neon` | 1.11 | 1.11 | 1.00× |
| `vec3 a+b` | `neon` | 0.59 | 0.57 | 1.03× |
| `vec3 -a` | `neon` | 0.00 | 0.62 | — |
| `vec3 a*s` | `neon` | 0.71 | 1.19 | 0.60× |
| `vec3 a/s` | `neon` | 2.09 | 2.58 | 0.81× |
| `vec3 a*b` | `neon` | 0.71 | 0.73 | 0.98× |
| `vec3 a/b` | `neon` | 2.09 | 2.58 | 0.81× |
| `vec3 dot` | `neon` | 1.99 | 2.03 | 0.98× |
| `vec3 len` | `neon` | 4.52 | 4.85 | 0.93× |
| `vec3 norm` | `neon` | 7.41 | 7.42 | 1.00× |
| `vec3 clamp` | `neon` | 1.87 | 0.96 | 1.94× |
| `vec3 emin/emax` | `neon` | 0.95 | 0.50 | 1.89× |
| `vec3 element` | `neon` | 0.13 | 0.19 | 0.65× |
| `vec3 build` | `neon` | -0.13 | -0.14 | — |
| `vec3 cross` | `neon` | 0.99 | 1.22 | 0.81× |
| `vec4 a+b` | `neon` | 0.57 | 0.57 | 0.99× |
| `vec4 -a` | `neon` | 0.00 | 0.00 | — |
| `vec4 a*s` | `neon` | 0.75 | 0.75 | 1.00× |
| `vec4 a/s` | `neon` | 1.98 | 2.11 | 0.94× |
| `vec4 a*b` | `neon` | 0.73 | 0.73 | 1.00× |
| `vec4 a/b` | `neon` | 2.10 | 2.11 | 1.00× |
| `vec4 dot` | `neon` | 2.26 | 3.06 | 0.74× |
| `vec4 len` | `neon` | 5.31 | 5.54 | 0.96× |
| `vec4 norm` | `neon` | 7.89 | 8.06 | 0.98× |
| `vec4 clamp` | `neon` | 1.89 | 0.96 | 1.96× |
| `vec4 emin/emax` | `neon` | 0.96 | 0.50 | 1.92× |
| `vec4 element` | `neon` | 0.13 | 0.18 | 0.70× |
| `vec4 build` | `neon` | -0.09 | -0.09 | — |
| `vec4 from vec3` | `neon` | -0.18 | -0.14 | — |
| `vec3 from vec4` | `neon` | -0.18 | -0.19 | — |
| `quat a+b` | `neon` | 0.56 | 0.60 | 0.95× |
| `quat a*s` | `neon` | 0.75 | 0.75 | 1.00× |
| `quat a*b` | `neon` | 2.42 | 2.54 | 0.96× |
| `quat dot` | `neon` | 2.45 | 2.98 | 0.82× |
| `quat norm` | `neon` | 8.10 | 7.89 | 1.03× |
| `quat rotate` | `neon` | 4.91 | 6.60 | 0.74× |
| `quat rotate_fast` | `neon` | 4.19 | 5.69 | 0.74× |
| `quat conj` | `neon` | 0.00 | 0.45 | 0.01× |
| `quat build` | `neon` | -0.14 | -0.19 | — |
| `quat from angle` | `neon` | 17.98 | 17.38 | 1.03× |
| `mat2 a+b` | `neon` | 0.57 | 0.61 | 0.94× |
| `mat2 a*s` | `neon` | 0.75 | 0.76 | 0.99× |
| `mat2 a*b` | `neon` | 1.60 | 1.65 | 0.97× |
| `mat2 m*v` | `neon` | 1.60 | 1.64 | 0.98× |
| `mat2 v*m` | `neon` | 1.66 | 1.64 | 1.01× |
| `mat2 transpose` | `neon` | 0.63 | 0.59 | 1.08× |
| `mat2 determinant` | `neon` | 1.62 | 2.50 | 0.65× |
| `mat2 inverse` | `neon` | 4.64 | 4.88 | 0.95× |
| `mat2 build` | `neon` | -0.22 | -0.23 | — |
| `mat3 a+b` | `neon` | 0.69 | 0.69 | 1.00× |
| `mat3 a*s` | `neon` | 0.74 | 1.21 | 0.62× |
| `mat3 a*b` | `neon` | 2.48 | 2.59 | 0.96× |
| `mat3 m*v` | `neon` | 2.33 | 2.57 | 0.91× |
| `mat3 v*m` | `neon` | 3.02 | 2.57 | 1.18× |
| `mat3 transpose` | `neon` | 0.52 | 0.60 | 0.86× |
| `mat3 determinant` | `neon` | 5.17 | 5.41 | 0.95× |
| `mat3 inverse` | `neon` | 6.58 | 7.83 | 0.84× |
| `mat3 row` | `neon` | -0.17 | -0.20 | — |
| `mat3 build` | `neon` | -0.47 | -0.84 | — |
| `mat4 a+b` | `neon` | 0.69 | 0.69 | 1.00× |
| `mat4 a*s` | `neon` | 0.83 | 0.82 | 1.00× |
| `mat4 a*b` | `neon` | 4.78 | 3.51 | 1.36× |
| `mat4 m*v` | `neon` | 3.11 | 3.54 | 0.88× |
| `mat4 v*m` | `neon` | 3.95 | 3.49 | 1.13× |
| `mat4 transpose` | `neon` | 0.65 | 0.80 | 0.81× |
| `mat4 determinant` | `neon` | 5.71 | 6.04 | 0.94× |
| `mat4 inverse` | `neon` | 10.66 | 12.34 | 0.86× |
| `mat4 build` | `neon` | -0.89 | -0.89 | — |

### double (op in kernels)

| Operation | Code | Scalar (ns) | NEON (ns) | Speedup |
|---|---|---:|---:|---:|
| `scalar +-*` | `neon` | -0.04 | 0.01 | — |
| `scalar /` | `neon` | 0.16 | 0.17 | 0.91× |
| `scalar sqrt` | `neon` | 0.15 | 0.20 | 0.78× |
| `scalar min/max` | `neon` | 0.04 | 0.07 | 0.58× |
| `vec2 a+b` | `neon` | 0.02 | 0.01 | 1.14× |
| `vec2 a*s` | `neon` | 0.02 | 0.01 | 1.07× |
| `vec2 a/b` | `neon` | 0.02 | 0.02 | 1.00× |
| `vec2 dot` | `neon` | 0.12 | 0.17 | 0.71× |
| `vec2 len` | `neon` | 0.28 | 0.21 | 1.32× |
| `vec2 norm` | `neon` | 0.21 | 0.15 | 1.39× |
| `vec2 clamp` | `neon` | 0.02 | 0.02 | 1.00× |
| `vec2 element` | `neon` | -0.00 | -0.03 | — |
| `vec2 build` | `neon` | 0.02 | 0.02 | 1.00× |
| `vec2 rot_90` | `neon` | 0.02 | 0.02 | 1.00× |
| `vec3 a+b` | `neon` | 0.02 | 0.02 | 0.96× |
| `vec3 -a` | `neon` | 0.02 | 0.02 | 1.00× |
| `vec3 a*s` | `neon` | 0.03 | 0.03 | 1.00× |
| `vec3 a*b` | `neon` | 0.02 | 0.02 | 0.95× |
| `vec3 a/b` | `neon` | 0.02 | 0.02 | 1.00× |
| `vec3 dot` | `neon` | 0.27 | 0.21 | 1.26× |
| `vec3 len` | `neon` | 0.02 | 0.07 | 0.24× |
| `vec3 norm` | `neon` | 0.81 | 0.81 | 1.01× |
| `vec3 clamp` | `neon` | 0.04 | 0.02 | 2.20× |
| `vec3 emin/emax` | `neon` | 0.02 | 0.02 | 0.95× |
| `vec3 element` | `neon` | 0.04 | 0.08 | 0.52× |
| `vec3 build` | `neon` | 0.02 | 0.02 | 1.00× |
| `vec3 cross` | `neon` | 0.06 | 0.29 | 0.22× |
| `vec4 a+b` | `neon` | 0.02 | 0.02 | 1.11× |
| `vec4 a*s` | `neon` | 0.02 | 0.02 | 1.05× |
| `vec4 a/b` | `neon` | 0.02 | 0.02 | 1.05× |
| `vec4 dot` | `neon` | 0.60 | 0.40 | 1.49× |
| `vec4 len` | `neon` | 0.40 | 0.44 | 0.90× |
| `vec4 norm` | `neon` | 0.52 | 0.57 | 0.90× |
| `vec4 clamp` | `neon` | 0.02 | 0.02 | 1.05× |
| `vec4 element` | `neon` | 0.05 | 0.00 | 26.50× |
| `vec4 build` | `neon` | 0.02 | 0.02 | 1.05× |
| `vec4 from vec3` | `neon` | 0.02 | 0.02 | 1.05× |
| `vec3 from vec4` | `neon` | 0.02 | 0.02 | 1.05× |
| `quat a+b` | `neon` | 0.02 | 0.02 | 1.00× |
| `quat a*s` | `neon` | 0.02 | 0.02 | 1.00× |
| `quat a*b` | `neon` | 0.88 | 0.49 | 1.77× |
| `quat dot` | `neon` | 0.49 | 0.46 | 1.05× |
| `quat norm` | `neon` | 0.60 | 0.61 | 1.00× |
| `quat rotate` | `neon` | 1.02 | 1.30 | 0.78× |
| `quat rotate_fast` | `neon` | 0.79 | 1.02 | 0.77× |
| `quat conj` | `neon` | 0.02 | 0.02 | 1.00× |
| `quat build` | `neon` | 0.02 | 0.02 | 1.00× |
| `quat from angle` | `neon` | 3.32 | 3.47 | 0.96× |
| `mat2 a+b` | `neon` | 0.02 | 0.02 | 1.00× |
| `mat2 a*s` | `neon` | 0.02 | 0.02 | 1.00× |
| `mat2 a*b` | `neon` | 0.03 | 0.02 | 1.41× |
| `mat2 m*v` | `neon` | 0.02 | 0.02 | 1.05× |
| `mat2 v*m` | `neon` | 0.02 | 0.02 | 1.00× |
| `mat2 transpose` | `neon` | 0.02 | 0.02 | 1.00× |
| `mat2 determinant` | `neon` | 0.22 | 0.19 | 1.17× |
| `mat2 inverse` | `neon` | 0.52 | 0.54 | 0.96× |
| `mat2 build` | `neon` | 0.02 | 0.02 | 1.00× |
| `mat3 a+b` | `neon` | 0.02 | 0.02 | 1.00× |
| `mat3 a*s` | `neon` | 0.02 | 0.02 | 1.00× |
| `mat3 a*b` | `neon` | 0.02 | 0.02 | 1.00× |
| `mat3 m*v` | `neon` | 0.54 | 0.39 | 1.36× |
| `mat3 v*m` | `neon` | 0.34 | 0.16 | 2.07× |
| `mat3 transpose` | `neon` | 0.02 | 0.02 | 1.05× |
| `mat3 determinant` | `neon` | 0.80 | 0.78 | 1.03× |
| `mat3 inverse` | `neon` | 0.68 | 1.41 | 0.48× |
| `mat3 row` | `neon` | 0.02 | 0.02 | 1.00× |
| `mat3 build` | `neon` | 0.02 | 0.02 | 1.00× |
| `mat4 a+b` | `neon` | 0.02 | 0.02 | 1.00× |
| `mat4 a*s` | `neon` | 0.02 | 0.02 | 1.00× |
| `mat4 a*b` | `neon` | 3.87 | 0.02 | 176.00× |
| `mat4 m*v` | `neon` | 0.29 | 0.75 | 0.39× |
| `mat4 v*m` | `neon` | 0.32 | 0.30 | 1.04× |
| `mat4 transpose` | `neon` | 0.02 | 0.02 | 1.00× |
| `mat4 determinant` | `neon` | 1.69 | 1.68 | 1.00× |
| `mat4 inverse` | `neon` | 5.80 | 8.67 | 0.67× |
| `mat4 build` | `neon` | 0.02 | 0.02 | 1.00× |
| `(input load)` | `neon` | 0.18 | 0.13 | 1.36× |
| `(result store)` | `neon` | 0.07 | 0.09 | 0.76× |
| `(per kernel run)` | `neon` | 0.12 | 0.12 | 0.94× |

### Notes

- `neon (chains-neon-native.txt): float: 51 kernels; measured / throughput model: median 9.73 (2.64-52.88); measured / latency model: median 0.20 (0.07-0.52); measured / fit: median 1.38 (0.44-11.02), rms relative error 48.4%`
- `neon (chains-neon-native.txt): float: fit: R^2 0.2465, residual 2.69 ns, 5.9 effective parameters of 79, standard error per cost 0.029-2.346 ns (median 0.032)`
- `neon (chains-neon-native.txt): float: costs the kernels hardly decide (data share below 50%, the rest is the prior): vec4 from vec3 1%, mat4 m*v 0%, mat3 m*v 0%, vec3 norm 1%, vec3 a*s 8%, quat rotate 1%, vec3 a+b 9%, quat rotate_fast 0%, mat4 a*s 0%, mat4 a+b 0%, vec3 from vec4 1%, quat a*s 1%, quat a+b 0%, quat dot 0%, scalar / 1%, mat3 a*s 0%, mat3 a+b 0%, mat3 row 0%, vec3 dot 4%, vec3 cross 1%, mat3 build 0%, scalar min/max 4%, scalar +-* 21%, quat norm 0%, mat3 inverse 0%, mat3 transpose 0%, mat3 v*m 0%, vec4 element 4%, mat4 determinant 36%, mat4 v*m 0%, vec3 len 1%, vec4 a*s 2%, vec4 dot 0%, vec4 build 1%, vec4 a+b 2%, vec4 a/b 1%, vec4 clamp 1%, vec3 emin/emax 1%, vec3 build 1%, vec3 clamp 1%, vec2 build 1%, vec2 a/b 0%, vec2 clamp 0%, vec2 a+b 9%, vec2 len 0%, vec3 a/b 0%, vec3 a*b 1%, vec3 element 7%, scalar sqrt 0%, vec3 -a 0%, mat4 build 0%, quat a*b 0%, mat4 a*b 0%, vec2 a*s 11%, vec2 element 12%, vec4 norm 0%, vec4 len 0%, quat build 0%, mat3 a*b 1%, quat conj 0%, mat2 build 0%, mat2 transpose 1%, mat2 a*b 1%, mat2 determinant 0%, mat2 a*s 1%, mat2 inverse 1%, mat2 a+b 1%, mat3 determinant 0%, vec2 rot_90 2%, vec2 norm 0%, vec2 dot 0%, mat2 v*m 0%, mat2 m*v 4%, mat4 transpose 0%`
- `neon (chains-neon-native.txt): float: copy loops subtracted from the throughputs, ns per value: scalar 0.87, vec2 1.29, vec3 1.35, vec4 1.26, quat 1.01, mat2 1.09, mat3 2.30, mat4 2.63`
- `neon (chains-neon-native.txt): double: 51 kernels; measured / throughput model: median 1.83 (0.68-94.69); measured / latency model: median 0.25 (0.08-0.81); measured / fit: median 1.08 (0.73-7.81), rms relative error 26.9%`
- `neon (chains-neon-native.txt): double: fit: R^2 0.6075, residual 2.51 ns, 17.1 effective parameters of 79, standard error per cost 0.020-2.009 ns (median 0.021)`
- `neon (chains-neon-native.txt): double: costs the kernels hardly decide (data share below 50%, the rest is the prior): vec4 from vec3 0%, mat3 m*v 18%, vec3 a*s 4%, vec3 a+b 3%, mat4 a*s 0%, mat4 a+b 0%, vec3 from vec4 0%, quat a*s 0%, quat a+b 0%, quat dot 29%, scalar / 17%, mat3 a*s 0%, mat3 a+b 0%, mat3 row 0%, vec3 cross 33%, mat3 build 0%, scalar min/max 31%, quat norm 39%, mat3 inverse 38%, mat3 transpose 0%, mat3 v*m 2%, mat4 v*m 1%, vec4 a*s 1%, vec4 dot 16%, vec4 build 0%, vec4 a+b 1%, vec4 a/b 0%, vec4 clamp 0%, vec3 emin/emax 0%, vec3 build 0%, vec3 clamp 0%, vec2 build 0%, vec2 a/b 0%, vec2 clamp 0%, vec2 a+b 4%, vec2 len 40%, vec3 a/b 0%, vec3 a*b 0%, scalar sqrt 44%, vec3 -a 0%, mat4 build 0%, quat a*b 20%, mat4 a*b 0%, vec2 a*s 2%, vec4 norm 33%, vec4 len 1%, quat build 0%, mat3 a*b 0%, quat conj 0%, mat2 build 0%, mat2 transpose 1%, mat2 a*b 1%, mat2 determinant 5%, mat2 a*s 1%, mat2 inverse 37%, mat2 a+b 1%, mat3 determinant 4%, vec2 rot_90 1%, vec2 norm 16%, vec2 dot 17%, mat2 v*m 0%, mat2 m*v 1%, mat4 transpose 0%`
- `neon (chains-neon-native.txt): double: copy loops subtracted from the throughputs, ns per value: scalar 0.12, vec2 0.53, vec3 0.49, vec4 0.49, quat 0.49, mat2 0.49, mat3 1.85, mat4 1.90`
- `scalar (chains-scalar-native.txt): float: 51 kernels; measured / throughput model: median 2.03 (0.55-59.18); measured / latency model: median 0.28 (0.09-1.27); measured / fit: median 1.08 (0.71-4.67), rms relative error 25.9%`
- `scalar (chains-scalar-native.txt): float: fit: R^2 0.4626, residual 3.87 ns, 17.1 effective parameters of 79, standard error per cost 0.019-1.783 ns (median 0.020)`
- `scalar (chains-scalar-native.txt): float: costs the kernels hardly decide (data share below 50%, the rest is the prior): vec4 from vec3 0%, mat3 m*v 13%, vec3 a*s 4%, vec3 a+b 3%, mat4 a*s 0%, mat4 a+b 0%, vec3 from vec4 0%, quat a*s 0%, quat a+b 0%, quat dot 18%, scalar / 16%, mat3 a*s 45%, mat3 a+b 25%, mat3 row 0%, vec3 cross 1%, mat3 build 3%, scalar min/max 36%, quat norm 29%, mat3 transpose 0%, mat3 v*m 2%, vec4 element 1%, mat4 v*m 0%, vec3 len 32%, vec4 a*s 1%, vec4 dot 13%, vec4 build 0%, vec4 a+b 1%, vec4 a/b 0%, vec4 clamp 0%, vec3 emin/emax 1%, vec3 build 0%, vec3 clamp 0%, vec2 build 0%, vec2 a/b 0%, vec2 clamp 0%, vec2 a+b 23%, vec2 len 19%, vec3 a/b 0%, vec3 a*b 1%, vec3 element 5%, vec3 -a 0%, mat4 build 0%, mat4 a*b 0%, vec2 a*s 6%, vec2 element 7%, vec4 norm 26%, vec4 len 0%, quat build 0%, quat conj 1%, mat2 build 0%, mat2 transpose 1%, mat2 a*b 34%, mat2 determinant 0%, mat2 a*s 1%, mat2 inverse 31%, mat2 a+b 0%, mat3 determinant 2%, vec2 rot_90 10%, vec2 norm 44%, vec2 dot 0%, mat2 v*m 0%, mat2 m*v 36%, mat4 transpose 0%`
- `scalar (chains-scalar-native.txt): float: copy loops subtracted from the throughputs, ns per value: scalar 0.26, vec2 0.37, vec3 0.55, vec4 0.35, quat 0.35, mat2 0.35, mat3 1.14, mat4 1.65`
- `scalar (chains-scalar-native.txt): double: 51 kernels; measured / throughput model: median 1.81 (0.56-11.16); measured / latency model: median 0.28 (0.09-1.37); measured / fit: median 1.06 (0.71-4.57), rms relative error 27.7%`
- `scalar (chains-scalar-native.txt): double: fit: R^2 0.8119, residual 2.73 ns, 17.3 effective parameters of 79, standard error per cost 0.021-2.113 ns (median 0.022)`
- `scalar (chains-scalar-native.txt): double: costs the kernels hardly decide (data share below 50%, the rest is the prior): vec4 from vec3 0%, mat3 m*v 27%, vec3 a*s 4%, vec3 a+b 3%, mat4 a*s 0%, mat4 a+b 0%, vec3 from vec4 0%, quat a*s 0%, quat a+b 0%, quat dot 28%, scalar / 15%, mat3 a*s 0%, mat3 a+b 0%, mat3 row 0%, vec3 cross 3%, mat3 build 0%, scalar min/max 37%, quat norm 37%, mat3 inverse 14%, mat3 transpose 0%, mat3 v*m 4%, vec4 element 39%, mat4 v*m 1%, vec4 a*s 1%, vec4 dot 27%, vec4 build 0%, vec4 a+b 1%, vec4 a/b 0%, vec4 clamp 0%, vec3 emin/emax 0%, vec3 build 0%, vec3 clamp 1%, vec2 build 0%, vec2 a/b 0%, vec2 clamp 0%, vec2 a+b 3%, vec2 len 37%, vec3 a/b 0%, vec3 a*b 0%, scalar sqrt 44%, vec3 -a 0%, mat4 build 0%, quat a*b 41%, vec2 a*s 2%, vec4 norm 31%, vec4 len 1%, quat build 0%, mat3 a*b 0%, quat conj 0%, mat2 build 0%, mat2 transpose 1%, mat2 a*b 1%, mat2 determinant 7%, mat2 a*s 1%, mat2 inverse 33%, mat2 a+b 0%, mat3 determinant 3%, vec2 rot_90 1%, vec2 norm 20%, vec2 dot 7%, mat2 v*m 0%, mat2 m*v 1%, mat4 transpose 0%`
- `scalar (chains-scalar-native.txt): double: copy loops subtracted from the throughputs, ns per value: scalar 0.12, vec2 0.52, vec3 0.48, vec4 0.48, quat 0.48, mat2 0.48, mat3 1.85, mat4 1.90`

## Simulations (`simulate local-to-world --runs 3`)


### float (local-to-world)

| Operation | Code | Scalar (ns) | NEON (ns) | Speedup |
|---|---|---:|---:|---:|
| `local to world, 1 point per object: mat4` | `neon` | 0.94 | 0.84 | 1.12× |
| `local to world, 1 point per object: rotate` | `neon` | 1.80 | 1.41 | 1.28× |
| `local to world, 1 point per object: rotate_fast` | `neon` | 1.58 | 0.96 | 1.65× |
| `local to world, 1 point per object: quat to mat4` | `neon` | 2.27 | 2.74 | 0.83× |
| `local to world, 8 points per object: mat4` | `neon` | 0.70 | 0.35 | 1.99× |
| `local to world, 8 points per object: rotate` | `neon` | 1.65 | 1.25 | 1.32× |
| `local to world, 8 points per object: rotate_fast` | `neon` | 1.43 | 0.78 | 1.84× |
| `local to world, 8 points per object: quat to mat4` | `neon` | 0.90 | 0.60 | 1.49× |
| `local to world, 64 points per object: mat4` | `neon` | 0.70 | 0.34 | 2.05× |
| `local to world, 64 points per object: rotate` | `neon` | 1.64 | 1.23 | 1.33× |
| `local to world, 64 points per object: rotate_fast` | `neon` | 1.41 | 0.77 | 1.85× |
| `local to world, 64 points per object: quat to mat4` | `neon` | 0.73 | 0.35 | 2.05× |

### double (local-to-world)

| Operation | Code | Scalar (ns) | NEON (ns) | Speedup |
|---|---|---:|---:|---:|
| `local to world, 1 point per object: mat4` | `neon` | 1.20 | 1.06 | 1.14× |
| `local to world, 1 point per object: rotate` | `neon` | 1.81 | 1.86 | 0.97× |
| `local to world, 1 point per object: rotate_fast` | `neon` | 1.59 | 1.64 | 0.97× |
| `local to world, 1 point per object: quat to mat4` | `neon` | 2.27 | 2.45 | 0.92× |
| `local to world, 8 points per object: mat4` | `neon` | 0.70 | 0.59 | 1.19× |
| `local to world, 8 points per object: rotate` | `neon` | 1.65 | 1.57 | 1.06× |
| `local to world, 8 points per object: rotate_fast` | `neon` | 1.43 | 1.34 | 1.07× |
| `local to world, 8 points per object: quat to mat4` | `neon` | 0.90 | 0.77 | 1.16× |
| `local to world, 64 points per object: mat4` | `neon` | 0.70 | 0.54 | 1.31× |
| `local to world, 64 points per object: rotate` | `neon` | 1.64 | 1.53 | 1.07× |
| `local to world, 64 points per object: rotate_fast` | `neon` | 1.41 | 1.30 | 1.09× |
| `local to world, 64 points per object: quat to mat4` | `neon` | 0.72 | 0.56 | 1.29× |

### Notes

- `neon (simulation-neon-native.txt): float local-to-world: 3 runs per row, the fastest counting; runs took 5.7-46.7 ms`
- `neon (simulation-neon-native.txt): double local-to-world: 3 runs per row, the fastest counting; runs took 9.0-41.7 ms`
- `scalar (simulation-scalar-native.txt): float local-to-world: 3 runs per row, the fastest counting; runs took 11.8-38.3 ms`
- `scalar (simulation-scalar-native.txt): double local-to-world: 3 runs per row, the fastest counting; runs took 11.8-38.3 ms`
