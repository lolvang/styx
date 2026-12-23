# Apple M5 Scalar Baseline Benchmarks

- **Date:** 2026-12-23
- **Machine:** MacBook Pro, Apple M5 (`arm64-apple-darwin27.3.0`, 4 Super + 6 Efficiency cores, 128 B cache lines, 16 KiB pages)
- **Compiler:** Apple clang 17.0.0 (`clang-1700.6.3.2`)
- **Flags:** `-std=c++17 -O3 -DNDEBUG -mcpu=native -DVECMATH_SCALAR=1` (`fma=yes`, `trig=quality`, `simd=exact`)
- **Scheduling:** `QOS_CLASS_USER_INTERACTIVE` (Super core)

All times are in **ns per operation** (or ns per unit for simulations); lower is better.

## Kernels (`bench-chains`)

### float (kernels)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `vertex transform` | `float` | 2.00 |
| `vertex transform (quat)` | `float` | 3.06 |
| `vertex transform (quat, rotate_fast)` | `float` | 2.63 |
| `skinning, 4 bones` | `float` | 10.50 |
| `skinning (quat, no sqrt)` | `float` | 5.62 |
| `skinning, orthonormal` | `float` | 6.58 |
| `skinning, 4 bones (quat)` | `float` | 7.96 |
| `normal matrix` | `float` | 3.42 |
| `normal by inverse (row vector)` | `float` | 3.28 |
| `tangent to world (mirroring)` | `float` | 3.14 |
| `plane-sphere cull` | `float` | 6.98 |
| `levels (RGBA)` | `float` | 1.31 |
| `tone map (Reinhard)` | `float` | 1.05 |
| `texture coordinates and vignette` | `float` | 1.06 |
| `face normal and area` | `float` | 1.27 |
| `ray-triangle` | `float` | 2.29 |
| `ray-box` | `float` | 1.28 |
| `ray-sphere` | `float` | 0.97 |
| `Blinn-Phong` | `float` | 3.74 |
| `look-at` | `float` | 3.45 |
| `orbit camera` | `float` | 10.45 |
| `model-view-projection` | `float` | 10.90 |
| `project to screen` | `float` | 1.36 |
| `camera ray` | `float` | 1.86 |
| `bone chain, quat` | `float` | 8.52 |
| `bone chain, mat4` | `float` | 6.92 |
| `pose blend (nlerp)` | `float` | 1.59 |
| `pose blend (nlerp, vec4)` | `float` | 1.57 |
| `dual quaternion skinning (vec4)` | `float` | 10.22 |
| `rigid body step` | `float` | 3.20 |
| `world inertia` | `float` | 3.45 |
| `world inertia (quat)` | `float` | 3.42 |
| `re-orthonormalise` | `float` | 2.97 |
| `n-body, 3 bodies` | `float` | 11.75 |
| `damped spring` | `float` | 1.36 |
| `FEM triangle` | `float` | 2.50 |
| `FEM tetrahedron` | `float` | 8.90 |
| `polar decomposition 3x3` | `float` | 10.81 |
| `polar decomposition 2x2` | `float` | 3.04 |
| `2D collision` | `float` | 0.97 |
| `2D normal by inverse` | `float` | 1.95 |
| `Kalman filter, 4 states` | `float` | 31.71 |
| `Kalman filter, 2 states` | `float` | 3.83 |
| `barycentric` | `float` | 2.23 |
| `closest point on segment` | `float` | 1.78 |
| `project onto plane` | `float` | 1.96 |
| `tangent frame` | `float` | 3.79 |
| `2D scene graph (mat3)` | `float` | 2.63 |
| `2D scene graph (vec2)` | `float` | 1.09 |
| `sprite corners (mat2)` | `float` | 1.33 |
| `sprite corners (vec2)` | `float` | 1.75 |
| `(all kernels, mean)` | `float` | 4.54 |
| `(all kernels, geomean)` | `float` | 3.14 |

### float (throughput model)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `vertex transform` | `float` | 1.33 |
| `vertex transform (quat)` | `float` | 1.92 |
| `vertex transform (quat, rotate_fast)` | `float` | 1.49 |
| `skinning, 4 bones` | `float` | 1.81 |
| `skinning (quat, no sqrt)` | `float` | 2.52 |
| `skinning, orthonormal` | `float` | 4.55 |
| `skinning, 4 bones (quat)` | `float` | 3.40 |
| `normal matrix` | `float` | 1.53 |
| `normal by inverse (row vector)` | `float` | 1.50 |
| `tangent to world (mirroring)` | `float` | 3.03 |
| `plane-sphere cull` | `float` | 4.23 |
| `levels (RGBA)` | `float` | 0.20 |
| `tone map (Reinhard)` | `float` | 0.45 |
| `texture coordinates and vignette` | `float` | 0.53 |
| `face normal and area` | `float` | 0.81 |
| `ray-triangle` | `float` | 0.96 |
| `ray-box` | `float` | 0.44 |
| `ray-sphere` | `float` | 1.15 |
| `Blinn-Phong` | `float` | 2.06 |
| `look-at` | `float` | 1.67 |
| `orbit camera` | `float` | 7.14 |
| `model-view-projection` | `float` | 3.65 |
| `project to screen` | `float` | 0.87 |
| `camera ray` | `float` | 1.47 |
| `bone chain, quat` | `float` | 5.32 |
| `bone chain, mat4` | `float` | 0.12 |
| `pose blend (nlerp)` | `float` | 0.82 |
| `pose blend (nlerp, vec4)` | `float` | 0.74 |
| `dual quaternion skinning (vec4)` | `float` | 2.13 |
| `rigid body step` | `float` | 1.26 |
| `world inertia` | `float` | 1.07 |
| `world inertia (quat)` | `float` | 2.21 |
| `re-orthonormalise` | `float` | 1.17 |
| `n-body, 3 bodies` | `float` | 6.28 |
| `damped spring` | `float` | 0.76 |
| `FEM triangle` | `float` | 1.15 |
| `FEM tetrahedron` | `float` | 4.06 |
| `polar decomposition 3x3` | `float` | 4.59 |
| `polar decomposition 2x2` | `float` | 0.58 |
| `2D collision` | `float` | 0.32 |
| `2D normal by inverse` | `float` | 0.44 |
| `Kalman filter, 4 states` | `float` | 4.94 |
| `Kalman filter, 2 states` | `float` | 0.83 |
| `barycentric` | `float` | 1.72 |
| `closest point on segment` | `float` | 0.64 |
| `project onto plane` | `float` | 0.74 |
| `tangent frame` | `float` | 1.25 |
| `2D scene graph (mat3)` | `float` | 0.72 |
| `2D scene graph (vec2)` | `float` | 0.40 |
| `sprite corners (mat2)` | `float` | 0.16 |
| `sprite corners (vec2)` | `float` | 0.50 |
| `(all kernels, mean)` | `float` | 1.84 |
| `(all kernels, geomean)` | `float` | 1.23 |

### float (latency model)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `vertex transform` | `float` | 8.52 |
| `vertex transform (quat)` | `float` | 5.94 |
| `vertex transform (quat, rotate_fast)` | `float` | 5.16 |
| `skinning, 4 bones` | `float` | 11.59 |
| `skinning (quat, no sqrt)` | `float` | 8.06 |
| `skinning, orthonormal` | `float` | 21.41 |
| `skinning, 4 bones (quat)` | `float` | 18.00 |
| `normal matrix` | `float` | 14.90 |
| `normal by inverse (row vector)` | `float` | 15.06 |
| `tangent to world (mirroring)` | `float` | 9.11 |
| `plane-sphere cull` | `float` | 23.78 |
| `levels (RGBA)` | `float` | 5.04 |
| `tone map (Reinhard)` | `float` | 9.44 |
| `texture coordinates and vignette` | `float` | 11.72 |
| `face normal and area` | `float` | 7.36 |
| `ray-triangle` | `float` | 6.50 |
| `ray-box` | `float` | 4.02 |
| `ray-sphere` | `float` | 9.06 |
| `Blinn-Phong` | `float` | 20.67 |
| `look-at` | `float` | 17.16 |
| `orbit camera` | `float` | 27.99 |
| `model-view-projection` | `float` | 16.58 |
| `project to screen` | `float` | 6.85 |
| `camera ray` | `float` | 11.05 |
| `bone chain, quat` | `float` | 9.85 |
| `bone chain, mat4` | `float` | 13.36 |
| `pose blend (nlerp)` | `float` | 11.77 |
| `pose blend (nlerp, vec4)` | `float` | 11.78 |
| `dual quaternion skinning (vec4)` | `float` | 16.48 |
| `rigid body step` | `float` | 11.56 |
| `world inertia` | `float` | 6.86 |
| `world inertia (quat)` | `float` | 11.64 |
| `re-orthonormalise` | `float` | 16.23 |
| `n-body, 3 bodies` | `float` | 29.54 |
| `damped spring` | `float` | 12.37 |
| `FEM triangle` | `float` | 13.14 |
| `FEM tetrahedron` | `float` | 17.16 |
| `polar decomposition 3x3` | `float` | 23.23 |
| `polar decomposition 2x2` | `float` | 18.38 |
| `2D collision` | `float` | 9.99 |
| `2D normal by inverse` | `float` | 11.77 |
| `Kalman filter, 4 states` | `float` | 25.04 |
| `Kalman filter, 2 states` | `float` | 13.28 |
| `barycentric` | `float` | 10.44 |
| `closest point on segment` | `float` | 11.58 |
| `project onto plane` | `float` | 10.46 |
| `tangent frame` | `float` | 16.82 |
| `2D scene graph (mat3)` | `float` | 4.52 |
| `2D scene graph (vec2)` | `float` | 4.41 |
| `sprite corners (mat2)` | `float` | 1.90 |
| `sprite corners (vec2)` | `float` | 2.20 |
| `(all kernels, mean)` | `float` | 12.56 |
| `(all kernels, geomean)` | `float` | 10.84 |

### float (op throughput)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `scalar +-*` | `float` | 0.08 |
| `scalar /` | `float` | 0.12 |
| `scalar sqrt` | `float` | 0.41 |
| `scalar min/max` | `float` | 0.04 |
| `vec2 a+b` | `float` | -0.18 |
| `vec2 -a` | `float` | -0.17 |
| `vec2 a*s` | `float` | -0.17 |
| `vec2 a/s` | `float` | -0.14 |
| `vec2 a*b` | `float` | -0.17 |
| `vec2 a/b` | `float` | -0.17 |
| `vec2 dot` | `float` | -0.00 |
| `vec2 len` | `float` | 0.14 |
| `vec2 norm` | `float` | 0.20 |
| `vec2 clamp` | `float` | -0.17 |
| `vec2 emin/emax` | `float` | -0.17 |
| `vec2 element` | `float` | -0.07 |
| `vec2 build` | `float` | -0.23 |
| `vec2 rot_90` | `float` | -0.06 |
| `vec3 a+b` | `float` | 0.02 |
| `vec3 -a` | `float` | 0.02 |
| `vec3 a*s` | `float` | 0.02 |
| `vec3 a/s` | `float` | 0.02 |
| `vec3 a*b` | `float` | 0.02 |
| `vec3 a/b` | `float` | 0.02 |
| `vec3 dot` | `float` | 0.09 |
| `vec3 len` | `float` | 0.14 |
| `vec3 norm` | `float` | 0.47 |
| `vec3 clamp` | `float` | 0.07 |
| `vec3 emin/emax` | `float` | 0.02 |
| `vec3 element` | `float` | -0.07 |
| `vec3 build` | `float` | -0.10 |
| `vec3 cross` | `float` | 0.07 |
| `vec4 a+b` | `float` | -0.19 |
| `vec4 -a` | `float` | -0.19 |
| `vec4 a*s` | `float` | -0.20 |
| `vec4 a/s` | `float` | -0.14 |
| `vec4 a*b` | `float` | -0.19 |
| `vec4 a/b` | `float` | -0.19 |
| `vec4 dot` | `float` | 0.15 |
| `vec4 len` | `float` | 0.14 |
| `vec4 norm` | `float` | 0.24 |
| `vec4 clamp` | `float` | -0.18 |
| `vec4 emin/emax` | `float` | -0.19 |
| `vec4 element` | `float` | -0.07 |
| `vec4 build` | `float` | -0.05 |
| `vec4 from vec3` | `float` | -0.14 |
| `vec3 from vec4` | `float` | -0.14 |
| `quat a+b` | `float` | -0.15 |
| `quat a*s` | `float` | -0.10 |
| `quat a*b` | `float` | 0.71 |
| `quat dot` | `float` | 0.18 |
| `quat norm` | `float` | 0.29 |
| `quat rotate` | `float` | 0.94 |
| `quat rotate_fast` | `float` | 0.72 |
| `quat conj` | `float` | 0.06 |
| `quat build` | `float` | -0.05 |
| `quat from angle` | `float` | 2.53 |
| `mat2 a+b` | `float` | -0.15 |
| `mat2 a*s` | `float` | -0.15 |
| `mat2 a*b` | `float` | 0.13 |
| `mat2 m*v` | `float` | -0.00 |
| `mat2 v*m` | `float` | -0.13 |
| `mat2 transpose` | `float` | -0.15 |
| `mat2 determinant` | `float` | -0.02 |
| `mat2 inverse` | `float` | 0.13 |
| `mat2 build` | `float` | -0.15 |
| `mat3 a+b` | `float` | 0.37 |
| `mat3 a*s` | `float` | 0.38 |
| `mat3 a*b` | `float` | 0.39 |
| `mat3 m*v` | `float` | 0.27 |
| `mat3 v*m` | `float` | 0.27 |
| `mat3 transpose` | `float` | -0.27 |
| `mat3 determinant` | `float` | 0.35 |
| `mat3 inverse` | `float` | 0.76 |
| `mat3 row` | `float` | -0.20 |
| `mat3 build` | `float` | -0.01 |
| `mat4 a+b` | `float` | -1.22 |
| `mat4 a*s` | `float` | -1.33 |
| `mat4 a*b` | `float` | -0.93 |
| `mat4 m*v` | `float` | 0.57 |
| `mat4 v*m` | `float` | 0.03 |
| `mat4 transpose` | `float` | -1.00 |
| `mat4 determinant` | `float` | 1.76 |
| `mat4 inverse` | `float` | 3.60 |
| `mat4 build` | `float` | -1.36 |

### float (op latency)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `scalar +-*` | `float` | 1.11 |
| `scalar /` | `float` | 2.48 |
| `scalar sqrt` | `float` | 2.82 |
| `scalar min/max` | `float` | 0.50 |
| `vec2 a+b` | `float` | 0.49 |
| `vec2 -a` | `float` | 0.00 |
| `vec2 a*s` | `float` | 0.65 |
| `vec2 a/s` | `float` | 1.55 |
| `vec2 a*b` | `float` | 0.67 |
| `vec2 a/b` | `float` | 1.52 |
| `vec2 dot` | `float` | 1.43 |
| `vec2 len` | `float` | 3.49 |
| `vec2 norm` | `float` | 5.87 |
| `vec2 clamp` | `float` | 1.74 |
| `vec2 emin/emax` | `float` | 0.88 |
| `vec2 element` | `float` | -0.07 |
| `vec2 build` | `float` | -0.23 |
| `vec2 rot_90` | `float` | 1.07 |
| `vec3 a+b` | `float` | 0.55 |
| `vec3 -a` | `float` | 0.00 |
| `vec3 a*s` | `float` | 0.67 |
| `vec3 a/s` | `float` | 1.53 |
| `vec3 a*b` | `float` | 0.67 |
| `vec3 a/b` | `float` | 1.53 |
| `vec3 dot` | `float` | 1.87 |
| `vec3 len` | `float` | 3.91 |
| `vec3 norm` | `float` | 6.33 |
| `vec3 clamp` | `float` | 1.75 |
| `vec3 emin/emax` | `float` | 0.89 |
| `vec3 element` | `float` | -0.07 |
| `vec3 build` | `float` | -0.10 |
| `vec3 cross` | `float` | 0.48 |
| `vec4 a+b` | `float` | 0.48 |
| `vec4 -a` | `float` | 0.00 |
| `vec4 a*s` | `float` | 0.68 |
| `vec4 a/s` | `float` | 1.52 |
| `vec4 a*b` | `float` | 0.68 |
| `vec4 a/b` | `float` | 1.52 |
| `vec4 dot` | `float` | 2.07 |
| `vec4 len` | `float` | 4.12 |
| `vec4 norm` | `float` | 6.94 |
| `vec4 clamp` | `float` | 1.76 |
| `vec4 emin/emax` | `float` | 0.89 |
| `vec4 element` | `float` | -0.07 |
| `vec4 build` | `float` | -0.05 |
| `vec4 from vec3` | `float` | -0.14 |
| `vec3 from vec4` | `float` | -0.14 |
| `quat a+b` | `float` | 0.48 |
| `quat a*s` | `float` | 0.68 |
| `quat a*b` | `float` | 2.29 |
| `quat dot` | `float` | 2.06 |
| `quat norm` | `float` | 6.94 |
| `quat rotate` | `float` | 4.72 |
| `quat rotate_fast` | `float` | 3.94 |
| `quat conj` | `float` | 0.00 |
| `quat build` | `float` | -0.05 |
| `quat from angle` | `float` | 18.21 |
| `mat2 a+b` | `float` | 0.48 |
| `mat2 a*s` | `float` | 0.68 |
| `mat2 a*b` | `float` | 1.97 |
| `mat2 m*v` | `float` | 1.41 |
| `mat2 v*m` | `float` | 1.97 |
| `mat2 transpose` | `float` | 1.03 |
| `mat2 determinant` | `float` | 1.55 |
| `mat2 inverse` | `float` | 3.93 |
| `mat2 build` | `float` | -0.15 |
| `mat3 a+b` | `float` | 0.64 |
| `mat3 a*s` | `float` | 0.72 |
| `mat3 a*b` | `float` | 2.33 |
| `mat3 m*v` | `float` | 2.19 |
| `mat3 v*m` | `float` | 2.84 |
| `mat3 transpose` | `float` | 0.49 |
| `mat3 determinant` | `float` | 4.95 |
| `mat3 inverse` | `float` | 5.89 |
| `mat3 row` | `float` | -0.20 |
| `mat3 build` | `float` | -0.01 |
| `mat4 a+b` | `float` | 0.59 |
| `mat4 a*s` | `float` | 0.70 |
| `mat4 a*b` | `float` | 3.34 |
| `mat4 m*v` | `float` | 2.92 |
| `mat4 v*m` | `float` | 3.28 |
| `mat4 transpose` | `float` | 0.71 |
| `mat4 determinant` | `float` | 5.46 |
| `mat4 inverse` | `float` | 9.90 |
| `mat4 build` | `float` | -1.36 |

### float (op in kernels)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `scalar +-*` | `float` | 0.01 |
| `scalar /` | `float` | 0.16 |
| `scalar sqrt` | `float` | 0.12 |
| `scalar min/max` | `float` | 0.04 |
| `vec2 a+b` | `float` | 0.01 |
| `vec2 a*s` | `float` | 0.01 |
| `vec2 a/b` | `float` | 0.02 |
| `vec2 dot` | `float` | 0.02 |
| `vec2 len` | `float` | 0.12 |
| `vec2 norm` | `float` | 0.24 |
| `vec2 clamp` | `float` | 0.02 |
| `vec2 element` | `float` | 0.02 |
| `vec2 build` | `float` | 0.02 |
| `vec2 rot_90` | `float` | 0.02 |
| `vec3 a+b` | `float` | 0.03 |
| `vec3 -a` | `float` | 0.02 |
| `vec3 a*s` | `float` | 0.03 |
| `vec3 a*b` | `float` | 0.02 |
| `vec3 a/b` | `float` | 0.02 |
| `vec3 dot` | `float` | 0.13 |
| `vec3 len` | `float` | 0.07 |
| `vec3 norm` | `float` | 0.64 |
| `vec3 clamp` | `float` | 0.07 |
| `vec3 emin/emax` | `float` | 0.02 |
| `vec3 element` | `float` | 0.02 |
| `vec3 build` | `float` | 0.02 |
| `vec3 cross` | `float` | 0.09 |
| `vec4 a+b` | `float` | 0.02 |
| `vec4 a*s` | `float` | 0.02 |
| `vec4 a/b` | `float` | 0.02 |
| `vec4 dot` | `float` | 0.21 |
| `vec4 len` | `float` | 0.15 |
| `vec4 norm` | `float` | 0.30 |
| `vec4 clamp` | `float` | 0.02 |
| `vec4 element` | `float` | 0.02 |
| `vec4 build` | `float` | 0.02 |
| `vec4 from vec3` | `float` | 0.02 |
| `vec3 from vec4` | `float` | 0.02 |
| `quat a+b` | `float` | 0.02 |
| `quat a*s` | `float` | 0.02 |
| `quat a*b` | `float` | 0.92 |
| `quat dot` | `float` | 0.23 |
| `quat norm` | `float` | 0.38 |
| `quat rotate` | `float` | 1.00 |
| `quat rotate_fast` | `float` | 0.76 |
| `quat conj` | `float` | 0.06 |
| `quat build` | `float` | 0.02 |
| `quat from angle` | `float` | 3.30 |
| `mat2 a+b` | `float` | 0.02 |
| `mat2 a*s` | `float` | 0.02 |
| `mat2 a*b` | `float` | 0.21 |
| `mat2 m*v` | `float` | 0.02 |
| `mat2 v*m` | `float` | 0.02 |
| `mat2 transpose` | `float` | 0.02 |
| `mat2 determinant` | `float` | 0.02 |
| `mat2 inverse` | `float` | 0.27 |
| `mat2 build` | `float` | 0.02 |
| `mat3 a+b` | `float` | 0.38 |
| `mat3 a*s` | `float` | 0.40 |
| `mat3 a*b` | `float` | 0.81 |
| `mat3 m*v` | `float` | 0.33 |
| `mat3 v*m` | `float` | 0.28 |
| `mat3 transpose` | `float` | 0.02 |
| `mat3 determinant` | `float` | 0.38 |
| `mat3 inverse` | `float` | 1.61 |
| `mat3 row` | `float` | 0.02 |
| `mat3 build` | `float` | 0.02 |
| `mat4 a+b` | `float` | 0.02 |
| `mat4 a*s` | `float` | 0.02 |
| `mat4 a*b` | `float` | 0.02 |
| `mat4 m*v` | `float` | 0.41 |
| `mat4 v*m` | `float` | 0.03 |
| `mat4 transpose` | `float` | 0.02 |
| `mat4 determinant` | `float` | 1.49 |
| `mat4 inverse` | `float` | 6.80 |
| `mat4 build` | `float` | 0.02 |
| `(input load)` | `float` | 0.14 |
| `(result store)` | `float` | 0.06 |
| `(per kernel run)` | `float` | 0.18 |

### double (kernels)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `vertex transform` | `double` | 2.02 |
| `vertex transform (quat)` | `double` | 3.07 |
| `vertex transform (quat, rotate_fast)` | `double` | 2.64 |
| `skinning, 4 bones` | `double` | 6.57 |
| `skinning (quat, no sqrt)` | `double` | 5.68 |
| `skinning, orthonormal` | `double` | 6.79 |
| `skinning, 4 bones (quat)` | `double` | 8.79 |
| `normal matrix` | `double` | 3.70 |
| `normal by inverse (row vector)` | `double` | 3.49 |
| `tangent to world (mirroring)` | `double` | 3.17 |
| `plane-sphere cull` | `double` | 7.48 |
| `levels (RGBA)` | `double` | 1.38 |
| `tone map (Reinhard)` | `double` | 1.05 |
| `texture coordinates and vignette` | `double` | 1.13 |
| `face normal and area` | `double` | 1.30 |
| `ray-triangle` | `double` | 2.29 |
| `ray-box` | `double` | 1.30 |
| `ray-sphere` | `double` | 0.97 |
| `Blinn-Phong` | `double` | 3.99 |
| `look-at` | `double` | 4.34 |
| `orbit camera` | `double` | 10.01 |
| `model-view-projection` | `double` | 14.50 |
| `project to screen` | `double` | 1.37 |
| `camera ray` | `double` | 1.88 |
| `bone chain, quat` | `double` | 8.51 |
| `bone chain, mat4` | `double` | 24.69 |
| `pose blend (nlerp)` | `double` | 1.75 |
| `pose blend (nlerp, vec4)` | `double` | 1.75 |
| `dual quaternion skinning (vec4)` | `double` | 10.73 |
| `rigid body step` | `double` | 3.23 |
| `world inertia` | `double` | 3.54 |
| `world inertia (quat)` | `double` | 3.42 |
| `re-orthonormalise` | `double` | 3.32 |
| `n-body, 3 bodies` | `double` | 12.20 |
| `damped spring` | `double` | 1.39 |
| `FEM triangle` | `double` | 2.44 |
| `FEM tetrahedron` | `double` | 9.07 |
| `polar decomposition 3x3` | `double` | 11.12 |
| `polar decomposition 2x2` | `double` | 3.35 |
| `2D collision` | `double` | 1.00 |
| `2D normal by inverse` | `double` | 2.10 |
| `Kalman filter, 4 states` | `double` | 33.42 |
| `Kalman filter, 2 states` | `double` | 3.95 |
| `barycentric` | `double` | 2.23 |
| `closest point on segment` | `double` | 1.79 |
| `project onto plane` | `double` | 2.01 |
| `tangent frame` | `double` | 3.85 |
| `2D scene graph (mat3)` | `double` | 2.67 |
| `2D scene graph (vec2)` | `double` | 1.12 |
| `sprite corners (mat2)` | `double` | 1.33 |
| `sprite corners (vec2)` | `double` | 1.74 |
| `(all kernels, mean)` | `double` | 5.03 |
| `(all kernels, geomean)` | `double` | 3.31 |

### double (throughput model)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `vertex transform` | `double` | 1.28 |
| `vertex transform (quat)` | `double` | 1.87 |
| `vertex transform (quat, rotate_fast)` | `double` | 1.44 |
| `skinning, 4 bones` | `double` | 1.77 |
| `skinning (quat, no sqrt)` | `double` | 2.67 |
| `skinning, orthonormal` | `double` | 2.15 |
| `skinning, 4 bones (quat)` | `double` | 4.45 |
| `normal matrix` | `double` | 1.00 |
| `normal by inverse (row vector)` | `double` | 0.95 |
| `tangent to world (mirroring)` | `double` | 3.44 |
| `plane-sphere cull` | `double` | 4.92 |
| `levels (RGBA)` | `double` | 0.30 |
| `tone map (Reinhard)` | `double` | 0.64 |
| `texture coordinates and vignette` | `double` | 0.90 |
| `face normal and area` | `double` | 0.99 |
| `ray-triangle` | `double` | 1.78 |
| `ray-box` | `double` | 1.35 |
| `ray-sphere` | `double` | 1.74 |
| `Blinn-Phong` | `double` | 2.65 |
| `look-at` | `double` | 2.23 |
| `orbit camera` | `double` | 6.70 |
| `model-view-projection` | `double` | 6.94 |
| `project to screen` | `double` | 1.25 |
| `camera ray` | `double` | 1.74 |
| `bone chain, quat` | `double` | 5.14 |
| `bone chain, mat4` | `double` | 10.32 |
| `pose blend (nlerp)` | `double` | 1.38 |
| `pose blend (nlerp, vec4)` | `double` | 1.38 |
| `dual quaternion skinning (vec4)` | `double` | 3.45 |
| `rigid body step` | `double` | 1.40 |
| `world inertia` | `double` | 0.31 |
| `world inertia (quat)` | `double` | 2.11 |
| `re-orthonormalise` | `double` | 1.30 |
| `n-body, 3 bodies` | `double` | 7.54 |
| `damped spring` | `double` | 1.27 |
| `FEM triangle` | `double` | 1.29 |
| `FEM tetrahedron` | `double` | 1.78 |
| `polar decomposition 3x3` | `double` | 0.99 |
| `polar decomposition 2x2` | `double` | 0.81 |
| `2D collision` | `double` | 0.41 |
| `2D normal by inverse` | `double` | 0.49 |
| `Kalman filter, 4 states` | `double` | 11.61 |
| `Kalman filter, 2 states` | `double` | 0.48 |
| `barycentric` | `double` | 3.14 |
| `closest point on segment` | `double` | 1.35 |
| `project onto plane` | `double` | 0.89 |
| `tangent frame` | `double` | 2.29 |
| `2D scene graph (mat3)` | `double` | 0.64 |
| `2D scene graph (vec2)` | `double` | 1.32 |
| `sprite corners (mat2)` | `double` | 0.16 |
| `sprite corners (vec2)` | `double` | 1.72 |
| `(all kernels, mean)` | `double` | 2.36 |
| `(all kernels, geomean)` | `double` | 1.59 |

### double (latency model)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `vertex transform` | `double` | 9.58 |
| `vertex transform (quat)` | `double` | 5.89 |
| `vertex transform (quat, rotate_fast)` | `double` | 5.16 |
| `skinning, 4 bones` | `double` | 12.87 |
| `skinning (quat, no sqrt)` | `double` | 8.21 |
| `skinning, orthonormal` | `double` | 23.16 |
| `skinning, 4 bones (quat)` | `double` | 18.88 |
| `normal matrix` | `double` | 16.39 |
| `normal by inverse (row vector)` | `double` | 16.55 |
| `tangent to world (mirroring)` | `double` | 10.15 |
| `plane-sphere cull` | `double` | 24.29 |
| `levels (RGBA)` | `double` | 5.78 |
| `tone map (Reinhard)` | `double` | 8.53 |
| `texture coordinates and vignette` | `double` | 11.52 |
| `face normal and area` | `double` | 8.45 |
| `ray-triangle` | `double` | 5.59 |
| `ray-box` | `double` | 4.67 |
| `ray-sphere` | `double` | 7.56 |
| `Blinn-Phong` | `double` | 21.52 |
| `look-at` | `double` | 18.89 |
| `orbit camera` | `double` | 25.77 |
| `model-view-projection` | `double` | 19.03 |
| `project to screen` | `double` | 6.79 |
| `camera ray` | `double` | 12.11 |
| `bone chain, quat` | `double` | 9.80 |
| `bone chain, mat4` | `double` | 18.05 |
| `pose blend (nlerp)` | `double` | 12.58 |
| `pose blend (nlerp, vec4)` | `double` | 12.60 |
| `dual quaternion skinning (vec4)` | `double` | 17.11 |
| `rigid body step` | `double` | 12.42 |
| `world inertia` | `double` | 6.85 |
| `world inertia (quat)` | `double` | 11.54 |
| `re-orthonormalise` | `double` | 18.38 |
| `n-body, 3 bodies` | `double` | 25.50 |
| `damped spring` | `double` | 11.66 |
| `FEM triangle` | `double` | 10.72 |
| `FEM tetrahedron` | `double` | 14.99 |
| `polar decomposition 3x3` | `double` | 24.44 |
| `polar decomposition 2x2` | `double` | 18.54 |
| `2D collision` | `double` | 11.03 |
| `2D normal by inverse` | `double` | 12.85 |
| `Kalman filter, 4 states` | `double` | 30.00 |
| `Kalman filter, 2 states` | `double` | 12.06 |
| `barycentric` | `double` | 7.79 |
| `closest point on segment` | `double` | 11.77 |
| `project onto plane` | `double` | 11.54 |
| `tangent frame` | `double` | 17.31 |
| `2D scene graph (mat3)` | `double` | 4.52 |
| `2D scene graph (vec2)` | `double` | 4.37 |
| `sprite corners (mat2)` | `double` | 1.97 |
| `sprite corners (vec2)` | `double` | 2.18 |
| `(all kernels, mean)` | `double` | 12.94 |
| `(all kernels, geomean)` | `double` | 11.10 |

### double (op throughput)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `scalar +-*` | `double` | 0.12 |
| `scalar /` | `double` | 0.12 |
| `scalar sqrt` | `double` | 0.32 |
| `scalar min/max` | `double` | 0.12 |
| `vec2 a+b` | `double` | -0.20 |
| `vec2 -a` | `double` | -0.20 |
| `vec2 a*s` | `double` | -0.18 |
| `vec2 a/s` | `double` | -0.04 |
| `vec2 a*b` | `double` | -0.20 |
| `vec2 a/b` | `double` | -0.21 |
| `vec2 dot` | `double` | 0.13 |
| `vec2 len` | `double` | 0.32 |
| `vec2 norm` | `double` | 0.18 |
| `vec2 clamp` | `double` | -0.18 |
| `vec2 emin/emax` | `double` | -0.21 |
| `vec2 element` | `double` | 0.17 |
| `vec2 build` | `double` | -0.19 |
| `vec2 rot_90` | `double` | -0.09 |
| `vec3 a+b` | `double` | -0.00 |
| `vec3 -a` | `double` | -0.00 |
| `vec3 a*s` | `double` | -0.00 |
| `vec3 a/s` | `double` | 0.01 |
| `vec3 a*b` | `double` | -0.01 |
| `vec3 a/b` | `double` | -0.00 |
| `vec3 dot` | `double` | 0.28 |
| `vec3 len` | `double` | 0.32 |
| `vec3 norm` | `double` | 0.46 |
| `vec3 clamp` | `double` | 0.04 |
| `vec3 emin/emax` | `double` | -0.00 |
| `vec3 element` | `double` | 0.12 |
| `vec3 build` | `double` | -0.13 |
| `vec3 cross` | `double` | 0.05 |
| `vec4 a+b` | `double` | -0.13 |
| `vec4 -a` | `double` | -0.21 |
| `vec4 a*s` | `double` | -0.12 |
| `vec4 a/s` | `double` | -0.00 |
| `vec4 a*b` | `double` | -0.13 |
| `vec4 a/b` | `double` | -0.00 |
| `vec4 dot` | `double` | 0.38 |
| `vec4 len` | `double` | 0.33 |
| `vec4 norm` | `double` | 0.47 |
| `vec4 clamp` | `double` | 0.00 |
| `vec4 emin/emax` | `double` | -0.13 |
| `vec4 element` | `double` | 0.12 |
| `vec4 build` | `double` | -0.08 |
| `vec4 from vec3` | `double` | -0.17 |
| `vec3 from vec4` | `double` | -0.17 |
| `quat a+b` | `double` | -0.13 |
| `quat a*s` | `double` | -0.13 |
| `quat a*b` | `double` | 0.64 |
| `quat dot` | `double` | 0.37 |
| `quat norm` | `double` | 0.47 |
| `quat rotate` | `double` | 0.92 |
| `quat rotate_fast` | `double` | 0.70 |
| `quat conj` | `double` | -0.01 |
| `quat build` | `double` | -0.17 |
| `quat from angle` | `double` | 2.27 |
| `mat2 a+b` | `double` | -0.13 |
| `mat2 a*s` | `double` | -0.13 |
| `mat2 a*b` | `double` | 0.03 |
| `mat2 m*v` | `double` | -0.03 |
| `mat2 v*m` | `double` | -0.16 |
| `mat2 transpose` | `double` | -0.05 |
| `mat2 determinant` | `double` | 0.12 |
| `mat2 inverse` | `double` | 0.21 |
| `mat2 build` | `double` | -0.20 |
| `mat3 a+b` | `double` | -0.09 |
| `mat3 a*s` | `double` | -0.09 |
| `mat3 a*b` | `double` | -0.08 |
| `mat3 m*v` | `double` | 0.25 |
| `mat3 v*m` | `double` | 0.23 |
| `mat3 transpose` | `double` | -0.56 |
| `mat3 determinant` | `double` | 0.54 |
| `mat3 inverse` | `double` | 0.27 |
| `mat3 row` | `double` | -0.16 |
| `mat3 build` | `double` | -0.44 |
| `mat4 a+b` | `double` | -0.49 |
| `mat4 a*s` | `double` | -0.84 |
| `mat4 a*b` | `double` | 1.72 |
| `mat4 m*v` | `double` | 0.56 |
| `mat4 v*m` | `double` | 0.30 |
| `mat4 transpose` | `double` | -0.89 |
| `mat4 determinant` | `double` | 1.99 |
| `mat4 inverse` | `double` | 3.50 |
| `mat4 build` | `double` | -0.83 |

### double (op latency)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `scalar +-*` | `double` | 0.68 |
| `scalar /` | `double` | 1.98 |
| `scalar sqrt` | `double` | 2.59 |
| `scalar min/max` | `double` | 0.52 |
| `vec2 a+b` | `double` | 0.48 |
| `vec2 -a` | `double` | 0.00 |
| `vec2 a*s` | `double` | 0.66 |
| `vec2 a/s` | `double` | 2.01 |
| `vec2 a*b` | `double` | 0.68 |
| `vec2 a/b` | `double` | 1.95 |
| `vec2 dot` | `double` | 1.42 |
| `vec2 len` | `double` | 4.13 |
| `vec2 norm` | `double` | 6.94 |
| `vec2 clamp` | `double` | 1.74 |
| `vec2 emin/emax` | `double` | 0.88 |
| `vec2 element` | `double` | 0.17 |
| `vec2 build` | `double` | -0.19 |
| `vec2 rot_90` | `double` | 1.04 |
| `vec3 a+b` | `double` | 0.55 |
| `vec3 -a` | `double` | 0.00 |
| `vec3 a*s` | `double` | 0.67 |
| `vec3 a/s` | `double` | 1.97 |
| `vec3 a*b` | `double` | 0.65 |
| `vec3 a/b` | `double` | 1.98 |
| `vec3 dot` | `double` | 1.87 |
| `vec3 len` | `double` | 4.56 |
| `vec3 norm` | `double` | 7.39 |
| `vec3 clamp` | `double` | 1.77 |
| `vec3 emin/emax` | `double` | 0.89 |
| `vec3 element` | `double` | 0.12 |
| `vec3 build` | `double` | -0.13 |
| `vec3 cross` | `double` | 0.51 |
| `vec4 a+b` | `double` | 0.54 |
| `vec4 -a` | `double` | 0.00 |
| `vec4 a*s` | `double` | 0.70 |
| `vec4 a/s` | `double` | 1.98 |
| `vec4 a*b` | `double` | 0.68 |
| `vec4 a/b` | `double` | 1.98 |
| `vec4 dot` | `double` | 2.30 |
| `vec4 len` | `double` | 4.99 |
| `vec4 norm` | `double` | 7.87 |
| `vec4 clamp` | `double` | 1.77 |
| `vec4 emin/emax` | `double` | 0.91 |
| `vec4 element` | `double` | 0.12 |
| `vec4 build` | `double` | -0.08 |
| `vec4 from vec3` | `double` | -0.17 |
| `vec3 from vec4` | `double` | -0.17 |
| `quat a+b` | `double` | 0.54 |
| `quat a*s` | `double` | 0.70 |
| `quat a*b` | `double` | 2.29 |
| `quat dot` | `double` | 2.30 |
| `quat norm` | `double` | 7.84 |
| `quat rotate` | `double` | 4.67 |
| `quat rotate_fast` | `double` | 3.93 |
| `quat conj` | `double` | 0.00 |
| `quat build` | `double` | -0.17 |
| `quat from angle` | `double` | 16.91 |
| `mat2 a+b` | `double` | 0.56 |
| `mat2 a*s` | `double` | 0.70 |
| `mat2 a*b` | `double` | 1.50 |
| `mat2 m*v` | `double` | 1.49 |
| `mat2 v*m` | `double` | 1.54 |
| `mat2 transpose` | `double` | 0.55 |
| `mat2 determinant` | `double` | 1.52 |
| `mat2 inverse` | `double` | 4.36 |
| `mat2 build` | `double` | -0.20 |
| `mat3 a+b` | `double` | 0.65 |
| `mat3 a*s` | `double` | 0.70 |
| `mat3 a*b` | `double` | 2.33 |
| `mat3 m*v` | `double` | 2.19 |
| `mat3 v*m` | `double` | 2.84 |
| `mat3 transpose` | `double` | 0.48 |
| `mat3 determinant` | `double` | 4.98 |
| `mat3 inverse` | `double` | 6.32 |
| `mat3 row` | `double` | -0.16 |
| `mat3 build` | `double` | -0.44 |
| `mat4 a+b` | `double` | 0.65 |
| `mat4 a*s` | `double` | 0.78 |
| `mat4 a*b` | `double` | 4.51 |
| `mat4 m*v` | `double` | 2.92 |
| `mat4 v*m` | `double` | 3.71 |
| `mat4 transpose` | `double` | 0.61 |
| `mat4 determinant` | `double` | 5.37 |
| `mat4 inverse` | `double` | 10.01 |
| `mat4 build` | `double` | -0.83 |

### double (op in kernels)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `scalar +-*` | `double` | -0.03 |
| `scalar /` | `double` | 0.15 |
| `scalar sqrt` | `double` | 0.14 |
| `scalar min/max` | `double` | 0.04 |
| `vec2 a+b` | `double` | 0.02 |
| `vec2 a*s` | `double` | 0.02 |
| `vec2 a/b` | `double` | 0.02 |
| `vec2 dot` | `double` | 0.12 |
| `vec2 len` | `double` | 0.26 |
| `vec2 norm` | `double` | 0.19 |
| `vec2 clamp` | `double` | 0.02 |
| `vec2 element` | `double` | -0.00 |
| `vec2 build` | `double` | 0.02 |
| `vec2 rot_90` | `double` | 0.02 |
| `vec3 a+b` | `double` | 0.02 |
| `vec3 -a` | `double` | 0.02 |
| `vec3 a*s` | `double` | 0.03 |
| `vec3 a*b` | `double` | 0.02 |
| `vec3 a/b` | `double` | 0.02 |
| `vec3 dot` | `double` | 0.25 |
| `vec3 len` | `double` | 0.01 |
| `vec3 norm` | `double` | 0.77 |
| `vec3 clamp` | `double` | 0.04 |
| `vec3 emin/emax` | `double` | 0.02 |
| `vec3 element` | `double` | 0.04 |
| `vec3 build` | `double` | 0.02 |
| `vec3 cross` | `double` | 0.06 |
| `vec4 a+b` | `double` | 0.02 |
| `vec4 a*s` | `double` | 0.02 |
| `vec4 a/b` | `double` | 0.02 |
| `vec4 dot` | `double` | 0.56 |
| `vec4 len` | `double` | 0.37 |
| `vec4 norm` | `double` | 0.48 |
| `vec4 clamp` | `double` | 0.02 |
| `vec4 element` | `double` | 0.05 |
| `vec4 build` | `double` | 0.02 |
| `vec4 from vec3` | `double` | 0.02 |
| `vec3 from vec4` | `double` | 0.02 |
| `quat a+b` | `double` | 0.02 |
| `quat a*s` | `double` | 0.02 |
| `quat a*b` | `double` | 0.83 |
| `quat dot` | `double` | 0.45 |
| `quat norm` | `double` | 0.57 |
| `quat rotate` | `double` | 0.95 |
| `quat rotate_fast` | `double` | 0.74 |
| `quat conj` | `double` | 0.02 |
| `quat build` | `double` | 0.02 |
| `quat from angle` | `double` | 3.14 |
| `mat2 a+b` | `double` | 0.02 |
| `mat2 a*s` | `double` | 0.02 |
| `mat2 a*b` | `double` | 0.03 |
| `mat2 m*v` | `double` | 0.02 |
| `mat2 v*m` | `double` | 0.02 |
| `mat2 transpose` | `double` | 0.02 |
| `mat2 determinant` | `double` | 0.13 |
| `mat2 inverse` | `double` | 0.49 |
| `mat2 build` | `double` | 0.02 |
| `mat3 a+b` | `double` | 0.02 |
| `mat3 a*s` | `double` | 0.02 |
| `mat3 a*b` | `double` | 0.02 |
| `mat3 m*v` | `double` | 0.50 |
| `mat3 v*m` | `double` | 0.28 |
| `mat3 transpose` | `double` | 0.02 |
| `mat3 determinant` | `double` | 0.75 |
| `mat3 inverse` | `double` | 0.62 |
| `mat3 row` | `double` | 0.02 |
| `mat3 build` | `double` | 0.02 |
| `mat4 a+b` | `double` | 0.02 |
| `mat4 a*s` | `double` | 0.02 |
| `mat4 a*b` | `double` | 3.64 |
| `mat4 m*v` | `double` | 0.27 |
| `mat4 v*m` | `double` | 0.30 |
| `mat4 transpose` | `double` | 0.02 |
| `mat4 determinant` | `double` | 1.59 |
| `mat4 inverse` | `double` | 5.45 |
| `mat4 build` | `double` | 0.02 |
| `(input load)` | `double` | 0.17 |
| `(result store)` | `double` | 0.07 |
| `(per kernel run)` | `double` | 0.11 |

### Notes

- float: 51 kernels; measured / throughput model: median 2.24 (0.84-57.63); measured / latency model: median 0.28 (0.09-1.27); measured / fit: median 1.07 (0.71-4.53), rms relative error 27.7%
- float: fit: R^2 0.4466, residual 3.70 ns, 15.0 effective parameters of 79, standard error per cost 0.020-1.704 ns (median 0.021)
- float: costs the kernels hardly decide (data share below 50%, the rest is the prior): vec4 from vec3 1%, mat3 m*v 28%, vec3 a*s 5%, vec3 a+b 5%, mat4 a*s 0%, mat4 a+b 0%, vec3 from vec4 0%, quat a*s 1%, quat a+b 0%, quat dot 12%, scalar / 20%, mat3 a*s 33%, mat3 a+b 18%, mat3 row 0%, vec3 dot 36%, vec3 cross 7%, mat3 build 0%, scalar min/max 16%, quat norm 25%, mat3 transpose 0%, mat3 v*m 5%, vec4 element 2%, mat4 v*m 0%, vec3 len 19%, vec4 a*s 1%, vec4 dot 8%, vec4 build 0%, vec4 a+b 1%, vec4 a/b 0%, vec4 clamp 0%, vec3 emin/emax 1%, vec3 build 0%, vec3 clamp 3%, vec2 build 0%, vec2 a/b 0%, vec2 clamp 0%, vec2 a+b 6%, vec2 len 12%, vec3 a/b 0%, vec3 a*b 1%, vec3 element 6%, vec3 -a 0%, mat4 build 0%, quat a*b 48%, mat4 a*b 0%, vec2 a*s 9%, vec2 element 10%, vec4 norm 16%, vec4 len 0%, quat build 0%, mat3 a*b 41%, quat conj 0%, mat2 build 0%, mat2 transpose 1%, mat2 a*b 22%, mat2 determinant 0%, mat2 a*s 1%, mat2 inverse 19%, mat2 a+b 1%, mat3 determinant 1%, vec2 rot_90 2%, vec2 norm 27%, vec2 dot 0%, mat2 v*m 0%, mat2 m*v 2%, mat4 transpose 0%
- float: copy loops subtracted from the throughputs, ns per value: scalar 0.30, vec2 0.46, vec3 0.43, vec4 0.42, quat 0.38, mat2 0.38, mat3 1.24, mat4 1.87
- double: 51 kernels; measured / throughput model: median 1.83 (0.56-11.27); measured / latency model: median 0.28 (0.09-1.37); measured / fit: median 1.06 (0.71-4.62), rms relative error 27.8%
- double: fit: R^2 0.8106, residual 2.58 ns, 17.3 effective parameters of 79, standard error per cost 0.021-1.993 ns (median 0.022)
- double: costs the kernels hardly decide (data share below 50%, the rest is the prior): vec4 from vec3 0%, mat3 m*v 27%, vec3 a*s 4%, vec3 a+b 3%, mat4 a*s 0%, mat4 a+b 0%, vec3 from vec4 0%, quat a*s 0%, quat a+b 0%, quat dot 28%, scalar / 16%, mat3 a*s 0%, mat3 a+b 0%, mat3 row 0%, vec3 cross 3%, mat3 build 0%, scalar min/max 39%, quat norm 37%, mat3 inverse 14%, mat3 transpose 0%, mat3 v*m 4%, vec4 element 39%, mat4 v*m 1%, vec4 a*s 1%, vec4 dot 26%, vec4 build 0%, vec4 a+b 1%, vec4 a/b 0%, vec4 clamp 0%, vec3 emin/emax 0%, vec3 build 0%, vec3 clamp 1%, vec2 build 0%, vec2 a/b 0%, vec2 clamp 0%, vec2 a+b 3%, vec2 len 36%, vec3 a/b 0%, vec3 a*b 0%, scalar sqrt 44%, vec3 -a 0%, mat4 build 0%, quat a*b 41%, vec2 a*s 2%, vec4 norm 31%, vec4 len 1%, quat build 0%, mat3 a*b 0%, quat conj 0%, mat2 build 0%, mat2 transpose 1%, mat2 a*b 1%, mat2 determinant 3%, mat2 a*s 1%, mat2 inverse 33%, mat2 a+b 0%, mat3 determinant 3%, vec2 rot_90 1%, vec2 norm 19%, vec2 dot 9%, mat2 v*m 0%, mat2 m*v 1%, mat4 transpose 0%
- double: copy loops subtracted from the throughputs, ns per value: scalar 0.11, vec2 0.49, vec3 0.45, vec4 0.45, quat 0.45, mat2 0.45, mat3 1.74, mat4 1.79

## SIMD paths (`bench-simd-paths`)

### float (batch)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `vec2 a+b` | `float` | 0.60 |
| `vec2 a*s` | `float` | 0.51 |
| `vec2 a/b` | `float` | 0.64 |
| `vec2 dot` | `float` | 0.45 |
| `vec2 len` | `float` | 0.29 |
| `vec2 norm` | `float` | 0.53 |
| `vec2 clamp` | `float` | 0.82 |
| `vec3 a+b` | `float` | 0.37 |
| `vec3 a*s` | `float` | 0.29 |
| `vec3 a/b` | `float` | 0.25 |
| `vec3 dot` | `float` | 0.27 |
| `vec3 cross` | `float` | 0.47 |
| `vec3 len` | `float` | 0.18 |
| `vec3 norm` | `float` | 0.44 |
| `vec3 clamp` | `float` | 0.61 |
| `vec4 a+b` | `float` | 0.17 |
| `vec4 a*s` | `float` | 0.27 |
| `vec4 a/b` | `float` | 0.23 |
| `vec4 dot` | `float` | 0.29 |
| `vec4 len` | `float` | 0.20 |
| `vec4 norm` | `float` | 0.41 |
| `vec4 clamp` | `float` | 0.68 |
| `quat a*b` | `float` | 0.63 |
| `quat norm` | `float` | 0.41 |
| `quat rotate` | `float` | 0.70 |
| `quat rotate_fast` | `float` | 0.68 |
| `mat2 a+b` | `float` | 0.17 |
| `mat2 a*s` | `float` | 0.27 |
| `mat2 a*b` | `float` | 0.45 |
| `mat2 m*v` | `float` | 0.39 |
| `mat2 v*m` | `float` | 0.41 |
| `mat2 transpose` | `float` | 0.13 |
| `mat2 determinant` | `float` | 0.15 |
| `mat2 inverse` | `float` | 0.37 |
| `mat3 a+b` | `float` | 1.38 |
| `mat3 a*s` | `float` | 1.33 |
| `mat3 a*b` | `float` | 1.50 |
| `mat3 m*v` | `float` | 0.61 |
| `mat3 v*m` | `float` | 0.59 |
| `mat3 transpose` | `float` | 1.33 |
| `mat3 determinant` | `float` | 0.60 |
| `mat3 inverse` | `float` | 2.03 |
| `mat4 a+b` | `float` | 0.68 |
| `mat4 a*s` | `float` | 0.65 |
| `mat4 a*b` | `float` | 1.00 |
| `mat4 m*v` | `float` | 1.23 |
| `mat4 v*m` | `float` | 1.16 |
| `mat4 transpose` | `float` | 0.89 |
| `mat4 determinant` | `float` | 1.26 |
| `mat4 inverse` | `float` | 3.33 |

### float (single)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `vec2 a+b` | `float` | 0.34 |
| `vec2 a*s` | `float` | 0.35 |
| `vec2 a/b` | `float` | 0.47 |
| `vec2 dot` | `float` | 0.34 |
| `vec2 len` | `float` | 0.81 |
| `vec2 norm` | `float` | 1.08 |
| `vec2 clamp` | `float` | 0.36 |
| `vec3 a+b` | `float` | 0.49 |
| `vec3 a*s` | `float` | 0.28 |
| `vec3 a/b` | `float` | 0.44 |
| `vec3 dot` | `float` | 0.30 |
| `vec3 cross` | `float` | 0.50 |
| `vec3 len` | `float` | 0.45 |
| `vec3 norm` | `float` | 0.88 |
| `vec3 clamp` | `float` | 0.48 |
| `vec4 a+b` | `float` | 0.17 |
| `vec4 a*s` | `float` | 0.17 |
| `vec4 a/b` | `float` | 0.23 |
| `vec4 dot` | `float` | 0.35 |
| `vec4 len` | `float` | 0.44 |
| `vec4 norm` | `float` | 0.67 |
| `vec4 clamp` | `float` | 0.24 |
| `quat a*b` | `float` | 1.09 |
| `quat norm` | `float` | 0.67 |
| `quat rotate` | `float` | 1.37 |
| `quat rotate_fast` | `float` | 1.15 |
| `mat2 a+b` | `float` | 0.16 |
| `mat2 a*s` | `float` | 0.17 |
| `mat2 a*b` | `float` | 0.45 |
| `mat2 m*v` | `float` | 0.30 |
| `mat2 v*m` | `float` | 0.19 |
| `mat2 transpose` | `float` | 0.14 |
| `mat2 determinant` | `float` | 0.19 |
| `mat2 inverse` | `float` | 0.52 |
| `mat3 a+b` | `float` | 1.34 |
| `mat3 a*s` | `float` | 1.33 |
| `mat3 a*b` | `float` | 1.57 |
| `mat3 m*v` | `float` | 0.59 |
| `mat3 v*m` | `float` | 0.59 |
| `mat3 transpose` | `float` | 1.33 |
| `mat3 determinant` | `float` | 0.65 |
| `mat3 inverse` | `float` | 2.00 |
| `mat4 a+b` | `float` | 0.65 |
| `mat4 a*s` | `float` | 0.49 |
| `mat4 a*b` | `float` | 0.90 |
| `mat4 m*v` | `float` | 0.90 |
| `mat4 v*m` | `float` | 0.48 |
| `mat4 transpose` | `float` | 0.87 |
| `mat4 determinant` | `float` | 1.74 |
| `mat4 inverse` | `float` | 5.53 |

### double (batch)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `vec2 a+b` | `double` | 0.30 |
| `vec2 a*s` | `double` | 0.47 |
| `vec2 a/b` | `double` | 0.30 |
| `vec2 dot` | `double` | 0.48 |
| `vec2 len` | `double` | 0.31 |
| `vec2 norm` | `double` | 0.68 |
| `vec2 clamp` | `double` | 0.32 |
| `vec3 a+b` | `double` | 0.34 |
| `vec3 a*s` | `double` | 0.39 |
| `vec3 a/b` | `double` | 0.46 |
| `vec3 dot` | `double` | 0.55 |
| `vec3 cross` | `double` | 0.76 |
| `vec3 len` | `double` | 0.37 |
| `vec3 norm` | `double` | 0.61 |
| `vec3 clamp` | `double` | 1.06 |
| `vec4 a+b` | `double` | 0.34 |
| `vec4 a*s` | `double` | 0.55 |
| `vec4 a/b` | `double` | 0.45 |
| `vec4 dot` | `double` | 0.60 |
| `vec4 len` | `double` | 0.43 |
| `vec4 norm` | `double` | 0.85 |
| `vec4 clamp` | `double` | 1.31 |
| `quat a*b` | `double` | 1.34 |
| `quat norm` | `double` | 0.85 |
| `quat rotate` | `double` | 1.22 |
| `quat rotate_fast` | `double` | 1.19 |
| `mat2 a+b` | `double` | 0.34 |
| `mat2 a*s` | `double` | 0.56 |
| `mat2 a*b` | `double` | 0.91 |
| `mat2 m*v` | `double` | 0.33 |
| `mat2 v*m` | `double` | 0.31 |
| `mat2 transpose` | `double` | 0.23 |
| `mat2 determinant` | `double` | 0.30 |
| `mat2 inverse` | `double` | 0.76 |
| `mat3 a+b` | `double` | 1.39 |
| `mat3 a*s` | `double` | 1.33 |
| `mat3 a*b` | `double` | 1.49 |
| `mat3 m*v` | `double` | 0.61 |
| `mat3 v*m` | `double` | 0.63 |
| `mat3 transpose` | `double` | 1.33 |
| `mat3 determinant` | `double` | 0.65 |
| `mat3 inverse` | `double` | 2.06 |
| `mat4 a+b` | `double` | 1.30 |
| `mat4 a*s` | `double` | 0.97 |
| `mat4 a*b` | `double` | 3.51 |
| `mat4 m*v` | `double` | 0.94 |
| `mat4 v*m` | `double` | 0.88 |
| `mat4 transpose` | `double` | 0.88 |
| `mat4 determinant` | `double` | 2.14 |
| `mat4 inverse` | `double` | 5.31 |

### double (single)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `vec2 a+b` | `double` | 0.28 |
| `vec2 a*s` | `double` | 0.28 |
| `vec2 a/b` | `double` | 0.28 |
| `vec2 dot` | `double` | 0.20 |
| `vec2 len` | `double` | 0.43 |
| `vec2 norm` | `double` | 0.67 |
| `vec2 clamp` | `double` | 0.29 |
| `vec3 a+b` | `double` | 0.33 |
| `vec3 a*s` | `double` | 0.29 |
| `vec3 a/b` | `double` | 0.46 |
| `vec3 dot` | `double` | 0.31 |
| `vec3 cross` | `double` | 0.49 |
| `vec3 len` | `double` | 0.43 |
| `vec3 norm` | `double` | 0.90 |
| `vec3 clamp` | `double` | 0.49 |
| `vec4 a+b` | `double` | 0.32 |
| `vec4 a*s` | `double` | 0.29 |
| `vec4 a/b` | `double` | 0.45 |
| `vec4 dot` | `double` | 0.35 |
| `vec4 len` | `double` | 0.44 |
| `vec4 norm` | `double` | 0.92 |
| `vec4 clamp` | `double` | 0.48 |
| `quat a*b` | `double` | 1.11 |
| `quat norm` | `double` | 0.92 |
| `quat rotate` | `double` | 1.41 |
| `quat rotate_fast` | `double` | 1.16 |
| `mat2 a+b` | `double` | 0.32 |
| `mat2 a*s` | `double` | 0.29 |
| `mat2 a*b` | `double` | 0.34 |
| `mat2 m*v` | `double` | 0.29 |
| `mat2 v*m` | `double` | 0.28 |
| `mat2 transpose` | `double` | 0.34 |
| `mat2 determinant` | `double` | 0.17 |
| `mat2 inverse` | `double` | 0.66 |
| `mat3 a+b` | `double` | 1.34 |
| `mat3 a*s` | `double` | 1.33 |
| `mat3 a*b` | `double` | 1.57 |
| `mat3 m*v` | `double` | 0.60 |
| `mat3 v*m` | `double` | 0.62 |
| `mat3 transpose` | `double` | 1.33 |
| `mat3 determinant` | `double` | 0.65 |
| `mat3 inverse` | `double` | 2.01 |
| `mat4 a+b` | `double` | 1.31 |
| `mat4 a*s` | `double` | 0.98 |
| `mat4 a*b` | `double` | 3.51 |
| `mat4 m*v` | `double` | 0.92 |
| `mat4 v*m` | `double` | 0.77 |
| `mat4 transpose` | `double` | 0.87 |
| `mat4 determinant` | `double` | 1.68 |
| `mat4 inverse` | `double` | 5.32 |

## Mixed programs (`bench-mixed`)

### float (mixed)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `vec2 a+b` | `float` | -0.09 |
| `vec2 a*s` | `float` | 0.04 |
| `vec2 a/b` | `float` | 0.06 |
| `vec2 dot` | `float` | -0.12 |
| `vec2 len` | `float` | 0.08 |
| `vec2 norm` | `float` | 0.19 |
| `vec2 clamp` | `float` | 0.03 |
| `vec3 a+b` | `float` | -0.01 |
| `vec3 a*s` | `float` | 0.12 |
| `vec3 a/b` | `float` | -0.08 |
| `vec3 dot` | `float` | 0.15 |
| `vec3 cross` | `float` | 0.30 |
| `vec3 len` | `float` | 0.23 |
| `vec3 norm` | `float` | 0.47 |
| `vec3 clamp` | `float` | 0.41 |
| `vec4 a+b` | `float` | -0.02 |
| `vec4 a*s` | `float` | 0.09 |
| `vec4 a/b` | `float` | 0.03 |
| `vec4 dot` | `float` | 0.17 |
| `vec4 len` | `float` | 0.29 |
| `vec4 norm` | `float` | 0.49 |
| `vec4 clamp` | `float` | 0.19 |
| `quat a*b` | `float` | 0.81 |
| `quat norm` | `float` | 0.38 |
| `quat rotate` | `float` | 1.18 |
| `mat2 a+b` | `float` | 0.05 |
| `mat2 a*s` | `float` | 0.08 |
| `mat2 a*b` | `float` | 0.31 |
| `mat2 m*v` | `float` | 0.16 |
| `mat2 v*m` | `float` | 0.12 |
| `mat2 transpose` | `float` | -0.25 |
| `mat2 determinant` | `float` | -0.04 |
| `mat2 inverse` | `float` | 0.33 |
| `mat3 a+b` | `float` | 0.68 |
| `mat3 a*s` | `float` | 0.72 |
| `mat3 a*b` | `float` | 1.48 |
| `mat3 m*v` | `float` | 0.56 |
| `mat3 v*m` | `float` | 0.43 |
| `mat3 transpose` | `float` | 0.47 |
| `mat3 determinant` | `float` | 0.30 |
| `mat3 inverse` | `float` | 2.06 |
| `mat4 a+b` | `float` | 0.17 |
| `mat4 a*s` | `float` | 0.13 |
| `mat4 a*b` | `float` | 2.23 |
| `mat4 m*v` | `float` | 0.73 |
| `mat4 v*m` | `float` | 0.49 |
| `mat4 transpose` | `float` | 0.93 |
| `mat4 determinant` | `float` | 1.66 |
| `mat4 inverse` | `float` | 5.55 |
| `(input load)` | `float` | -0.01 |
| `(result store)` | `float` | 0.19 |
| `(per program run)` | `float` | 0.30 |
| `(whole program)` | `float` | 4.14 |

### double (mixed)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `vec2 a+b` | `double` | 0.02 |
| `vec2 a*s` | `double` | -0.01 |
| `vec2 a/b` | `double` | 0.07 |
| `vec2 dot` | `double` | -0.06 |
| `vec2 len` | `double` | 0.14 |
| `vec2 norm` | `double` | 0.29 |
| `vec2 clamp` | `double` | 0.11 |
| `vec3 a+b` | `double` | 0.05 |
| `vec3 a*s` | `double` | 0.14 |
| `vec3 a/b` | `double` | 0.13 |
| `vec3 dot` | `double` | 0.07 |
| `vec3 cross` | `double` | 0.23 |
| `vec3 len` | `double` | 0.17 |
| `vec3 norm` | `double` | 0.53 |
| `vec3 clamp` | `double` | 0.27 |
| `vec4 a+b` | `double` | 0.04 |
| `vec4 a*s` | `double` | 0.07 |
| `vec4 a/b` | `double` | 0.21 |
| `vec4 dot` | `double` | 0.12 |
| `vec4 len` | `double` | 0.25 |
| `vec4 norm` | `double` | 0.52 |
| `vec4 clamp` | `double` | 0.32 |
| `quat a*b` | `double` | 0.73 |
| `quat norm` | `double` | 0.52 |
| `quat rotate` | `double` | 1.06 |
| `mat2 a+b` | `double` | 0.08 |
| `mat2 a*s` | `double` | 0.11 |
| `mat2 a*b` | `double` | 0.17 |
| `mat2 m*v` | `double` | 0.12 |
| `mat2 v*m` | `double` | 0.14 |
| `mat2 transpose` | `double` | 0.00 |
| `mat2 determinant` | `double` | 0.02 |
| `mat2 inverse` | `double` | 0.30 |
| `mat3 a+b` | `double` | 0.57 |
| `mat3 a*s` | `double` | 0.64 |
| `mat3 a*b` | `double` | 1.38 |
| `mat3 m*v` | `double` | 0.36 |
| `mat3 v*m` | `double` | 0.33 |
| `mat3 transpose` | `double` | 0.56 |
| `mat3 determinant` | `double` | 0.39 |
| `mat3 inverse` | `double` | 1.91 |
| `mat4 a+b` | `double` | 0.58 |
| `mat4 a*s` | `double` | 0.54 |
| `mat4 a*b` | `double` | 3.32 |
| `mat4 m*v` | `double` | 0.68 |
| `mat4 v*m` | `double` | 0.52 |
| `mat4 transpose` | `double` | 0.75 |
| `mat4 determinant` | `double` | 1.32 |
| `mat4 inverse` | `double` | 5.12 |
| `(input load)` | `double` | 0.00 |
| `(result store)` | `double` | 0.17 |
| `(per program run)` | `double` | 0.26 |
| `(whole program)` | `double` | 4.16 |

### Notes

- float: 1920 programs fitted (0 left out: inf, NaN or denormal outputs), program 4.1 ns on average, R^2 0.7581, residual 1.33 ns, standard error per cost 0.080-0.219 ns
- double: 1920 programs fitted (0 left out: inf, NaN or denormal outputs), program 4.2 ns on average, R^2 0.9404, residual 0.58 ns, standard error per cost 0.035-0.096 ns

## Simulations (`simulate all --runs 3`)

### float (local-to-world)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `local to world, 1 point per object: mat4` | `float` | 0.95 |
| `local to world, 1 point per object: rotate` | `float` | 1.72 |
| `local to world, 1 point per object: rotate_fast` | `float` | 1.52 |
| `local to world, 1 point per object: quat to mat4` | `float` | 2.17 |
| `local to world, 8 points per object: mat4` | `float` | 0.67 |
| `local to world, 8 points per object: rotate` | `float` | 1.56 |
| `local to world, 8 points per object: rotate_fast` | `float` | 1.37 |
| `local to world, 8 points per object: quat to mat4` | `float` | 0.86 |
| `local to world, 64 points per object: mat4` | `float` | 0.67 |
| `local to world, 64 points per object: rotate` | `float` | 1.55 |
| `local to world, 64 points per object: rotate_fast` | `float` | 1.34 |
| `local to world, 64 points per object: quat to mat4` | `float` | 0.69 |

### float (entity-map)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `4096 entities: build, hash_map` | `float` | 4.93 |
| `4096 entities: build, std::unordered_map` | `float` | 19.16 |
| `4096 entities: find, hash_map` | `float` | 2.13 |
| `4096 entities: find, std::unordered_map` | `float` | 5.19 |
| `4096 entities: iterate, hash_map` | `float` | 0.60 |
| `4096 entities: iterate, std::unordered_map` | `float` | 2.96 |
| `4096 entities: iterate, 1/4 erased, hash_map` | `float` | 0.68 |
| `4096 entities: iterate, 1/4 erased, std::unordered_map` | `float` | 2.87 |
| `262144 entities: build, hash_map` | `float` | 16.85 |
| `262144 entities: build, std::unordered_map` | `float` | 35.10 |
| `262144 entities: find, hash_map` | `float` | 7.16 |
| `262144 entities: find, std::unordered_map` | `float` | 11.53 |
| `262144 entities: iterate, hash_map` | `float` | 0.59 |
| `262144 entities: iterate, std::unordered_map` | `float` | 6.77 |
| `262144 entities: iterate, 1/4 erased, hash_map` | `float` | 0.79 |
| `262144 entities: iterate, 1/4 erased, std::unordered_map` | `float` | 6.82 |

### float (name-map)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `1024 names: build, hash_map` | `float` | 8.68 |
| `1024 names: build, std::unordered_map, same hash` | `float` | 11.39 |
| `1024 names: build, std::unordered_map, std::hash` | `float` | 12.61 |
| `1024 names: find hit, hash_map` | `float` | 4.38 |
| `1024 names: find hit, std::unordered_map, same hash` | `float` | 5.34 |
| `1024 names: find hit, std::unordered_map, std::hash` | `float` | 4.50 |
| `1024 names: find miss, hash_map` | `float` | 3.81 |
| `1024 names: find miss, std::unordered_map, same hash` | `float` | 3.94 |
| `1024 names: find miss, std::unordered_map, std::hash` | `float` | 2.92 |
| `65536 names: build, hash_map` | `float` | 22.85 |
| `65536 names: build, std::unordered_map, same hash` | `float` | 31.97 |
| `65536 names: build, std::unordered_map, std::hash` | `float` | 30.09 |
| `65536 names: find hit, hash_map` | `float` | 15.57 |
| `65536 names: find hit, std::unordered_map, same hash` | `float` | 22.27 |
| `65536 names: find hit, std::unordered_map, std::hash` | `float` | 20.20 |
| `65536 names: find miss, hash_map` | `float` | 15.48 |
| `65536 names: find miss, std::unordered_map, same hash` | `float` | 13.90 |
| `65536 names: find miss, std::unordered_map, std::hash` | `float` | 14.15 |

### double (local-to-world)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `local to world, 1 point per object: mat4` | `double` | 1.16 |
| `local to world, 1 point per object: rotate` | `double` | 1.77 |
| `local to world, 1 point per object: rotate_fast` | `double` | 1.56 |
| `local to world, 1 point per object: quat to mat4` | `double` | 2.23 |
| `local to world, 8 points per object: mat4` | `double` | 0.69 |
| `local to world, 8 points per object: rotate` | `double` | 1.60 |
| `local to world, 8 points per object: rotate_fast` | `double` | 1.39 |
| `local to world, 8 points per object: quat to mat4` | `double` | 0.87 |
| `local to world, 64 points per object: mat4` | `double` | 0.68 |
| `local to world, 64 points per object: rotate` | `double` | 1.57 |
| `local to world, 64 points per object: rotate_fast` | `double` | 1.35 |
| `local to world, 64 points per object: quat to mat4` | `double` | 0.70 |

### double (entity-map)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `4096 entities: build, hash_map` | `double` | 5.64 |
| `4096 entities: build, std::unordered_map` | `double` | 20.61 |
| `4096 entities: find, hash_map` | `double` | 2.28 |
| `4096 entities: find, std::unordered_map` | `double` | 5.24 |
| `4096 entities: iterate, hash_map` | `double` | 0.78 |
| `4096 entities: iterate, std::unordered_map` | `double` | 3.06 |
| `4096 entities: iterate, 1/4 erased, hash_map` | `double` | 0.93 |
| `4096 entities: iterate, 1/4 erased, std::unordered_map` | `double` | 3.07 |
| `262144 entities: build, hash_map` | `double` | 17.85 |
| `262144 entities: build, std::unordered_map` | `double` | 76.46 |
| `262144 entities: find, hash_map` | `double` | 8.75 |
| `262144 entities: find, std::unordered_map` | `double` | 18.62 |
| `262144 entities: iterate, hash_map` | `double` | 0.94 |
| `262144 entities: iterate, std::unordered_map` | `double` | 22.23 |
| `262144 entities: iterate, 1/4 erased, hash_map` | `double` | 1.13 |
| `262144 entities: iterate, 1/4 erased, std::unordered_map` | `double` | 14.93 |

### double (name-map)

| Operation | Code | Scalar (ns) |
|---|---|---:|
| `1024 names: build, hash_map` | `double` | 8.99 |
| `1024 names: build, std::unordered_map, same hash` | `double` | 13.65 |
| `1024 names: build, std::unordered_map, std::hash` | `double` | 15.29 |
| `1024 names: find hit, hash_map` | `double` | 4.50 |
| `1024 names: find hit, std::unordered_map, same hash` | `double` | 5.80 |
| `1024 names: find hit, std::unordered_map, std::hash` | `double` | 4.87 |
| `1024 names: find miss, hash_map` | `double` | 3.78 |
| `1024 names: find miss, std::unordered_map, same hash` | `double` | 3.95 |
| `1024 names: find miss, std::unordered_map, std::hash` | `double` | 2.98 |
| `65536 names: build, hash_map` | `double` | 25.02 |
| `65536 names: build, std::unordered_map, same hash` | `double` | 43.46 |
| `65536 names: build, std::unordered_map, std::hash` | `double` | 43.27 |
| `65536 names: find hit, hash_map` | `double` | 15.11 |
| `65536 names: find hit, std::unordered_map, same hash` | `double` | 25.20 |
| `65536 names: find hit, std::unordered_map, std::hash` | `double` | 23.96 |
| `65536 names: find miss, hash_map` | `double` | 14.25 |
| `65536 names: find miss, std::unordered_map, same hash` | `double` | 17.12 |
| `65536 names: find miss, std::unordered_map, std::hash` | `double` | 11.95 |

### Notes

- float local-to-world: 3 runs per row, the fastest counting; runs took 11.3-36.5 ms
- float entity-map: 3 runs per row, the fastest counting; runs took 5.2-117.5 ms
- float name-map: 3 runs per row, the fastest counting; runs took 6.1-49.2 ms
- double local-to-world: 3 runs per row, the fastest counting; runs took 11.4-38.7 ms
- double entity-map: 3 runs per row, the fastest counting; runs took 5.9-390.9 ms
- double name-map: 3 runs per row, the fastest counting; runs took 6.2-56.9 ms
