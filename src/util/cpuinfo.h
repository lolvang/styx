#pragma once
#include <cstdio>

#if defined( __x86_64__ ) || defined( _M_X64 ) || defined( __i386__ ) || defined( _M_IX86 )
#define STYX_CPUINFO_X86 1
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h>
#else
#include <cpuid.h>
#endif
#elif defined( __aarch64__ ) || defined( _M_ARM64 )
#define STYX_CPUINFO_ARM64 1
#if defined( __APPLE__ )
#include <sys/sysctl.h>
#endif
#endif

#if defined( STYX_CPUINFO_X86 ) && !defined( _XCR_XFEATURE_ENABLED_MASK )
#define _XCR_XFEATURE_ENABLED_MASK 0
#endif

namespace styx {
  namespace helpers {
#if defined( STYX_CPUINFO_X86 )
    // CPUID and XGETBV for runtime feature detection. MSVC has intrinsics for both. clang and gcc
    // use <cpuid.h> and inline asm instead, because their _xgetbv intrinsic only compiles when the
    // target already enables xsave (e.g. -march=native), which a generic x86-64 build does not.
    // The four registers CPUID returns.
    struct cpuid_res {
      int eax, ebx, ecx, edx;
    };

#if defined( _MSC_VER ) && !defined( __clang__ )
    inline cpuid_res cpuid( int leaf ) {
      int r[4]; // the intrinsic itself writes into an array
      __cpuidex( r, leaf, 0 );
      cpuid_res res = { r[0], r[1], r[2], r[3] };
      return res;
    }
    inline unsigned long long xgetbv( unsigned int xcr ) { return _xgetbv( xcr ); }
#else
    inline cpuid_res cpuid( int leaf ) {
      unsigned int a, b, c, d; // __cpuid_count is a macro that assigns to its last 4 arguments
      __cpuid_count( (unsigned int)leaf, 0, a, b, c, d );
      cpuid_res res = { (int)a, (int)b, (int)c, (int)d };
      return res;
    }
    inline unsigned long long xgetbv( unsigned int xcr ) {
      unsigned int lo, hi;
      __asm__ volatile( "xgetbv" : "=a"( lo ), "=d"( hi ) : "c"( xcr ) );
      return ( (unsigned long long)hi << 32 ) | lo;
    }
#endif

    // What the OS saves of the registers when it switches threads, as bits of XCR0: AVX needs those
    // of xmm and ymm, AVX-512 also its masks and both parts of zmm. All must be set.
    constexpr unsigned long long avx_state    = 0x6;
    constexpr unsigned long long avx512_state = 0xe6;

    inline bool saves_state( unsigned long long xcr0, unsigned long long state ) {
      return ( xcr0 & state ) == state;
    }
#elif defined( STYX_CPUINFO_ARM64 ) && defined( __APPLE__ )
    inline int sysctl_int( const char *name ) {
      int    v    = 0;
      size_t size = sizeof( v );
      if( sysctlbyname( name, &v, &size, nullptr, 0 ) != 0 ) {
        return 0;
      }
      return v;
    }
#endif
  } // namespace helpers

  // What the CPU has, asked for when it is constructed. Each flag is false where it doesn't apply.
  struct cpuinfo {
    //  Misc. (x86-64)
    bool MMX         = false;
    bool x64         = false;
    bool ABM         = false; // Advanced Bit Manipulation
    bool RDRAND      = false;
    bool BMI1        = false;
    bool BMI2        = false;
    bool ADX         = false;
    bool PREFETCHWT1 = false;


    //  SIMD: 128-bit (x86-64)
    bool SSE   = false;
    bool SSE2  = false;
    bool SSE3  = false;
    bool SSSE3 = false;
    bool SSE41 = false;
    bool SSE42 = false;
    bool SSE4a = false;
    bool AES   = false;
    bool SHA   = false;


    //  SIMD: 256-bit (x86-64)
    bool AVX  = false;
    bool XOP  = false;
    bool FMA3 = false;
    bool FMA4 = false;
    bool AVX2 = false;


    //  SIMD: 512-bit (x86-64)
    bool AVX512F    = false; //  AVX512 Foundation
    bool AVX512CD   = false; //  AVX512 Conflict Detection
    bool AVX512PF   = false; //  AVX512 Prefetch
    bool AVX512ER   = false; //  AVX512 Exponential + Reciprocal
    bool AVX512VL   = false; //  AVX512 Vector Length Extensions
    bool AVX512BW   = false; //  AVX512 Byte + Word
    bool AVX512DQ   = false; //  AVX512 Doubleword + Quadword
    bool AVX512IFMA = false; //  AVX512 Integer 52-bit Fused Multiply-Add
    bool AVX512VBMI = false; //  AVX512 Vector Byte Manipulation Instructions


    //  ARM64 (Apple Silicon / AArch64)
    bool ARM64       = false;
    bool NEON        = false;
    bool ARM_FMA     = false;
    bool ARM_FP16    = false;
    bool ARM_DOTPROD = false;
    bool ARM_I8MM    = false;
    bool ARM_BF16    = false;
    bool ARM_SME     = false;
    bool ARM_SME2    = false;
    bool ARM_SME_F64 = false;
    int  ARM_SME_SVL = 0; // Streaming SVE vector length in bytes (0 if no SME)


    cpuinfo() {
#if defined( STYX_CPUINFO_X86 )
      // The leaves that tell of features, 0 where the CPU has no such leaf
      const unsigned     last          = unsigned( helpers::cpuid( 0 ).eax );
      const unsigned     last_extended = unsigned( helpers::cpuid( int( 0x80000000 ) ).eax );
      helpers::cpuid_res leaves[3]     = { { 0, 0, 0, 0 }, { 0, 0, 0, 0 }, { 0, 0, 0, 0 } };
      if( last >= 1 ) {
        leaves[0] = helpers::cpuid( 1 );
      }
      if( last >= 7 ) {
        leaves[1] = helpers::cpuid( 7 );
      }
      if( last_extended >= 0x80000001 ) {
        leaves[2] = helpers::cpuid( int( 0x80000001 ) );
      }
      // The CPU having ymm and zmm registers isn't enough, the OS must also save them when it
      // switches threads. XGETBV tells, and is there only when the OS uses XSAVE.
      const bool               asks  = ( leaves[0].ecx & ( 1 << 27 ) ) != 0;
      const unsigned long long saved = asks ? helpers::xgetbv( _XCR_XFEATURE_ENABLED_MASK ) : 0;
      for( const x86_flag &f : x86_flags() ) {
        const bool has = ( unsigned( leaves[f.leaf].*f.part ) >> f.bit & 1 ) != 0;
        this->*f.flag  = has && helpers::saves_state( saved, x86_groups()[f.group].needs );
      }
#elif defined( STYX_CPUINFO_ARM64 )
      ARM64   = true;
      NEON    = true; // Mandatory in AArch64
      ARM_FMA = true; // Mandatory in AArch64
#if defined( __APPLE__ )
      NEON        = helpers::sysctl_int( "hw.optional.arm.AdvSIMD" ) != 0 ||
                    helpers::sysctl_int( "hw.optional.neon" ) != 0;
      ARM_FP16    = helpers::sysctl_int( "hw.optional.arm.FEAT_FP16" ) != 0;
      ARM_DOTPROD = helpers::sysctl_int( "hw.optional.arm.FEAT_DotProd" ) != 0;
      ARM_I8MM    = helpers::sysctl_int( "hw.optional.arm.FEAT_I8MM" ) != 0;
      ARM_BF16    = helpers::sysctl_int( "hw.optional.arm.FEAT_BF16" ) != 0;
      ARM_SME     = helpers::sysctl_int( "hw.optional.arm.FEAT_SME" ) != 0;
      ARM_SME2    = helpers::sysctl_int( "hw.optional.arm.FEAT_SME2" ) != 0;
      ARM_SME_F64 = helpers::sysctl_int( "hw.optional.arm.FEAT_SME_F64F64" ) != 0;
      ARM_SME_SVL = ARM_SME ? helpers::sysctl_int( "hw.optional.arm.sme_max_svl_b" ) : 0;
#endif
#endif
    }

    void print_support() const {
#if defined( STYX_CPUINFO_ARM64 )
      print_flag( "ARM64", ARM64 );
      print_flag( "NEON", NEON );
      print_flag( "ARM_FMA", ARM_FMA );
      print_flag( "ARM_FP16", ARM_FP16 );
      print_flag( "ARM_DOTPROD", ARM_DOTPROD );
      print_flag( "ARM_I8MM", ARM_I8MM );
      print_flag( "ARM_BF16", ARM_BF16 );
      print_flag( "ARM_SME", ARM_SME );
      print_flag( "ARM_SME2", ARM_SME2 );
      print_flag( "ARM_SME_F64", ARM_SME_F64 );
      printf( "ARM_SME_SVL  = %d bytes\n", ARM_SME_SVL );
#elif defined( STYX_CPUINFO_X86 )
      int group = 0;
      for( const x86_flag &f : x86_flags() ) {
        if( f.group != group ) {
          group = f.group;
          printf( "\n%s\n", x86_groups()[group].title );
        }
        print_flag( f.name, this->*f.flag );
      }
#endif
    }

    private:
    static void print_flag( const char *name, bool has ) {
      printf( "%-12s = %s\n", name, has ? "true" : "false" );
    }

#if defined( STYX_CPUINFO_X86 )
    // The flags come in groups by the registers they work on, in the order they are printed.
    struct x86_group {
      const char        *title;
      unsigned long long needs; // what the OS must save for them (avx_state above)
    };
    struct x86_flag {
      const char *name;
      bool cpuinfo::*flag;
      int            group;
      int            leaf; // CPUID's 1, 7 or 0x80000001, as 0, 1 or 2; then the register and bit
      int helpers::cpuid_res::*part;
      int                      bit;
    };
    typedef x86_group x86_group_list[4];
    typedef x86_flag  x86_flag_list[31];

    static const x86_group_list &x86_groups() {
      static const x86_group_list groups = {
        { "", 0 },
        { "SIMD: 128-bit operations:", 0 },
        { "SIMD: 256-bit operations:", helpers::avx_state },
        { "SIMD: 512-bit operations:", helpers::avx512_state },
      };
      return groups;
    }

    static const x86_flag_list &x86_flags() {
      typedef helpers::cpuid_res cpuid_res;
      // clang-format off
      static const x86_flag_list flags = {
        { "MMX", &cpuinfo::MMX, 0, 0, &cpuid_res::edx, 23 },
        { "x64", &cpuinfo::x64, 0, 2, &cpuid_res::edx, 29 },
        { "ABM", &cpuinfo::ABM, 0, 2, &cpuid_res::ecx, 5 },
        { "RDRAND", &cpuinfo::RDRAND, 0, 0, &cpuid_res::ecx, 30 },
        { "BMI1", &cpuinfo::BMI1, 0, 1, &cpuid_res::ebx, 3 },
        { "BMI2", &cpuinfo::BMI2, 0, 1, &cpuid_res::ebx, 8 },
        { "ADX", &cpuinfo::ADX, 0, 1, &cpuid_res::ebx, 19 },
        { "PREFETCHWT1", &cpuinfo::PREFETCHWT1, 0, 1, &cpuid_res::ecx, 0 },
        { "SSE", &cpuinfo::SSE, 1, 0, &cpuid_res::edx, 25 },
        { "SSE2", &cpuinfo::SSE2, 1, 0, &cpuid_res::edx, 26 },
        { "SSE3", &cpuinfo::SSE3, 1, 0, &cpuid_res::ecx, 0 },
        { "SSSE3", &cpuinfo::SSSE3, 1, 0, &cpuid_res::ecx, 9 },
        { "SSE41", &cpuinfo::SSE41, 1, 0, &cpuid_res::ecx, 19 },
        { "SSE42", &cpuinfo::SSE42, 1, 0, &cpuid_res::ecx, 20 },
        { "SSE4a", &cpuinfo::SSE4a, 1, 2, &cpuid_res::ecx, 6 },
        { "AES", &cpuinfo::AES, 1, 0, &cpuid_res::ecx, 25 },
        { "SHA", &cpuinfo::SHA, 1, 1, &cpuid_res::ebx, 29 },
        { "AVX", &cpuinfo::AVX, 2, 0, &cpuid_res::ecx, 28 },
        { "XOP", &cpuinfo::XOP, 2, 2, &cpuid_res::ecx, 11 },
        { "FMA3", &cpuinfo::FMA3, 2, 0, &cpuid_res::ecx, 12 },
        { "FMA4", &cpuinfo::FMA4, 2, 2, &cpuid_res::ecx, 16 },
        { "AVX2", &cpuinfo::AVX2, 2, 1, &cpuid_res::ebx, 5 },
        { "AVX512F", &cpuinfo::AVX512F, 3, 1, &cpuid_res::ebx, 16 },
        { "AVX512CD", &cpuinfo::AVX512CD, 3, 1, &cpuid_res::ebx, 28 },
        { "AVX512PF", &cpuinfo::AVX512PF, 3, 1, &cpuid_res::ebx, 26 },
        { "AVX512ER", &cpuinfo::AVX512ER, 3, 1, &cpuid_res::ebx, 27 },
        { "AVX512VL", &cpuinfo::AVX512VL, 3, 1, &cpuid_res::ebx, 31 },
        { "AVX512BW", &cpuinfo::AVX512BW, 3, 1, &cpuid_res::ebx, 30 },
        { "AVX512DQ", &cpuinfo::AVX512DQ, 3, 1, &cpuid_res::ebx, 17 },
        { "AVX512IFMA", &cpuinfo::AVX512IFMA, 3, 1, &cpuid_res::ebx, 21 },
        { "AVX512VBMI", &cpuinfo::AVX512VBMI, 3, 1, &cpuid_res::ecx, 1 },
      };
      // clang-format on
      return flags;
    }
#endif
  };
} // namespace styx

#undef STYX_CPUINFO_X86
#undef STYX_CPUINFO_ARM64
