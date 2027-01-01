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
      helpers::cpuid_res info                = helpers::cpuid( 0 );
      int                nIds                = info.eax;
      bool               osUsesXSAVE_XRSTORE = false;

      info            = helpers::cpuid( 0x80000000 );
      unsigned nExIds = info.eax;

      //  Detect Features
      if( nIds >= 0x00000001 ) {
        info = helpers::cpuid( 0x00000001 );
        MMX  = ( info.edx & ( (int)1 << 23 ) ) != 0;
        SSE  = ( info.edx & ( (int)1 << 25 ) ) != 0;
        SSE2 = ( info.edx & ( (int)1 << 26 ) ) != 0;
        SSE3 = ( info.ecx & ( (int)1 << 0 ) ) != 0;

        SSSE3 = ( info.ecx & ( (int)1 << 9 ) ) != 0;
        SSE41 = ( info.ecx & ( (int)1 << 19 ) ) != 0;
        SSE42 = ( info.ecx & ( (int)1 << 20 ) ) != 0;
        AES   = ( info.ecx & ( (int)1 << 25 ) ) != 0;

        AVX  = ( info.ecx & ( (int)1 << 28 ) ) != 0;
        FMA3 = ( info.ecx & ( (int)1 << 12 ) ) != 0;

        RDRAND = ( info.ecx & ( (int)1 << 30 ) ) != 0;

        osUsesXSAVE_XRSTORE = ( info.ecx & ( (int)1 << 27 ) ) != 0;
      }
      if( nIds >= 0x00000007 ) {
        info = helpers::cpuid( 0x00000007 );
        AVX2 = ( info.ebx & ( (int)1 << 5 ) ) != 0;

        BMI1        = ( info.ebx & ( (int)1 << 3 ) ) != 0;
        BMI2        = ( info.ebx & ( (int)1 << 8 ) ) != 0;
        ADX         = ( info.ebx & ( (int)1 << 19 ) ) != 0;
        SHA         = ( info.ebx & ( (int)1 << 29 ) ) != 0;
        PREFETCHWT1 = ( info.ecx & ( (int)1 << 0 ) ) != 0;

        AVX512F    = ( info.ebx & ( (int)1 << 16 ) ) != 0;
        AVX512CD   = ( info.ebx & ( (int)1 << 28 ) ) != 0;
        AVX512PF   = ( info.ebx & ( (int)1 << 26 ) ) != 0;
        AVX512ER   = ( info.ebx & ( (int)1 << 27 ) ) != 0;
        AVX512VL   = ( info.ebx & ( (int)1 << 31 ) ) != 0;
        AVX512BW   = ( info.ebx & ( (int)1 << 30 ) ) != 0;
        AVX512DQ   = ( info.ebx & ( (int)1 << 17 ) ) != 0;
        AVX512IFMA = ( info.ebx & ( (int)1 << 21 ) ) != 0;
        AVX512VBMI = ( info.ecx & ( (int)1 << 1 ) ) != 0;
      }
      if( nExIds >= 0x80000001 ) {
        info  = helpers::cpuid( 0x80000001 );
        x64   = ( info.edx & ( (int)1 << 29 ) ) != 0;
        ABM   = ( info.ecx & ( (int)1 << 5 ) ) != 0;
        SSE4a = ( info.ecx & ( (int)1 << 6 ) ) != 0;
        FMA4  = ( info.ecx & ( (int)1 << 16 ) ) != 0;
        XOP   = ( info.ecx & ( (int)1 << 11 ) ) != 0;
      }
      bool avx_256_sup = false;
      bool avx_512_sup = false;

      // Checking for AVX requires 3 things:
      // 1) CPUID indicates that the OS uses XSAVE and XRSTORE
      //     instructions (allowing saving YMM registers on context
      //     switch)
      // 2) CPUID indicates support for AVX
      // 3) XGETBV indicates the AVX registers will be saved and
      //     restored on context switch
      //
      // Note that XGETBV is only available on 686 or later CPUs, so
      // the instruction needs to be conditionally run.
      if( osUsesXSAVE_XRSTORE ) {
        // Check if the OS will save the YMM registers
        unsigned long long xcrFeatureMask = helpers::xgetbv( _XCR_XFEATURE_ENABLED_MASK );
        avx_256_sup = helpers::saves_state( xcrFeatureMask, helpers::avx_state );
        avx_512_sup = helpers::saves_state( xcrFeatureMask, helpers::avx512_state );
      }
      AVX  = AVX && avx_256_sup;
      AVX2 = AVX2 && avx_256_sup;
      FMA3 = FMA3 && avx_256_sup; // these work on ymm registers too
      FMA4 = FMA4 && avx_256_sup;
      XOP  = XOP && avx_256_sup;

      AVX512F    = AVX512F && avx_512_sup;
      AVX512CD   = AVX512CD && avx_512_sup;
      AVX512PF   = AVX512PF && avx_512_sup;
      AVX512ER   = AVX512ER && avx_512_sup;
      AVX512VL   = AVX512VL && avx_512_sup;
      AVX512BW   = AVX512BW && avx_512_sup;
      AVX512DQ   = AVX512DQ && avx_512_sup;
      AVX512IFMA = AVX512IFMA && avx_512_sup;
      AVX512VBMI = AVX512VBMI && avx_512_sup;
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
      printf( "ARM64        = %s\n", ARM64 ? "true" : "false" );
      printf( "NEON         = %s\n", NEON ? "true" : "false" );
      printf( "ARM_FMA      = %s\n", ARM_FMA ? "true" : "false" );
      printf( "ARM_FP16     = %s\n", ARM_FP16 ? "true" : "false" );
      printf( "ARM_DOTPROD  = %s\n", ARM_DOTPROD ? "true" : "false" );
      printf( "ARM_I8MM     = %s\n", ARM_I8MM ? "true" : "false" );
      printf( "ARM_BF16     = %s\n", ARM_BF16 ? "true" : "false" );
      printf( "ARM_SME      = %s\n", ARM_SME ? "true" : "false" );
      printf( "ARM_SME2     = %s\n", ARM_SME2 ? "true" : "false" );
      printf( "ARM_SME_F64  = %s\n", ARM_SME_F64 ? "true" : "false" );
      printf( "ARM_SME_SVL  = %d bytes\n", ARM_SME_SVL );
#else
      printf( "MMX          = %s\n", MMX ? "true" : "false" );
      printf( "x64          = %s\n", x64 ? "true" : "false" );
      printf( "ABM          = %s\n", ABM ? "true" : "false" );
      printf( "RDRAND       = %s\n", RDRAND ? "true" : "false" );
      printf( "BMI1         = %s\n", BMI1 ? "true" : "false" );
      printf( "BMI2         = %s\n", BMI2 ? "true" : "false" );
      printf( "ADX          = %s\n", ADX ? "true" : "false" );
      printf( "PREFETCHWT1  = %s\n", PREFETCHWT1 ? "true" : "false" );

      printf( "\nSIMD: 128-bit operations:\n" );
      printf( "SSE          = %s\n", SSE ? "true" : "false" );
      printf( "SSE2         = %s\n", SSE2 ? "true" : "false" );
      printf( "SSE3         = %s\n", SSE3 ? "true" : "false" );
      printf( "SSSE3        = %s\n", SSSE3 ? "true" : "false" );
      printf( "SSE41        = %s\n", SSE41 ? "true" : "false" );
      printf( "SSE42        = %s\n", SSE42 ? "true" : "false" );
      printf( "SSE4a        = %s\n", SSE4a ? "true" : "false" );
      printf( "AES          = %s\n", AES ? "true" : "false" );
      printf( "SHA          = %s\n", SHA ? "true" : "false" );

      printf( "\nSIMD: 256-bit operations:\n" );
      printf( "AVX          = %s\n", AVX ? "true" : "false" );
      printf( "XOP          = %s\n", XOP ? "true" : "false" );
      printf( "FMA3         = %s\n", FMA3 ? "true" : "false" );
      printf( "FMA4         = %s\n", FMA4 ? "true" : "false" );
      printf( "AVX2         = %s\n", AVX2 ? "true" : "false" );

      printf( "\nSIMD: 512-bit operations:\n" );
      printf( "AVX512F      = %s\n", AVX512F ? "true" : "false" );
      printf( "AVX512CD     = %s\n", AVX512CD ? "true" : "false" );
      printf( "AVX512PF     = %s\n", AVX512PF ? "true" : "false" );
      printf( "AVX512ER     = %s\n", AVX512ER ? "true" : "false" );
      printf( "AVX512VL     = %s\n", AVX512VL ? "true" : "false" );
      printf( "AVX512BW     = %s\n", AVX512BW ? "true" : "false" );
      printf( "AVX512DQ     = %s\n", AVX512DQ ? "true" : "false" );
      printf( "AVX512IFMA   = %s\n", AVX512IFMA ? "true" : "false" );
      printf( "AVX512VBMI   = %s\n", AVX512VBMI ? "true" : "false" );
#endif
    }
  };
} // namespace styx

#undef STYX_CPUINFO_X86
#undef STYX_CPUINFO_ARM64
