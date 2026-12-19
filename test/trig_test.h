#pragma once
#include <cmath>
#include <limits>
#include <random>
#include <vector>

namespace styx {
  namespace trig_test {

    // Double is compared with the C library, which is itself up to ~1 ulp off, so the difference
    // can reach 2 ulp (measured 1 with clang, 2 with MSVC); 3 leaves a margin for other C library
    // versions. Fast trig changes only MSVC float.
    static const double DOUBLE_ULP_TOL = 3;
#if defined( VECMATH_FAST_TRIG_ON ) && defined( _MSC_VER ) && !defined( __clang__ )
    // fast float on MSVC: SVML, up to 2 ulp
    static const double FLOAT_ULP_TOL = 4;
#else
    // float is correctly rounded (measured 0 ulp)
    static const double FLOAT_ULP_TOL = 1;
#endif

    inline double ulp_of( float r ) {
      float a = std::fabs( r );
      if( a < ( std::numeric_limits<float>::min )() ) {
        a = ( std::numeric_limits<float>::min )();
      }
      return double( std::nextafter( a, std::numeric_limits<float>::infinity() ) ) - a;
    }
    inline double ulp_of( double r ) {
      double a = std::fabs( r );
      if( a < ( std::numeric_limits<double>::min )() ) {
        a = ( std::numeric_limits<double>::min )();
      }
      return std::nextafter( a, std::numeric_limits<double>::infinity() ) - a;
    }

    // The result type of sin_cos for each precision, so the accuracy check can be one template.
    template <class T> struct sincos_res_of;
    template <> struct sincos_res_of<float> {
      typedef sincos_res32 type;
    };
    template <> struct sincos_res_of<double> {
      typedef sincos_res64 type;
    };

    // The largest error found and the angle where it happened.
    template <class T> struct ulp_error {
      double ulp;
      T      worst_x;
    };

    // Largest error of sin_cos over the angles, in ulps of the reference. Float is compared with
    // the double C library result rounded to float (exact for float); double with the C library.
    template <class T> ulp_error<T> max_ulp_error( const std::vector<T> &xs ) {
      ulp_error<T> worst = { 0, 0 };
      for( T x : xs ) {
        typename sincos_res_of<T>::type sc = sin_cos( x );
        T      rs = T( std::sin( double( x ) ) ), rc = T( std::cos( double( x ) ) );
        double e = std::fmax(
          std::fabs( double( sc.sin ) - rs ) / ulp_of( rs ),
          std::fabs( double( sc.cos ) - rc ) / ulp_of( rc )
        );
        if( !( e <= worst.ulp ) ) {
          worst.ulp = e, worst.worst_x = x; // also catches NaN
        }
      }
      return worst;
    }

    template <class T> std::vector<T> random_angles( double range, unsigned seed, size_t count ) {
      std::mt19937_64                        rng( seed );
      std::uniform_real_distribution<double> d( -range, range );
      std::vector<T>                         xs( count );
      for( T &x : xs ) {
        x = T( d( rng ) );
      }
      return xs;
    }
    // k * pi/2 to about double precision without long double (whose size depends on the
    // compiler): pi/2 = HI + LO (error 1.5e-33), and fma gives the exact rounding error of k * HI.
    inline double k_half_pi( double k ) {
      const double hi = 1.5707963267948966, lo = 6.123233995736766e-17;
      double       p = k * hi;
      return p + ( std::fma( k, hi, -p ) + k * lo );
    }

    // angles within a few ulps of k * pi/2, where sin or cos is close to 0
    template <class T>
    std::vector<T> near_zero_angles( double range, unsigned seed, size_t count ) {
      std::mt19937_64                          rng( seed );
      std::uniform_int_distribution<long long> kd( 1, (long long)( range / 1.5707963 ) );
      std::uniform_int_distribution<int>       od( -4, 4 );
      std::vector<T>                           xs( count );
      for( T &x : xs ) {
        x = T( k_half_pi( double( kd( rng ) ) ) );
        for( int o = od( rng ); o != 0; o += o > 0 ? -1 : 1 ) {
          x = std::nextafter(
            x, o > 0 ? ( std::numeric_limits<T>::max )() : std::numeric_limits<T>::lowest()
          );
        }
      }
      return xs;
    }

    // Accuracy over random angles and angles near the zeros of sin/cos, for 'count' angles per set.
    inline void check_float_accuracy( size_t count ) {
      for( double range : { 3.14159265358979, 100.0, 8192.0, 1e6 } ) {
        ulp_error<float> r = max_ulp_error( random_angles<float>( range, 1, count ) );
        ulp_error<float> z = max_ulp_error( near_zero_angles<float>( range, 2, count ) );
        INFO(
          "|x| < " << range << ": random " << r.ulp << " ulp at x " << r.worst_x << ", near zeros "
                   << z.ulp << " ulp at x " << z.worst_x
        );
        CHECK( r.ulp <= FLOAT_ULP_TOL );
        CHECK( z.ulp <= FLOAT_ULP_TOL );
      }
    }
    inline void check_double_accuracy( size_t count ) {
      for( double range : { 3.14159265358979, 100.0, 1e6, 1e9 } ) {
        ulp_error<double> r = max_ulp_error( random_angles<double>( range, 3, count ) );
        ulp_error<double> z = max_ulp_error( near_zero_angles<double>( range, 4, count ) );
        INFO(
          "|x| < " << range << ": random " << r.ulp << " ulp at x " << r.worst_x << ", near zeros "
                   << z.ulp << " ulp at x " << z.worst_x
        );
        CHECK( r.ulp <= DOUBLE_ULP_TOL );
        CHECK( z.ulp <= DOUBLE_ULP_TOL );
      }
    }

    // Quick versions run with every test run; the full sweeps (10x the angles) are hidden and run
    // on demand with:  tests.exe "[trig]"
    TEST_CASE( "sin_cos_float_accuracy" ) { check_float_accuracy( 2000 ); }
    TEST_CASE( "sin_cos_double_accuracy" ) { check_double_accuracy( 2000 ); }
    TEST_CASE( "sin_cos_float_accuracy_full", "[.trig]" ) { check_float_accuracy( 20000 ); }
    TEST_CASE( "sin_cos_double_accuracy_full", "[.trig]" ) { check_double_accuracy( 20000 ); }

    // atan2 against the C library over every quadrant, at angles spread round the circle and
    // radii from tiny to huge, and near the axes and diagonals where its reductions switch.
    TEST_CASE( "atan2_accuracy" ) {
      std::mt19937_64                        rng( 7 );
      std::uniform_real_distribution<double> angle( -3.141592653589793, 3.141592653589793 );
      std::uniform_real_distribution<double> exponent( -300, 300 );
      double                                 worst = 0;
      for( int i = 0; i < 200000; ++i ) {
        double th = angle( rng );
        if( i % 4 == 1 ) {
          // near an axis or diagonal: a multiple of pi/8 and a tiny step
          th = 3.141592653589793 / 8 * double( int( th * 8 / 3.141592653589793 ) ) +
               ( th - std::trunc( th ) ) * 1e-9;
        }
        const double r = std::pow( 10.0, i % 2 == 0 ? 0.0 : exponent( rng ) );
        const double x = r * std::cos( th ), y = r * std::sin( th );
        if( x == 0 || y == 0 || !std::isfinite( x ) || !std::isfinite( y ) ) {
          continue;
        }
        const double want = std::atan2( y, x );
        const double e    = std::fabs( styx::atan2( y, x ) - want ) / ulp_of( want );
        worst             = e > worst ? e : worst;
      }
      INFO( "worst ulp " << worst );
      CHECK( worst <= DOUBLE_ULP_TOL );
    }

    TEST_CASE( "atan2_special_values" ) {
      const double inf = std::numeric_limits<double>::infinity();
      CHECK( styx::atan2( 1, 1 ) == std::atan2( 1.0, 1.0 ) );
      CHECK( styx::atan2( 0.0, -1.0 ) == std::atan2( 0.0, -1.0 ) );   // pi
      CHECK( styx::atan2( -0.0, -1.0 ) == std::atan2( -0.0, -1.0 ) ); // -pi
      CHECK( styx::atan2( 1.0, 0.0 ) == std::atan2( 1.0, 0.0 ) );
      CHECK( styx::atan2( inf, -inf ) == std::atan2( inf, -inf ) );
      CHECK( std::isnan( styx::atan2( std::nan( "" ), 1.0 ) ) );
      // A result that rounds to pi at the edge stays within [-pi, pi].
      CHECK( std::fabs( styx::atan2( 1e-300, -1.0 ) ) <= 3.141592653589793 );
      CHECK( styx::atan2( 1e300, 1e-300 ) == std::atan2( 1e300, 1e-300 ) );
    }

    TEST_CASE( "sin_cos_special_values" ) {
      const double inf = std::numeric_limits<double>::infinity();
      sincos_res64 d   = sin_cos( 0.0 );
      CHECK( d.sin == 0.0 );
      CHECK( d.cos == 1.0 );
      d = sin_cos( -0.0 );
      CHECK( ( d.sin == 0.0 && std::signbit( d.sin ) ) ); // sin(-0) = -0
      CHECK( d.cos == 1.0 );
      d = sin_cos( inf );
      CHECK( std::isnan( d.sin ) );
      CHECK( std::isnan( d.cos ) );
      d = sin_cos( -inf );
      CHECK( std::isnan( d.sin ) );
      CHECK( std::isnan( d.cos ) );
      d = sin_cos( std::numeric_limits<double>::quiet_NaN() );
      CHECK( std::isnan( d.sin ) );
      CHECK( std::isnan( d.cos ) );
      d = sin_cos( 1e12 ); // beyond the polynomial's range: must still be right
      CHECK( std::fabs( d.sin - std::sin( 1e12 ) ) <= DOUBLE_ULP_TOL * ulp_of( std::sin( 1e12 ) ) );
      CHECK( std::fabs( d.cos - std::cos( 1e12 ) ) <= DOUBLE_ULP_TOL * ulp_of( std::cos( 1e12 ) ) );

      sincos_res32 f = sin_cos( 0.0f );
      CHECK( f.sin == 0.0f );
      CHECK( f.cos == 1.0f );
      f = sin_cos( float( inf ) );
      CHECK( std::isnan( f.sin ) );
      CHECK( std::isnan( f.cos ) );
      f = sin_cos( 1e12f );
      CHECK(
        std::fabs( f.sin - float( std::sin( double( 1e12f ) ) ) ) <=
        FLOAT_ULP_TOL * ulp_of( float( std::sin( double( 1e12f ) ) ) )
      );
    }

  } // namespace trig_test
} // namespace styx
