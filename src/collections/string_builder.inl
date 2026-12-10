#pragma once
#include <charconv>
#include <system_error>

namespace styx {
  namespace col {
    inline string_builder::string_builder( mem::arena_ref a )
    : arena_( a ), data_( nullptr ), size_( 0 ), cap_( 0 ), resets_( a.reset_count() ) {}

    inline string_builder::string_builder( string_builder &&other ) noexcept
    : arena_( other.arena_ ), data_( other.data_ ), size_( other.size_ ), cap_( other.cap_ ),
      resets_( other.resets_ ) {
      other.data_ = nullptr;
      other.size_ = 0;
      other.cap_  = 0;
    }
    inline string_builder &string_builder::operator=( string_builder &&other ) noexcept {
      if( this != &other ) {
        arena_      = other.arena_;
        data_       = other.data_;
        size_       = other.size_;
        cap_        = other.cap_;
        resets_     = other.resets_;
        other.data_ = nullptr;
        other.size_ = 0;
        other.cap_  = 0;
      }
      return *this;
    }

    inline char *string_builder::room( std::size_t n ) {
      helpers::check_resets( arena_, data_, resets_, "string_builder" );
      if( n >= cap_ - size_ ) {
        if( data_ == nullptr ) {
          resets_ = arena_.reset_count();
        }
        const helpers::text_block b =
          helpers::grow_text( arena_, data_, size_, cap_, size_ + n + 1 );
        data_ = b.data;
        cap_  = b.cap;
      }
      return data_ + size_;
    }

    inline void string_builder::append( str_slice s ) {
      if( s.size == 0 ) {
        return;
      }
      char *p = room( s.size );
      mem::copy( p, s.data, s.size );
      size_ += s.size;
    }
    inline void string_builder::append( char c ) {
      *room( 1 ) = c;
      ++size_;
    }
    inline void string_builder::append_code_point( char32_t c ) {
      const utf8_bytes b = encode_utf8( c );
      char            *p = room( b.size );
      for( std::size_t i = 0; i < b.size; ++i ) {
        p[i] = b.bytes[i];
      }
      size_ += b.size;
    }
    inline void string_builder::append_int( int64 v ) {
      size_ += helpers::format_int( room( 20 ), v );
    }
    inline void string_builder::append_uint( uint64 v ) {
      size_ += helpers::format_uint( room( 20 ), v );
    }
    inline void string_builder::append_fp64( fp64 v ) {
      const std::size_t          n = 32; // the longest is 24: -1.7976931348623157e+308
      char                      *p = room( n );
      const std::to_chars_result r = std::to_chars( p, p + n, v );
      size_ += std::size_t( r.ptr - p );
    }
    inline void string_builder::append_fixed( fp64 v, int decimals ) {
      if( decimals < 0 ) {
        decimals = 0;
      }
      // Below 1e15 the integer part has at most 16 digits; a larger value can take 309.
      std::size_t n = 24 + std::size_t( decimals );
      for( int attempt = 0; attempt < 2; ++attempt ) {
        char                      *p = room( n );
        const std::to_chars_result r =
          std::to_chars( p, p + n, v, std::chars_format::fixed, decimals );
        if( r.ec == std::errc() ) {
          size_ += std::size_t( r.ptr - p );
          return;
        }
        n = 320 + std::size_t( decimals );
      }
    }

    inline std::size_t string_builder::size() const { return size_; }
    inline str_slice   string_builder::contents() const {
      return data_ != nullptr ? str_slice( data_, size_ ) : str_slice();
    }
    inline str string_builder::finish() {
      if( data_ == nullptr ) {
        return str();
      }
      helpers::check_resets( arena_, data_, resets_, "string_builder" );
      data_[size_] = 0;                             // room() always keeps a byte for it
      arena_.resize_last( data_, cap_, size_ + 1 ); // gives the rest back if still last
      const str s( data_, size_ );
      data_ = nullptr;
      size_ = 0;
      cap_  = 0;
      return s;
    }
  } // namespace col
} // namespace styx
