#pragma once

namespace styx {
  namespace checksum_test {
    TEST_CASE( "mem_checksum" ) {
      uint8 bytes[37];
      for( uint32 i = 0; i < 37; ++i ) {
        bytes[i] = uint8( i * 7 );
      }
      const uint64 whole = mem::checksum( bytes, 37 );
      uint32       same  = 0;
      for( uint32 bit = 0; bit < 37 * 8; ++bit ) {
        bytes[bit / 8] ^= uint8( 1 << bit % 8 );
        same += mem::checksum( bytes, 37 ) == whole ? 1 : 0;
        bytes[bit / 8] ^= uint8( 1 << bit % 8 );
      }
      CHECK( same == 0 );
      CHECK( mem::checksum( bytes, 37 ) == whole );
      // in parts, whose order matters
      CHECK(
        mem::checksum( bytes + 8, 8, mem::checksum( bytes, 8 ) ) == mem::checksum( bytes, 16 )
      );
      CHECK(
        mem::checksum( bytes, 8, mem::checksum( bytes + 8, 8 ) ) != mem::checksum( bytes, 16 )
      );
      CHECK( mem::checksum( nullptr, 0, 5 ) == 5 );
      // the value itself, which saved files hold
      const uint8 one[1] = { 1 };
      CHECK( mem::checksum( one, 1 ) == 0x9e3779b9e17d05acull );
    }
  } // namespace checksum_test
} // namespace styx
