#pragma once
// The test programs' main, after their tests. validations/validations.cpp has its own. A program
// built from every layer's object (STYX_TEST_PART, build.zig) has it in the memory layer's, whose
// test starts the program again.
#if !defined( STYX_VALIDATIONS ) && \
  ( !defined( STYX_TEST_PART ) || defined( STYX_TEST_REGION_CHILD ) )
int TEST_MAIN_CC main( int argc, char* argv[] ) {
#if defined( STYX_TEST_REGION_CHILD )
  // --region-child <file>: the second process of region_restore_in_another_process.
  if( argc == 3 && std::strcmp( argv[1], "--region-child" ) == 0 ) {
    return styx::region_test::region_child( argv[2] );
  }
#endif
  return run_catch( argc, argv );
}
#endif
