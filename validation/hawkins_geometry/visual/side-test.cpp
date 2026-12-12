#include "test_support.h"
#include "verified_visual_test.h"
int main(int argc,char**argv) {
 return test_support::run(argc,argv,{{"ReverseWallVisibility",ReverseWallVisibility}});
}
