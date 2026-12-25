#pragma once
namespace {
void DarkTextureFallback() {
  SAVioManager vio;
  cv::Mat dark(51,51,CV_8UC1);
  cv::RNG rng(149);
  rng.fill(dark,cv::RNG::UNIFORM,0,19);
  REQUIRE(vio.corridorPatch(dark,{25,25}));
  dark.colRange(0,12).setTo(0);
  REQUIRE(vio.corridorPatch(dark,{25,25}));
  REQUIRE(!vio.corridorPatch(dark,{5,25}));
  for(int intensity:{0,3,180,255}) {
    dark.setTo(intensity);
    REQUIRE(!vio.corridorPatch(dark,{25,25}));
  }
  for(int i=0;i<dark.cols;++i) dark.col(i).setTo((i%2)*15);
  REQUIRE(!vio.corridorPatch(dark,{25,25}));
}
}
