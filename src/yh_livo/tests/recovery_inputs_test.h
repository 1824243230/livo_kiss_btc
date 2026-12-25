#pragma once
#include "recovery_inputs.h"
#include "test_support.h"

namespace {
void UniqueEvidenceAcrossFrames() {
  using namespace yh_livo;
  RecoveryInputs stream;
  for (uint64_t id : {1,2,4,4,5,0}) {
    RecoveryEcho e{1000000000,id,3,1000000000+int64_t(6-id)*1000000,{1.,2.,3.}};
    stream.append(e,3);
  }
  stream.append({0,1,4,1005000000,{1.,1.,1.}},3);
  stream.append({1000000000,3,4,1005000000,{1.,1.,1.}},2);
  auto first=stream.take(1.,1.003);
  REQUIRE(first.size()==1 && first[0].index==4);
  auto second=stream.take(1.003,1.010);
  REQUIRE(second.size()==1 && second[0].index==1);
  REQUIRE(stream.take(1.,1.010).empty());
  RecoveryInputs boundary;
  boundary.append({1000000000,1,3,1005000000,{1.,1.,1.}},3);
  REQUIRE(boundary.take(1.,1.005).empty());
  REQUIRE(boundary.take(1.005,1.01).size()==1);
  RecoveryCells cells;
  REQUIRE(cells.reserve({0,0,0},1));
  REQUIRE(!cells.reserve({2,1,0},1));
  REQUIRE(cells.reserve({3,0,0},1));
  REQUIRE(!cells.reserve({3,0,0},0));
  RecoveryVoxels unions;
  REQUIRE(unions.add({1,0,0},{100,3}));
  REQUIRE(unions.add({1,0,0},{100,0}));
  REQUIRE(!unions.add({2,0,0},{100,0}));
  REQUIRE(!unions.add({2,0,0},{0,6}));
  REQUIRE(!unions.add({2,0,0},{100,2}));
  REQUIRE(unions.support.size()==1 && unions.support.begin()->second.size()==2);
  REQUIRE(unions.support.begin()->second[0].second==3);
  RecoveryEvidence merged;
  REQUIRE(merged.claim(first));
  REQUIRE(!merged.claim(first));
  auto both=first; both.insert(both.end(),second.begin(),second.end());
  REQUIRE(!merged.claim(both));
  REQUIRE(merged.claim(second));
  REQUIRE(!merged.claim({}));
}
}
