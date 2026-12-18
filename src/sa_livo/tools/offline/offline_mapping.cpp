// SPDX-License-Identifier: GPL-2.0-only
#include "offline_export.h"
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <unistd.h>

int main(int argc,char** argv) try {
  if(argc==3 && std::string(argv[1])=="--verify") {
    sa_offline::verify(argv[2]);
    std::cout<<"verified "<<argv[2]<<"\n";
    return 0;
  }
  if(argc==7 && std::string(argv[1])=="--manifest" && std::string(argv[3])=="--holdout" &&
      std::string(argv[5])=="--output") {
    if(std::filesystem::exists(argv[6])) throw std::runtime_error("output already exists");
    const auto r=sa_offline::readRecording(sa_offline::manifest(argv[2]));
    sa_offline::checkLegacyHoldout(r,argv[4],argv[6]);
    return 0;
  }
  const bool configured=(argc==6 || argc==7) && std::string(argv[argc-2])=="--profile";
  const int count=argc-(configured?2:0);
  const bool inspect=count==4 && std::string(argv[3])=="--inspect";
  const bool output=count==5 && std::string(argv[3])=="--output";
  if((!inspect && !output) || std::string(argv[1])!="--manifest")
    throw std::invalid_argument("usage: offline_mapping --manifest INPUT.json (--inspect | --output NEW_DIR) [--profile FILE]\n"
                                "       offline_mapping --manifest INPUT.json --holdout C0_DIR --output NEW_DIR\n"
                                "       offline_mapping --verify DIR");
  if(output && std::filesystem::exists(argv[4])) throw std::runtime_error("output already exists");
  const auto p=configured?sa_offline::profile(argv[argc-1]):sa_offline::Profile{};
  const auto r=sa_offline::readRecording(sa_offline::manifest(argv[2]),p);
  if(configured)
    std::cout<<"variant="<<p.variant<<" init="<<r.origin.first<<".."<<r.origin.last
             <<" samples="<<r.origin.count<<" scale="<<std::setprecision(17)<<r.origin.scale<<std::endl;
  std::cout<<"frames="<<r.frames.size()<<" imu="<<r.imu.size()<<" scans="<<r.scans.size()
           <<" points="<<r.points<<" unsupported="<<r.unsupported
           <<" duplicates="<<r.duplicates.size()<<std::endl;
  if(output) sa_offline::publish(r,sa_offline::optimize(r),argv[4]);
  return 0;
} catch(const std::exception& e) {
  std::cerr<<"offline_mapping failed: "<<e.what()<<"\n";
  if((argc==5 || argc==7) && std::string(argv[1])=="--manifest" && std::string(argv[3])=="--output") {
    auto failure=std::string(argv[4])+".failure.XXXXXX";
    const int fd=mkstemp(failure.data());
    if(fd>=0) {
      close(fd);
      // Quoted YAML scalars fold literal line breaks. Let the emitter
      // escape newlines and indentation in the complete Ceres report.
      YAML::Emitter record;
      record<<YAML::BeginMap
            <<YAML::Key<<"complete"<<YAML::Value<<false
            <<YAML::Key<<"manifest"<<YAML::Value<<YAML::DoubleQuoted<<argv[2]
            <<YAML::Key<<"error"<<YAML::Value<<YAML::DoubleQuoted<<e.what()
            <<YAML::EndMap;
      std::ofstream(failure)<<record.c_str()<<'\n';
    }
  }
  return 1;
}
