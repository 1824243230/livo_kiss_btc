#include "map_evidence.cpp"
#include <iostream>
#include <chrono>
using namespace sa_localization;
using V=Eigen::Vector3d;
static int tests() {
  int failed=0;
  for(int mode=0; mode<12; ++mode) {
    MapEvidence m;
    for(int y=-1;y<=1;y++) for(int z=-1;z<=1;z++) {
      if(mode==8 && z!=0) continue;
      V p(25.05, .125+.25*y,.125+.25*z);
      m.addRay(V(20.,0.,0.),p,1,100+10*y+z);
      m.addRay(V(mode==7?20.:19.,0.,0.),p,mode==1?1:2,200+10*y+z);
      // A grazing view traverses the surface voxel on the near side.
      for(double offset: {-.2,.2}) m.addRay({25.01,-1.,p.z()+.01},{25.01,2.+offset,p.z()+.01},3,400+10*z+(offset>0));
    }
    if(mode==4 || mode==5 || mode==6) m.addRay({5.,.125,.125},{12.1,.125,.125},7,1);
    if(mode==5 || mode==6) m.addRay({6.,.125,.125},{12.1,.125,.125},8,1);
    if(mode==6) for(double offset: {-.2,.2})m.addRay({12.01,-1.,.125},{12.01,2.+offset,.125},9,3+(offset>0));
    if(mode==10)m.addRay({24.,.125,.125},{27.,.125,.125},11,5);
    if(mode==11)for(double offset: {-.2,.2}) {
      m.addRay({24.81,-1.,.125},{24.81,2.+offset,.125},12,5+(offset>0));
      m.addRay({-10.,.125,.125},{24.85,.125,.125},13,5);
    }
    V o(0.,.125,.125),p(25.05,.125,.125);
    if(mode==2)o.x()=50.;
    if(mode==3)p.x()=25.23;
    if(mode==9)o=V(24.9,-25.,.125);
    double residual;
    auto v=m.probe(o,p,.35,&residual);
    std::cout<<"case "<<mode<<" vote "<<int(v)<<" residual "<<residual<<std::endl;
    if((mode==0 && (v!=RayVote::Support || !std::isfinite(residual))) ||
       (mode==5 && v!=RayVote::Conflict) || (mode!=0 && mode!=5 && v!=RayVote::Unknown)) ++failed;
  }
  return failed;
}
int main(int argc,char**argv) {
  if(argc<2)return tests();
  std::ifstream input(argv[1],std::ios::binary);
  input.exceptions(std::ios::badbit|std::ios::failbit);
  std::string line;std::getline(input,line);
  uint64_t n,v,id,s,prev=0;
  unsigned h,w;
  auto read=[&](auto& a){input.read(reinterpret_cast<char*>(&a),sizeof(a));};
  read(n);read(v);read(h);read(w);
  input.seekg(h*w,std::ios::cur);
  MapEvidence m;
  std::vector<std::pair<V,V>> holdout;
  int scan=0;
  for(size_t i=0;i<n;++i) {
    Eigen::Vector3f origin,point;
    read(s);read(id);read(origin);read(point);
    V o=origin.cast<double>(), p=point.cast<double>();
    if(prev!=s)++scan;
    prev=s;
    if(scan%10==0) {if((p-o).norm()>20. && (p-o).norm()<150.)holdout.emplace_back(o,p);}
    else m.addRay(o,p,s,id);
  }
  std::cerr<<m.size()<<" training rays, "<<holdout.size()<<" held-out far rays\n";
  std::vector<int> result(holdout.size());
  for(int k=0;k<5;++k) {
    int counts[3]={};
    auto start=std::chrono::steady_clock::now();
    for(size_t i=0;i<holdout.size();i++) {
      auto& [o,p]=holdout[i];
      double residual;
      auto vote=m.probe(o,p,.35,&residual);
      if(vote==RayVote::Support && (!std::isfinite(residual) || residual>.35)) return 2;
      result[i]=int(vote);
      ++counts[result[i]];
    }
    std::cerr<<"unknown "<<counts[0]<<" support "<<counts[1]<<" conflict "<<counts[2]<<" elapsed "<<std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()<<std::endl;
  }
  for(int v:result)std::cout<<v<<'\n';
}
