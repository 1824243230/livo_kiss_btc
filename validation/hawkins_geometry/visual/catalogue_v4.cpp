// Keep the v3 extraction and candidate selection identical. Only test the
// new visibility rule for rays which would fail the positive-dot test.
#include "catalogue.cpp"

extern "C" int same_surface_side(int count,const double* points,
    const double* origins,const double* observer,unsigned char* accepted) try {
  if(!catalogue || count<0 || count>1000000 || !points || !origins || !observer || !accepted)
    return -1;
  using Vec=Eigen::Vector3d;
  const Vec eye=Eigen::Map<const Vec>(observer);
  if(!eye.allFinite())return -1;
  int hits=0;
  for(int i=0;i<count;++i) {
    const Vec x=Eigen::Map<const Vec>(points+3*i);
    const Vec c=Eigen::Map<const Vec>(origins+3*i);
    accepted[i]=catalogue->canonical_views && x.allFinite() && c.allFinite() &&
        (x-c).dot(x-eye)<=0. && catalogue->sameSurfaceSide(x,c,eye);
    hits+=accepted[i];
  }
  return hits;
} catch(const std::exception& e) {std::fprintf(stderr,"%s\n",e.what());return -1;}
