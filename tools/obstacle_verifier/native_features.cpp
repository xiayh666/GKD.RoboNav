// Experimental feature packing kernel. Spatial queries remain SciPy cKDTree.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>
namespace {
double median(std::vector<double> v) {
 const auto m=v.size()/2;
 std::nth_element(v.begin(),v.begin()+m,v.end());
 const double high=v[m];
 return v.size()%2?high:(high+*std::max_element(v.begin(),v.begin()+m))*.5;
}
std::size_t rank(std::size_t i,std::size_t n,std::size_t samples){
 if(samples==1)return 0;
 if(i==samples-1)return n-1;
 return static_cast<std::size_t>(i*((n-1)/static_cast<double>(samples-1)));
}
}
extern "C" int region_features(std::int64_t n,std::int64_t rows,std::int64_t total,
 const double* points,const std::int64_t* cells,const double* d3,const double* d8,
 const std::int64_t* candidates,const double* centers,const std::int64_t* offsets,
 const std::int64_t* indices,float* features,float* stats,std::int64_t* chosen) noexcept {
 try {
  if(n<=0||rows<=0||total<=0||offsets[0]!=0||offsets[rows]!=total)return 1;
  for(std::int64_t row=0;row<rows;++row){
   const auto begin=offsets[row],end=offsets[row+1];
   if(begin<0||end>total||begin>=end)return 2;
   std::vector<std::int64_t> inner,outer;std::vector<double> heights,distances;
   heights.reserve(end-begin);double low=INFINITY,high=-INFINITY;
   const auto x=candidates[row*2+1],y=candidates[row*2];
   for(auto j=begin;j<end;++j){
    const auto id=indices[j];if(id<0||id>=n)return 3;
    heights.push_back(points[id*3+2]);
    if(cells[id*2]==x&&cells[id*2+1]==y){inner.push_back(id);distances.push_back(d3[id]);low=std::min(low,points[id*3+2]);high=std::max(high,points[id*3+2]);}
    else outer.push_back(id);
   }
   if(inner.empty())return 4;
   const double z0=median(heights);const auto take=std::min<std::size_t>(24,inner.size());
   stats[row*4]=std::log1p(inner.size());stats[row*4+1]=std::log1p(end-begin);stats[row*4+2]=high-low;stats[row*4+3]=median(distances);
   for(std::size_t i=0;i<48;++i){
    const auto id=i<take||outer.empty()?inner[rank(i%take,inner.size(),take)]:outer[rank(i-take,outer.size(),48-take)];
    chosen[row*48+i]=id;float* out=features+(row*48+i)*6;
    out[0]=points[id*3]-centers[row*2];out[1]=points[id*3+1]-centers[row*2+1];out[2]=points[id*3+2]-z0;
    out[3]=std::log1p(d3[id]/.1);out[4]=std::log1p(d8[id]/.1);out[5]=cells[id*2]==x&&cells[id*2+1]==y;
   }
  }
  return 0;
 }catch(...){return 5;}
}
