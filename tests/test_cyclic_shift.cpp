#include <vcf_lgd/lgd_descriptor.h>
#include <cassert>
#include <cmath>
#include <iostream>
#include <random>
#include <vector>

using namespace vcf_lgd;
int main()
{
  std::mt19937 rng(20261101);
  std::uniform_real_distribution<float> angle(-3.13f,3.13f), dist(2.0f,77.0f), elev(-1.25f,1.25f);
  for(int nSectors : {12,30,60,72})
  {
    const float stepAngle = 2.0f * static_cast<float>(M_PI) / nSectors;
    std::vector<LGDPoint3D> query, hist;
    std::uniform_int_distribution<int> sec(0,nSectors-1);
    std::uniform_real_distribution<float> pos(0.20f,0.80f);
    for(int i=0;i<13000;++i)
    {
      const float a=(sec(rng)+pos(rng))*stepAngle, z=elev(rng), r=dist(rng);
      query.emplace_back(r*std::cos(z)*std::cos(a),r*std::cos(z)*std::sin(a),r*std::sin(z));
      const float b=(sec(rng)+pos(rng))*stepAngle, rz=elev(rng), rr=dist(rng);
      hist.emplace_back(rr*std::cos(rz)*std::cos(b),rr*std::cos(rz)*std::sin(b),rr*std::sin(rz));
    }
    for(bool cw : {false,true})
    {
      const auto R=Eigen::Matrix3f::Identity();
      auto base=buildLGDDescriptor(query,R,0.0f,16,nSectors,80.0f,2,15,cw);
      auto previous=buildLGDDescriptor(hist,R,0.0f,16,nSectors,80.0f,2,15,cw);
      if(cw) { evaluateLGDConfidence(base,2.0f,0.2f); evaluateLGDConfidence(previous,2.0f,0.2f); }
      for(int shift=-3; shift<=3; ++shift)
      {
        auto regenerated=buildLGDDescriptor(query,R,shift*stepAngle,16,nSectors,80.0f,2,15,cw);
        if(cw) evaluateLGDConfidence(regenerated,2.0f,0.2f);
        for(int i=0;i<16*nSectors;i++)
        {
          int h=i%nSectors, v=i/nSectors;
          int u=(h-shift)%nSectors;if(u<0)u+=nSectors;
          const auto &a=base.cells[v*nSectors+u];
          const auto &b=regenerated.cells[i];
          if(a.count!=b.count || std::fabs(a.median-b.median)>1e-4f ||
             std::fabs(a.confidence-b.confidence)>1e-3f)
          {
             std::cerr<<"Mismatch sectors="<<nSectors<<" shift="<<shift<<" i="<<i
                      <<" count="<<a.count<<" vs "<<b.count<<" median="<<a.median<<" "<<b.median<<" confidence="<<a.confidence<<" "<<b.confidence<<"\n";
             return 1;
          }
        }
        LGDMatchStats sa,sb;
        float fast=compareLGDDescriptors(base,previous,&sa,LGDConfidencePairMode::kMin,cw,shift);
        float old=compareLGDDescriptors(regenerated,previous,&sb,LGDConfidencePairMode::kMin,cw);
        if(std::fabs(fast-old)>1e-5f || sa.supportCells != sb.supportCells ||
           std::fabs(sa.medianDifference-sb.medianDifference)>1e-5f)
        {
          std::cerr<<"score mismatch: "<<fast<<" "<<old<<"\n";return 2;
        }
      }
    }
  }
  std::cout<<"Cyclic-index perturbation matches re-rotated pointcloud (median, confidence, cosine, support), all cases OK.\n";
  return 0;
}
