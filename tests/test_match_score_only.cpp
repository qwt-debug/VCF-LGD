#include <vcf_lgd/lgd_descriptor.h>
#include <cassert>
#include <cmath>
#include <iostream>
#include <random>
using namespace vcf_lgd;

static LGDDescriptor example(std::mt19937 & rng, bool withConfidence)
{
  LGDDescriptor d;
  d.rings = 30; d.sectors = 60; d.maxRange = 80.0f;
  d.verticalLayerMin = 2; d.verticalLayerMax = 29;
  d.cells.resize(d.rings * d.sectors);
  std::uniform_real_distribution<float> unit(0.0f, 1.0f);
  for(int v=1;v<29;++v)
  {
    for(int h=0;h<60;++h)
    {
      LGDCellStat & c=d.cells[v*60+h];
      if(unit(rng)<0.3f) continue;
      c.count=3;
      c.median=1.0f+unit(rng)*70.0f;
      c.variance=withConfidence ? unit(rng)*6.0f : 0.0f;
      ++d.nonEmptyCells;
    }
  }
  if(withConfidence) evaluateLGDConfidence(d,2.0f,0.2f);
  return d;
}

int main()
{
  std::mt19937 rng(20261102);
  for(bool cw : {false,true})
  {
    const auto current=example(rng,cw), history=example(rng,cw);
    for(auto mode : {LGDConfidencePairMode::kMin,LGDConfidencePairMode::kMax})
    {
      float best=-1.0f;
      int bestShift=0;
      for(int shift=-3;shift<=3;++shift)
      {
        LGDMatchStats inlineStats;
        const float scoreOnly=compareLGDDescriptors(current,history,nullptr,mode,cw,shift);
        const float withStats=compareLGDDescriptors(current,history,&inlineStats,mode,cw,shift);
        assert(std::fabs(scoreOnly-withStats)<1e-7f);
        LGDMatchStats afterStats;
        computeLGDMatchDiagnostics(current,history,scoreOnly,afterStats,cw,shift);
        assert(inlineStats.supportCells == afterStats.supportCells);
        assert(inlineStats.currentOnlyNonEmptyCells == afterStats.currentOnlyNonEmptyCells);
        assert(inlineStats.historyOnlyNonEmptyCells == afterStats.historyOnlyNonEmptyCells);
        assert(inlineStats.bothEmptyCells == afterStats.bothEmptyCells);
        assert(std::fabs(inlineStats.medianDifference-afterStats.medianDifference)<1e-7f);
        assert(std::fabs(inlineStats.totalDifference-afterStats.totalDifference)<1e-7f);
        if(!cw)
        {
          assert(afterStats.currentMeanVariance==0.0f);
          assert(afterStats.historyMaxVariance==0.0f);
        }
        else
        {
          assert(afterStats.currentMeanVariance==current.meanVariance);
          assert(afterStats.historyMaxVariance==history.maxVariance);
        }
        if(scoreOnly>best) { best=scoreOnly; bestShift=shift; }
      }
      assert(bestShift>=-3 && bestShift<=3);
    }
  }
  std::cout<<"Score-only shift search and one-pass best-shift diagnostics passed.\n";
  return 0;
}
