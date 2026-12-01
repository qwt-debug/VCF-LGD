#include <vcf_lgd/lgd_descriptor.h>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
using namespace vcf_lgd;
static bool near(double a,double b,double eps=1e-6){return std::fabs(a-b)<eps;}
static LGDDescriptor make(float a,float b,float c) {
  LGDDescriptor d;
  d.rings=1;d.sectors=3;d.maxRange=30;
  d.verticalLayerMin=1;d.verticalLayerMax=1;
  d.nonEmptyCells=3;d.cells.resize(3);
  d.cells[0].count=3;d.cells[0].median=1;d.cells[0].variance=a;
  d.cells[1].count=3;d.cells[1].median=2;d.cells[1].variance=b;
  d.cells[2].count=3;d.cells[2].median=3;d.cells[2].variance=c;
  return d;
}
int main(){
  LGDDescriptor d=make(0,1,2);
  evaluateLGDConfidence(d,2.0f,0.15f);
  assert(near(d.referenceVariance,1.0));
  assert(near(d.cells[0].confidence,1+.15*(1-std::exp(-2.0))));
  assert(near(d.cells[1].confidence,1));
  assert(near(d.cells[2].confidence,std::exp(-2.0)));
  assert(d.cells[0].confidence<1.15 && d.cells[2].confidence<d.cells[1].confidence);
  LGDDescriptor d0=make(0,1,2);evaluateLGDConfidence(d0,0,0.15f);
  for(auto &cell:d0.cells)assert(near(cell.confidence,1));
  // eta changes ONLY the low-variance branch and is not globally canceled.
  LGDDescriptor etaLarge=make(0,1,2);evaluateLGDConfidence(etaLarge,2,0.5f);
  assert(near(etaLarge.referenceVariance,1)); // original raw variance
  assert(near(etaLarge.cells[0].confidence,1+0.5*(1-std::exp(-2.0))));
  assert(near(etaLarge.cells[1].confidence,1));
  assert(near(etaLarge.cells[2].confidence,d.cells[2].confidence));
  LGDDescriptor etaZero=make(0,1,2);evaluateLGDConfidence(etaZero,2,0);
  assert(near(etaZero.cells[0].confidence,1));
  assert(etaZero.cells[2].confidence<1);
  LGDDescriptor h=make(5,4,3);
  evaluateLGDConfidence(h,2,0.15f);
  // One side high confidence -> max pairing, not minimum.
  h.cells[0].median=5;
  h.cells[1].median=4;
  h.cells[2].median=3;
  LGDMatchStats s; float sim=compareLGDDescriptors(d,h,&s, LGDConfidencePairMode::kMax);
  // Changing eta changes relative cell weights, and therefore may change
  // weighted cosine similarity even at identical C and reference variance.
  LGDMatchStats s_eta;
  const float sim_eta=compareLGDDescriptors(etaLarge,h,&s_eta, LGDConfidencePairMode::kMax);
  assert(!near(sim,sim_eta,1e-5));
  double dot=0,na=0,nb=0;
  for(int i=0;i<3;++i){
    double w=std::max(d.cells[i].confidence,h.cells[i].confidence);
    dot+=w*d.cells[i].median*h.cells[i].median;
    na+=w*d.cells[i].median*d.cells[i].median;
    nb+=w*h.cells[i].median*h.cells[i].median;
  }
  assert(near(sim,dot/std::sqrt(na*nb)));
  // The alternative minimum pairing uses the SAME saved per-frame confidences.
  LGDMatchStats s_min;
  const float sim_min = compareLGDDescriptors(d,h,&s_min, LGDConfidencePairMode::kMin);
  double dotMin=0,naMin=0,nbMin=0;
  for(int i=0;i<3;++i){
    double w=std::min(d.cells[i].confidence,h.cells[i].confidence);
    dotMin+=w*d.cells[i].median*h.cells[i].median;
    naMin+=w*d.cells[i].median*d.cells[i].median;
    nbMin+=w*h.cells[i].median*h.cells[i].median;
  }
  assert(near(sim_min,dotMin/std::sqrt(naMin*nbMin)));
  assert(!near(sim_min,sim,1e-5));
  assert(s_min.supportCells==s.supportCells);
  // Max and min are identical when C=0 (all occupied-cell weights are 1).
  LGDDescriptor h0=h;
  evaluateLGDConfidence(h0,0.0f,0.15f);
  assert(near(compareLGDDescriptors(d0,h0,nullptr,LGDConfidencePairMode::kMax),
              compareLGDDescriptors(d0,h0,nullptr,LGDConfidencePairMode::kMin)));
  assert(near(s.currentReferenceVariance,d.referenceVariance));
  LGDMatchStats s0;
  float sim0=compareLGDDescriptors(d0,h,&s0, LGDConfidencePairMode::kMax);
  assert(!near(sim,sim0,1e-4)); // actual ranking scores respond to confidence
  // Non-matching cells are ignored (mode=1) rather than penalized.
  LGDDescriptor partiallyEmpty=h;
  partiallyEmpty.cells[2].count=0;
  LGDMatchStats partialStats;
  (void)compareLGDDescriptors(d,partiallyEmpty,&partialStats, LGDConfidencePairMode::kMax);
  assert(partialStats.supportCells==2);
  assert(partialStats.currentOnlyNonEmptyCells==1);
  assert(partialStats.historyOnlyNonEmptyCells==0);
  assert(near(s.historyReferenceVariance,h.referenceVariance));
  // No artificial lower floor; a very large C may underflow on high-v cells.
  LGDDescriptor largeC=make(0,1,2);evaluateLGDConfidence(largeC,10000,0.15f);
  assert(largeC.cells[2].confidence == 0.0f);
  assert(largeC.cells[0].confidence > 1.0f);
  // True w/o CW must bypass the entire variance/confidence subsystem:
  //  * no variance construction, even for a yaw-perturbed descriptor;
  //  * no confidence evaluation;
  //  * no confidence/variance access or variance diagnostics during matching.
  std::vector<LGDPoint3D> points;
  points.emplace_back(1.0f, 0.0f, 0.2f);
  points.emplace_back(2.0f, 0.0f, 0.2f);
  points.emplace_back(3.0f, 0.0f, 0.2f);
  points.emplace_back(0.0f, 2.0f, 0.1f);
  const Eigen::Matrix3f identity = Eigen::Matrix3f::Identity();
  LGDDescriptor standard = buildLGDDescriptor(points,identity,0.0f,8,12,30.0f,1,8,true);
  LGDDescriptor withoutCW = buildLGDDescriptor(points,identity,0.0f,8,12,30.0f,1,8,false);
  assert(standard.nonEmptyCells == withoutCW.nonEmptyCells);
  assert(standard.nonEmptyCells >= 1);
  bool hasPositiveVariance = false;
  for(size_t i=0; i<standard.cells.size(); ++i) {
    assert(near(standard.cells[i].median, withoutCW.cells[i].median));
    assert(withoutCW.cells[i].variance == 0.0f);
    assert(withoutCW.cells[i].confidence == 0.0f); // evaluate() never called
    if(standard.cells[i].variance>0.0f) hasPositiveVariance=true;
  }
  assert(hasPositiveVariance);
  LGDDescriptor withoutCWShift = buildLGDDescriptor(points,identity,0.15f,8,12,30.0f,1,8,false);
  for(const auto & cell:withoutCWShift.cells) {
    assert(cell.variance==0.0f);
    assert(cell.confidence==0.0f);
  }
  // Against the old C=0 baseline the unweighted score must be identical.
  LGDDescriptor oldZeroC = standard;
  evaluateLGDConfidence(oldZeroC,0.0f,0.15f);
  LGDMatchStats statsNew;
  const float scoreNew = compareLGDDescriptors(withoutCW,withoutCWShift,&statsNew,
                                                LGDConfidencePairMode::kMin,false);
  LGDDescriptor shiftedWeighted = buildLGDDescriptor(points,identity,0.15f,8,12,30.0f,1,8,true);
  evaluateLGDConfidence(shiftedWeighted,0.0f,0.15f);
  const float scoreOld = compareLGDDescriptors(oldZeroC,shiftedWeighted,nullptr,
                                                LGDConfidencePairMode::kMin,true);
  assert(near(scoreNew,scoreOld));
  assert(statsNew.currentMeanVariance==0.0f);
  assert(statsNew.historyMeanVariance==0.0f);
  assert(statsNew.currentMaxVariance==0.0f);
  assert(statsNew.historyMaxVariance==0.0f);
  assert(statsNew.currentReferenceVariance==0.0f);
  assert(statsNew.historyReferenceVariance==0.0f);
  // Poison every CW-specific field. The disabled path must not even read it.
  for(auto & cell:withoutCW.cells) {
    cell.variance = std::numeric_limits<float>::quiet_NaN();
    cell.confidence = std::numeric_limits<float>::quiet_NaN();
  }
  for(auto & cell:withoutCWShift.cells) {
    cell.variance = std::numeric_limits<float>::quiet_NaN();
    cell.confidence = std::numeric_limits<float>::quiet_NaN();
  }
  withoutCW.referenceVariance = std::numeric_limits<float>::quiet_NaN();
  withoutCWShift.referenceVariance = std::numeric_limits<float>::quiet_NaN();
  LGDMatchStats poisonedStats;
  const float scorePoisoned = compareLGDDescriptors(withoutCW,withoutCWShift,&poisonedStats,
                                                     LGDConfidencePairMode::kMin,false);
  assert(std::isfinite(scorePoisoned));
  assert(near(scoreNew,scorePoisoned));
  assert(poisonedStats.currentMeanVariance==0.0f && poisonedStats.historyMeanVariance==0.0f);
  assert(poisonedStats.currentReferenceVariance==0.0f && poisonedStats.historyReferenceVariance==0.0f);

  // All-zero variance remains well defined.
  LGDDescriptor flat=make(0,0,0);evaluateLGDConfidence(flat,1000,0.15f);
  for(auto &cell:flat.cells)assert(near(cell.confidence,1.0));
  // Entirely empty match must be rejected, never produce NaN.
  LGDDescriptor empty=make(0,0,0);
  for(auto &cell:empty.cells)cell.count=0;
  evaluateLGDConfidence(empty,1,0.15f);
  assert(compareLGDDescriptors(flat,empty)==0.0f);
  std::cout << "All confidence tests passed" << std::endl;
  return 0;
}
