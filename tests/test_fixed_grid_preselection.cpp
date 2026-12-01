#include <vcf_lgd/descriptor_frame_selector.h>
#include <cmath>
#include <vector>
#include <iostream>
#include <cassert>
int main()
{
  vcf_lgd::DescriptorFrameSelector sel;
  sel.setFixedRate(1.0);
  std::vector<double> got;
  for(int i=0;i<500;++i)
  {
    double stamp=1000.0+i*0.1;
    sel.observe(stamp);
    if(sel.accept(stamp,sel.originStamp()+3.0)) got.push_back(stamp);
  }
  assert(got.size()==47);
  assert(std::fabs(got.front()-1003.0)<1e-6);
  assert(std::fabs(got.back()-1049.0)<1e-6);
  for(size_t i=1; i<got.size(); ++i) assert(std::fabs((got[i]-got[i-1])-1.0)<1e-6);
  std::cout<<"Fixed-grid preselection correct: 10 Hz input -> 1 Hz queries after gravity window.\n";
}
