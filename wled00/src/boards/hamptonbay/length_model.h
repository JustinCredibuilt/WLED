#pragma once
#include <array>
#include <cstdint>

// Analysis-only model for the Hampton Bay factory length detector.
// No GPIO, rail control, LED output, current protection or WLED config changes.
// A hardware adapter must independently enforce power, timing, ADC health
// and all-off on any failure before using this model.
namespace HamptonBayLength {
constexpr unsigned maxPucks = 60;
constexpr unsigned sampleStride = 10; // spaced consistency probes, not an allowed-length rule
constexpr int factoryDeltaMv = 6;
constexpr int uncertaintyMv = 2;  // conservative bench policy, not factory data
enum class Probe : uint8_t { Missing, Present, Invalid };
struct Samples {
  std::array<int,5> mv{};
  bool valid = false; // ADC adapter must flag invalid/saturated samples
};

constexpr int stableMean(const Samples& s) {
  if (!s.valid) return -1;
  int low=s.mv[0], high=low, sum=0;
  for (int v:s.mv) {
    if (v<0 || v>3300) return -1; // input sanity, not a safety current limit
    if (v<low) low=v;
    if (v>high) high=v;
    sum+=v;
  }
  return high-low<=5 ? sum/5 : -1;
}

// Each probe must compare settled all-off and one-puck test windows.
// A positive delta above factory threshold indicates response; borderline,
// unstable, invalid or substantial negative changes are not accepted.
constexpr Probe compare(const Samples& idle,const Samples& test) {
  const int a=stableMean(idle), b=stableMean(test);
  if (a<0 || b<0) return Probe::Invalid;
  const int delta=b-a;
  if (delta < -uncertaintyMv) return Probe::Invalid;
  if (delta < factoryDeltaMv-uncertaintyMv) return Probe::Missing;
  if (delta > factoryDeltaMv+uncertaintyMv) return Probe::Present;
  return Probe::Invalid;
}

// The powered idle ADC baseline must agree with the detected count.
// Bench evidence: 0 pucks ~0 mV rise; 20 pucks ~77 mV rise.
// No count is inferred from idle voltage alone; unknown models fail closed.
constexpr bool railConsistent(int offMv,int idleMv,unsigned count) {
  if (offMv<0 || idleMv<0 || count>maxPucks) return false;
  const int delta=idleMv-offMv;
  if (count==0) return delta>=-4 && delta<=4;
  // A single puck's dark current is smaller than the detection threshold.
  // Its positive individual-puck probe must establish presence; dark idle
  // merely checks consistency with the expected small load.
  if (count<10) return delta>=-2 && delta<=int(4*count+10);
  return delta>factoryDeltaMv+uncertaintyMv;
}

struct Result {
  bool valid = false;
  unsigned count = 0;
};

// ProbeFn takes a zero-based pixel index and returns a measured classification.
// Binary search assumes a contiguous daisy chain. Confirm spaced
// checkpoints, first puck, and the boundary twice; reject inconsistencies.
// The supplied factory splicers permit counts other than multiples of ten.
// Rejected detection must never silently become a hardcoded pixel count.
template<typename ProbeFn>
constexpr Result detect(ProbeFn probe) {
  unsigned lo=0,hi=maxPucks;
  while (lo<hi) {
    const unsigned mid=lo+(hi-lo)/2;
    const Probe p=probe(mid);
    if (p==Probe::Invalid) return {};
    if (p==Probe::Present) lo=mid+1;
    else hi=mid;
  }
  if (probe(0)!=(lo ? Probe::Present : Probe::Missing)) return {};
  for (unsigned i=sampleStride-1;i<maxPucks;i+=sampleStride) {
    if (probe(i)!=(i<lo ? Probe::Present : Probe::Missing)) return {};
  }
  for (unsigned attempt=0;attempt<2;++attempt) {
    if (lo>0 && probe(lo-1)!=Probe::Present) return {};
    if (lo<maxPucks && probe(lo)!=Probe::Missing) return {};
  }
  return {true,lo};
}
}
