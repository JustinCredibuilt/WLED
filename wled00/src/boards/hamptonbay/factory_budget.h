#pragma once
#include <cstdint>

// Recovered profile 0x8C length lookup. Units are factory renderer units,
// not milliamps. Lower-bound lookup selects 30 or 60, no interpolation.
// This is a feed-forward approximation at WLED's *already gamma-corrected*
// output stage. Relative PWM ratios stand in for squared pre-gamma ratios;
// do not apply the factory quadratic a second time.
namespace HamptonBayFactoryBudget {
struct Channels { uint8_t cw,ww,r,b,g; };
constexpr unsigned budget(unsigned count) {
  return count==0 || count>60 ? 0 : count<=30 ? 34800 : 29100;
}
constexpr unsigned perPixel(unsigned count) {
  return count ? budget(count)/count : 0;
}
constexpr unsigned max2(unsigned a,unsigned b) { return a>b?a:b; }
constexpr unsigned maxChannel(Channels p) {
  return max2(max2(p.cw,p.ww),max2(p.r,max2(p.b,p.g)));
}
constexpr unsigned sum(Channels p) {return unsigned(p.cw)+p.ww+p.r+p.b+p.g;}
// Upward rounded weights and channel cost: slightly conservative with respect
// to the recovered floating weights. Reserved channel is always zero.
constexpr unsigned costChannel(unsigned v,unsigned m,unsigned weight) {
  return m ? (v*255U*weight+ m*10000U-1)/(m*10000U) : 0;
}
constexpr unsigned cost(Channels p) {
  const auto m=maxChannel(p);
  return costChannel(p.cw,m,27389)+costChannel(p.ww,m,27106)+
         costChannel(p.r,m,26259)+costChannel(p.b,m,26824)+costChannel(p.g,m,26824);
}
constexpr Channels scale(Channels p,unsigned numerator,unsigned denominator) {
  if (!denominator || numerator>=denominator) return p;
  return {uint8_t(unsigned(p.cw)*numerator/denominator),
          uint8_t(unsigned(p.ww)*numerator/denominator),
          uint8_t(unsigned(p.r)*numerator/denominator),
          uint8_t(unsigned(p.b)*numerator/denominator),
          uint8_t(unsigned(p.g)*numerator/denominator)};
}
constexpr Channels limit(Channels p,unsigned count) {
  const unsigned b=perPixel(count), c=cost(p);
  return b ? scale(p,b,c) : Channels{};
}
constexpr Channels guard(Channels p,unsigned cap) {return scale(p,cap,sum(p));}
static_assert(perPixel(10)==3480 && perPixel(20)==1740 && perPixel(30)==1160);
static_assert(perPixel(40)==727 && perPixel(50)==582 && perPixel(60)==485);
static_assert(budget(0)==0 && budget(61)==0);
static_assert(limit({0,0,255,0,0},10).r==255);
static_assert(limit({0,0,255,255,255},20).r==217);
static_assert(limit({0,0,255,255,255},30).r==145);
static_assert(limit({0,0,255,255,255},60).r==60);
static_assert(sum(limit({255,189,0,0,0},10))==444);
static_assert(sum(limit({255,189,0,0,0},60))<=177);
static_assert(sum(guard({255,189,0,0,0},224))<=224);
static_assert(sum(limit({255,255,255,255,255},0))==0);
}
