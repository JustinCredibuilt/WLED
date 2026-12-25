#pragma once
#include <cstdint>

// Blend white and chromatic RGB rather than adding full-intensity emitters.
// Inputs are WLED's already brightness/gamma-scaled PWM values. Extract the
// common RGB component into the physical white emitters and merge it with
// explicit W without counting the same neutral component twice. If RGB and
// W both request light, proportionally normalize the two families to the
// brightest requested component, preserving the hue of the RGB residual.
// This is color composition, not an estimate of electrical current: the
// separate factory length budget and measured emergency cutoff still apply.
namespace HamptonBayColorMix {
struct Mix { uint8_t r,g,b,w; };
constexpr unsigned max2(unsigned a,unsigned b) {return a>b?a:b;}
constexpr unsigned min2(unsigned a,unsigned b) {return a<b?a:b;}
constexpr unsigned rgbMax(Mix p) {return max2(p.r,max2(p.g,p.b));}
constexpr unsigned rgbMin(Mix p) {return min2(p.r,min2(p.g,p.b));}
constexpr uint8_t proportion(unsigned v,unsigned numerator,unsigned denominator) {
  return uint8_t(denominator ? v*numerator/denominator : 0);
}
constexpr Mix compose(Mix p) {
  const unsigned high=rgbMax(p), common=rgbMin(p);
  const unsigned white=max2(p.w,common);
  const unsigned level=max2(high,p.w);
  const unsigned residual=high-common;
  const unsigned total=residual+white;
  if (total<=level) return {uint8_t(p.r-common),uint8_t(p.g-common),
                            uint8_t(p.b-common),uint8_t(white)};
  return {proportion(p.r-common,level,total),
          proportion(p.g-common,level,total),
          proportion(p.b-common,level,total),
          proportion(white,level,total)};
}
static_assert(compose({0,0,0,255}).w==255);
static_assert(compose({255,255,255,0}).w==255 && rgbMax(compose({255,255,255,0}))==0);
static_assert(compose({128,128,128,128}).w==128);
static_assert(compose({255,0,0,0}).r==255 && compose({255,0,0,0}).w==0);
static_assert(compose({255,255,0,0}).r==255 && compose({255,255,0,0}).g==255);
static_assert(compose({255,0,0,255}).r==127 && compose({255,0,0,255}).w==127);
static_assert(compose({255,224,160,255}).r==69 && compose({255,224,160,255}).w==185);
static_assert(compose({0,0,0,0}).w==0 && rgbMax(compose({0,0,0,0}))==0);
}
