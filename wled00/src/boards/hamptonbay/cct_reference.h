#pragma once
#include <cstdint>

// Recovered factory calibration knots, CW, WW. The relative PWM conversion
// is an approximation of the profile-0x8C quadratic correction. WLED's input
// white intensity is already brightness/gamma scaled, so apply that only once.
namespace HamptonBayCct {
struct Pair { uint8_t cw,ww; };
struct Knot { uint16_t kelvin; uint8_t cw,ww; };
constexpr Knot knots[] = {
  {2200,0,255}, {2500,117,255}, {2700,155,255}, {2900,175,255},
  {3300,228,255}, {3700,255,239}, {4100,255,213}, {4500,255,164},
  {4900,255,150}, {5300,255,115}, {5700,255,84}, {6100,255,77},
  {6400,255,42}, {6500,255,0}
};
constexpr uint8_t interp(unsigned a,unsigned b,unsigned pos,unsigned span) {
  return uint8_t((a*(span-pos)+b*pos+span/2)/span);
}
constexpr Pair calibrated(unsigned kelvin) {
  if(kelvin<=knots[0].kelvin) return {knots[0].cw,knots[0].ww};
  for(unsigned i=1;i<sizeof(knots)/sizeof(knots[0]);++i) {
    if(kelvin<=knots[i].kelvin) {
      const auto a=knots[i-1], b=knots[i];
      return {interp(a.cw,b.cw,kelvin-a.kelvin,b.kelvin-a.kelvin),
              interp(a.ww,b.ww,kelvin-a.kelvin,b.kelvin-a.kelvin)};
    }
  }
  return {255,0};
}
constexpr uint8_t quadratic(uint8_t v) {return uint8_t((unsigned(v)*v+127)/255);}
constexpr Pair scale(unsigned kelvin,uint8_t intensity) {
  const auto k=calibrated(kelvin);
  return {uint8_t(unsigned(quadratic(k.cw))*intensity/255),
          uint8_t(unsigned(quadratic(k.ww))*intensity/255)};
}
constexpr unsigned kelvinFromWled(int16_t cct) {
  return cct<0 ? 0U : cct>=1900 ? unsigned(cct) : 1900U+32U*unsigned(cct);
}
static_assert(calibrated(2200).cw==0 && calibrated(2200).ww==255);
static_assert(calibrated(6500).cw==255 && calibrated(6500).ww==0);
static_assert(calibrated(4100).cw==255 && calibrated(4100).ww==213);
static_assert(scale(4000,255).cw==255 && scale(4000,255).ww>=180 && scale(4000,255).ww<=200);
static_assert(scale(4000,0).cw==0 && scale(4000,0).ww==0);
static_assert(kelvinFromWled(65)==3980);
}
