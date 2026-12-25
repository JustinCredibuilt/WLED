#pragma once
#include <cstdint>
#include "output_policy.h"

// Secondary feed-forward frame model using stock GPIO5 deltas, not amperes.
// Scale under ten, interpolate the measured 10/20 budgets, and for counts
// above 20 hold estimated
// total ADC load at or below the measured 20-puck neutral-white total of
// 729mV, subtracting the upper predicted dark-idle baseline for that count.
// The factory length-dependent per-pixel budget is still applied first.
// These extrapolated budgets are deliberately provisional.
namespace HamptonBayFrameLoad {
constexpr unsigned cost(uint8_t cw,uint8_t ww,uint8_t r,uint8_t g,uint8_t b) {
  return 62U*cw+63U*ww+60U*r+62U*g+60U*b;
}
constexpr unsigned budget(unsigned count) {
  if(count>60 || !HamptonBayOutput::allowed(int(count))) return 0;
  if(count<=10) return 26800U*count;
  if(count<=20) return 268000U+27400U*(count-10);
  return unsigned(729-HamptonBayOutput::policy(int(count)).idleMax)*1000U;
}
constexpr uint8_t factor(unsigned load,unsigned count) {
  const unsigned maxLoad=budget(count);
  if(!maxLoad) return 0;
  return load<=maxLoad ? 255 : uint8_t(maxLoad*255U/load);
}
constexpr uint8_t scale(uint8_t value,uint8_t f) {
  return uint8_t(unsigned(value)*f/255U);
}
constexpr bool checkBudgets() {
  for(unsigned n=0;n<=61;++n) {
    if(!HamptonBayOutput::allowed(int(n))) { if(budget(n)!=0 || factor(1,n)!=0) return false; continue; }
    if(!budget(n) || factor(0,n)!=255 || factor(budget(n),n)!=255 ||
       factor(budget(n)+1000,n)>=255) return false;
    if(n>20 && budget(n)/1000+unsigned(HamptonBayOutput::policy(int(n)).idleMax)>729) return false;
  }
  return true;
}
static_assert(checkBudgets());
static_assert(factor(10*cost(0,0,255,0,0),10)==255);
static_assert(factor(20*cost(0,0,0,255,0),20)==255);
static_assert(factor(20*cost(255,189,0,0,0),20)>=245);
static_assert(factor(20*cost(0,0,255,0,255),20)<255);
static_assert(factor(cost(0,0,255,255,255),20)==255);
static_assert(factor(1,30)==255 && factor(0,0)==0);
static_assert(budget(1)==26800 && budget(15)==405000 && budget(30)==491000 && budget(40)==451000 && budget(50)==411000 && budget(60)==371000);
static_assert(scale(255,255)==255 && scale(0,255)==0);
}
