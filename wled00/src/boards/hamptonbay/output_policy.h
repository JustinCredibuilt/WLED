#pragma once
#include <cstdint>

namespace HamptonBayOutput {
// ADC millivolts (NOT milliamps). Keep the measured 10/20-puck envelopes.
// Interpolate between measured 10/20 anchors; scale below ten. Above 20,
// extrapolate only dark-idle baseline with widening tolerance. Do NOT extrapolate the
// maximum total sensor reading: cap it at the tested 20-puck thresholds.
// Larger lengths still require physical calibration and endurance testing.
struct Policy { int idleMin,idleMax,hardDelta,hardAbsolute,instantDelta,instantAbsolute; };
constexpr bool allowed(int count) { return count>=1 && count<=60; }
constexpr Policy policy(int count) {
  if(!allowed(count)) return {};
  if(count<10) {
    // 0-puck idle near 110mV; keep the 10-puck per-puck load envelope.
    const int delta=301*count/10;
    return {100+4*count,120+4*count,delta,120+33*count,delta,120+33*count};
  }
  if(count<=20) {
    const int d=count-10;
    return {140+38*d/10,160+(38*d+9)/10,301+268*d/10,
            450+306*d/10,301+301*d/10,450+339*d/10};
  }
  const int extra=count-20;
  return {178+36*extra/10,198+(40*extra+9)/10,569,756,602,789};
}
constexpr bool baseline(int count,int idle) {
  const auto p=policy(count); return allowed(count)&&idle>=p.idleMin&&idle<=p.idleMax;
}
constexpr int hard(int count,int idle) {
  const auto p=policy(count); const int relative=idle+p.hardDelta;
  return relative<p.hardAbsolute ? relative:p.hardAbsolute;
}
constexpr int instant(int count,int idle) {
  const auto p=policy(count); const int relative=idle+p.instantDelta;
  return relative<p.instantAbsolute ? relative:p.instantAbsolute;
}
// The length probe sends all-black frames and lights at most one red channel.
// 358mV predicted worst-case 60-puck idle + 46mV largest observed one-puck
// response, rounded up. Below even the 10-puck normal runtime ceiling.
constexpr int probeCeilingMv=410;
constexpr bool railOffBaseline(int mv) { return mv>=90 && mv<=125; }
// Second, factory-confirmed ADC family: 1-2mV unpowered, 50-51mV dark
// with 20 pucks; red 354, WW 371, CW 366, neutral 583 (peak 616).
// Treat this as a distinct measured profile rather than adding 110mV.
// The existing high-bias profile and its envelopes remain unchanged.
enum class AdcProfile : uint8_t { Unknown, HighBias, LowBias };
constexpr AdcProfile adcProfile(int off) {
  return railOffBaseline(off) ? AdcProfile::HighBias :
         off>=0 && off<=5 ? AdcProfile::LowBias : AdcProfile::Unknown;
}
constexpr int probeCeiling(AdcProfile p) {
  return p==AdcProfile::LowBias ? 200 : probeCeilingMv;
}
// Factory length detector waits 500ms before establishing dark baseline
// (0x42017998..0x420179a6). During that bounded, all-black phase, use
// a gross-fault ceiling from the existing independently observed stock
// normal-load envelope, not the settled one-puck probe ceiling.
// Never extend the charging allowance into indexed pixel tests.
constexpr uint32_t railChargeMs=500;
constexpr int railChargeCeiling(AdcProfile p) {
  return p==AdcProfile::LowBias ? 625 : 450;
}
constexpr int startupCeiling(AdcProfile p,bool charging,uint32_t elapsed) {
  return charging && elapsed<railChargeMs ? railChargeCeiling(p):probeCeiling(p);
}
static_assert(startupCeiling(AdcProfile::LowBias,true,499)==625 &&
              startupCeiling(AdcProfile::LowBias,true,500)==200 &&
              startupCeiling(AdcProfile::LowBias,false,0)==200);
static_assert(startupCeiling(AdcProfile::HighBias,true,499)==450 &&
              startupCeiling(AdcProfile::HighBias,true,500)==410);
constexpr bool profileBaseline(AdcProfile p,int count,int idle) {
  if(p==AdcProfile::HighBias) return baseline(count,idle);
  // Supervised candidate: normal load validated only for 20 low-bias pucks.
  // Other lengths can still be probed but cannot energize normal output.
  return p==AdcProfile::LowBias && count==20 && idle>=40 && idle<=65;
}
constexpr int profileHard(AdcProfile p,int count,int idle) {
  return p==AdcProfile::HighBias ? hard(count,idle) :
         p==AdcProfile::LowBias && count==20 ? (idle+550<600 ? idle+550:600) : 0;
}
constexpr int profileInstant(AdcProfile p,int count,int idle) {
  return p==AdcProfile::HighBias ? instant(count,idle) :
         p==AdcProfile::LowBias && count==20 ? (idle+575<625 ? idle+575:625) : 0;
}
static_assert(adcProfile(2)==AdcProfile::LowBias && adcProfile(110)==AdcProfile::HighBias);
static_assert(adcProfile(-1)==AdcProfile::Unknown && adcProfile(6)==AdcProfile::Unknown && adcProfile(89)==AdcProfile::Unknown);
static_assert(profileBaseline(AdcProfile::LowBias,20,50) && !profileBaseline(AdcProfile::LowBias,20,2));
static_assert(!profileBaseline(AdcProfile::LowBias,10,25) && !profileBaseline(AdcProfile::LowBias,60,150));
static_assert(profileHard(AdcProfile::LowBias,20,50)==600 && profileInstant(AdcProfile::LowBias,20,50)==625);
static_assert(profileHard(AdcProfile::HighBias,20,187)==756 && profileInstant(AdcProfile::HighBias,20,187)==789);
// Independent ADC-liveness timeout, not a limit on operation duration.
constexpr uint32_t adcStaleMs=250;
constexpr bool adcStale(uint32_t now,uint32_t last) { return uint32_t(now-last)>adcStaleMs; }

// 16-sample moving average, seeded at the confirmed powered-dark baseline.
struct Window {
  static constexpr unsigned length=16;
  unsigned samples[length]{};
  unsigned head=0,sum=0;
  constexpr explicit Window(unsigned idle) {
    for(unsigned i=0;i<length;++i) samples[i]=idle;
    sum=idle*length;
  }
  constexpr bool push(unsigned mv,unsigned ceiling) {
    sum+=mv; sum-=samples[head]; samples[head]=mv; head=(head+1)%length;
    return sum>ceiling*length;
  }
  constexpr unsigned average() const {return sum/length;}
};
constexpr bool rejectsSustained20() {
  Window w(729);
  if(w.push(758,756)) return false;
  for(unsigned i=0;i<15;++i) if(w.push(729,756)) return false;
  bool trip=false;
  for(unsigned i=0;i<16;++i) trip=w.push(760,756)||trip;
  return trip;
}
constexpr uint16_t fullRawSum=5*255;
constexpr uint16_t startupRamp(uint16_t cap) {
  return cap+12<fullRawSum ? uint16_t(cap+12):fullRawSum;
}
constexpr bool allLengths() {
  for(int n=-1;n<=61;++n) {
    if(allowed(n)!=(n>=1&&n<=60)) return false;
    if(!allowed(n)) continue;
    const auto p=policy(n);
    if(p.idleMax>=probeCeilingMv || !baseline(n,p.idleMin) ||
       !baseline(n,p.idleMax) || baseline(n,p.idleMin-1) ||
       baseline(n,p.idleMax+1) || hard(n,p.idleMax)>756 ||
       instant(n,p.idleMax)>789 || hard(n,p.idleMin)<=p.idleMin) return false;
  }
  return true;
}
static_assert(allLengths());
static_assert(rejectsSustained20());
static_assert(instant(10,149)==450 && instant(20,187)==789);
static_assert(baseline(10,149)&&baseline(20,187)&&!baseline(10,187));
static_assert(hard(10,149)==450&&hard(20,187)==756);
static_assert(policy(60).idleMax==358 && policy(60).idleMax+46<probeCeilingMv);
static_assert(!adcStale(180000,179999) && adcStale(180000,179749));
static_assert(!adcStale(0x20U,0xfffffff0U) && adcStale(0x100U,0xfffffff0U));
static_assert(startupRamp(12)==24 && startupRamp(1270)==1275 && startupRamp(1275)==1275);
}
