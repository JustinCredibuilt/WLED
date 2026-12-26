#pragma once
#include <cstdint>
#include <initializer_list>

namespace HamptonBayPeer {
// Afero startup exchanges are best effort. After a valid physical probe and
// successful ADC release, WLED owns local rendering for the rest of this boot.
// Neither a missing acknowledgment nor later peer traffic invalidates that
// physical result. Invalid counts and failed ADC release still fail closed.
constexpr uint32_t handshakeMs=15000;
enum class Mode : uint8_t { Waiting, Acknowledged, SilentFallback, IncompleteFallback };

constexpr Mode step(Mode prior,int count,bool adcReleased,bool acknowledged,
                    uint32_t received,uint32_t elapsed) {
  if(count<1 || count>60 || !adcReleased) return Mode::Waiting;
  if(prior!=Mode::Waiting) return prior;
  if(acknowledged) return Mode::Acknowledged;
  if(elapsed<handshakeMs) return Mode::Waiting;
  return received==0?Mode::SilentFallback:Mode::IncompleteFallback;
}
constexpr bool ready(Mode mode) { return mode!=Mode::Waiting; }
constexpr bool standalone(Mode mode) {
  return mode==Mode::SilentFallback || mode==Mode::IncompleteFallback;
}
constexpr const char* name(Mode mode) {
  switch(mode) {
    case Mode::Acknowledged: return "acknowledged";
    case Mode::SilentFallback: return "silent-fallback";
    case Mode::IncompleteFallback: return "incomplete-fallback";
    default: return "waiting";
  }
}
constexpr bool selfTest() {
  // Every supported count, all peer outcomes, and both timeout boundaries.
  for(int n=-2;n<=61;++n) {
    const bool valid=n>=1 && n<=60;
    for(bool adc: {false,true}) {
      const bool physical=valid && adc;
      for(bool ack: {false,true}) {
        for(uint32_t rx: {0U,1U,1313U}) {
          for(uint32_t elapsed: {0U,14999U,15000U,60000U}) {
            const Mode expected=!physical?Mode::Waiting:ack?Mode::Acknowledged:
              elapsed<handshakeMs?Mode::Waiting:
              rx==0?Mode::SilentFallback:Mode::IncompleteFallback;
            if(step(Mode::Waiting,n,adc,ack,rx,elapsed)!=expected) return false;
          }
        }
      }
    }
  }
  // Late traffic, duplicate maps and ACKs do not revoke established ownership.
  for(Mode prior: {Mode::Acknowledged,Mode::SilentFallback,Mode::IncompleteFallback}) {
    for(bool ack: {false,true}) {
      if(step(prior,50,true,ack,1313,60000)!=prior) return false;
      if(step(prior,0,true,ack,1313,60000)!=Mode::Waiting) return false;
      if(step(prior,50,false,ack,1313,60000)!=Mode::Waiting) return false;
    }
  }
  return !ready(Mode::Waiting) && ready(Mode::Acknowledged) &&
         !standalone(Mode::Acknowledged) && standalone(Mode::SilentFallback) &&
         standalone(Mode::IncompleteFallback);
}
static_assert(selfTest(),"Hampton Bay local/peer readiness policy");
}
