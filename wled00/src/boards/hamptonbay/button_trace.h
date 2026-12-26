#pragma once
#include <array>
#include <cstdint>

// Passive copy of the Afero receive stream. Does not acknowledge, alter,
// or dispatch commands. No input configuration or actuator access.
namespace HamptonBayButtonTrace {
struct Report {
  uint8_t flag=0,type=0;
  uint16_t length=0;
  std::array<uint8_t,7> first{};
  bool valid=false;
};
class Observer {
  uint16_t pos=0;
  uint8_t checksum=0;
  Report pending{};
public:
  constexpr void reset() {pos=0;checksum=0;pending={};}
  constexpr Report feed(uint8_t b) {
    if(pos==0) {
      if(b==0xaf) {pos=1;checksum=b;}
      return {};
    }
    if(pos>=5 && pos==5+pending.length) {
      Report r=pending;
      r.valid=checksum==b;
      reset();
      return r;
    }
    checksum^=b;
    if(pos==1) pending.flag=b;
    else if(pos==2) pending.type=b;
    else if(pos==3) pending.length=b;
    else if(pos==4) {
      pending.length|=uint16_t(b)<<8;
      if(pending.length>420) {reset();return {};}
    } else if(pos<12) pending.first[pos-5]=b;
    ++pos;
    return {};
  }
};
constexpr bool test() {
  Observer o;
  constexpr uint8_t on[]={0xaf,1,2,1,0,1,0xac};
  for(unsigned i=0;i<6;++i) if(o.feed(on[i]).valid) return false;
  auto r=o.feed(on[6]);
  if(!r.valid || r.flag!=1 || r.type!=2 || r.length!=1 || r.first[0]!=1) return false;
  for(unsigned i=0;i<6;++i) if(o.feed(on[i]).valid) return false;
  if(o.feed(0).valid) return false;
  uint8_t x=0;
  for(uint8_t b:std::array<uint8_t,5>{0xaf,1,7,7,0}) {x^=b;if(o.feed(b).valid)return false;}
  for(uint8_t b:std::array<uint8_t,7>{0,0,128,255,0,0,0}) {x^=b;if(o.feed(b).valid)return false;}
  r=o.feed(x);
  if(!r.valid || r.type!=7 || r.length!=7 || r.first[2]!=128 || r.first[3]!=255) return false;
  return true;
}
static_assert(test());
}
