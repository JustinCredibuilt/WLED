#pragma once
#include <cstdint>

namespace HamptonBayPeer {
// Afero is optional for local control only if genuinely silent from startup.
// A valid physical length result is mandatory. Never treat an incomplete
// handshake or received traffic as an absent peer.
constexpr uint32_t quietMs=15000;
constexpr bool standalone(int count,uint32_t received,uint32_t elapsed) {
  return count>=1 && count<=60 && received==0 && elapsed>=quietMs;
}
constexpr bool ready(bool acknowledged,bool quietStandalone) {
  return acknowledged||quietStandalone;
}
static_assert(!standalone(-1,0,15000) && !standalone(0,0,15000));
static_assert(!standalone(20,0,14999) && standalone(20,0,15000));
static_assert(!standalone(20,1,60000) && !standalone(61,0,60000));
static_assert(!ready(false,false) && ready(true,false) && ready(false,true));
}
