#pragma once
#include <array>
#include <cstdint>

// Experimental factory UART1 startup protocol, observed on an SQHDK03-15PSL.
// This is not a replacement for factory length sensing or overcurrent protection.
namespace HamptonBay {
enum class Message : uint8_t { None, Map, PowerOff, PowerOn, LengthAck, Ignored, Invalid };

class Parser {
  uint16_t pos = 0, len = 0;
  uint8_t flag = 0, type = 0, checksum = 0, first = 0;
public:
  constexpr void reset() { pos = len = 0; flag = type = checksum = first = 0; }
  constexpr bool partial() const { return pos != 0; }
  constexpr Message feed(uint8_t value) {
    if (pos == 0) {
      if (value != 0xAF) return Message::None;
      checksum = value;
      pos = 1;
      return Message::None;
    }
    if (pos >= 5 && pos == uint16_t(5 + len)) {
      Message result = Message::Invalid;
      if (checksum == value) {
        result = Message::Ignored;
        // Captures showed maps of 140 and 420 bytes, seven bytes per puck.
        // Accept a complete record for each puck, including shortened strings.
        if (flag == 1 && type == 7 && len >= 7 && len <= 420 && len % 7 == 0)
          result = Message::Map;
        if (flag == 2 && type == 3 && len == 0) result = Message::LengthAck;
        if (flag == 1 && type == 2 && len == 1) {
          if (first == 0) result = Message::PowerOff;
          else if (first == 1) result = Message::PowerOn;
        }
      }
      reset();
      return result;
    }
    checksum ^= value;
    switch (pos) {
      case 1: flag = value; break;
      case 2: type = value; break;
      case 3: len = value; break;
      case 4:
        len |= uint16_t(value) << 8;
        if (len > 420) { reset(); return Message::Invalid; }
        break;
      case 5: first = value; break;
      default: break;
    }
    ++pos;
    return Message::None;
  }
};

struct StartupState {
  bool mapSeen=false, lengthAcked=false;
  uint8_t lengthAttempts=0;
  uint32_t lastLengthSent=0;
  constexpr void onMap() {
    if (!mapSeen || lengthAcked) {
      lengthAttempts=0;
      lengthAcked=false;
    }
    mapSeen=true;
  }
  constexpr bool shouldSendLength(int measured, uint32_t now) const {
    return mapSeen && !lengthAcked && measured>=0 && measured<=60 &&
      lengthAttempts<3 &&
      (lengthAttempts==0 || uint32_t(now-lastLengthSent)>=500);
  }
  constexpr void onLengthSent(uint32_t now) {
    ++lengthAttempts;
    lastLengthSent=now;
  }
  constexpr void onLengthAck() {
    if (mapSeen && lengthAttempts) lengthAcked=true;
  }
  // A logical off is supported by this probe-only firmware. No later
  // power-on request is acknowledged as successful without actual output.
  constexpr bool acceptPowerOff() const { return mapSeen; }
};

struct Frame {
  std::array<uint8_t,126> data{};
  uint16_t size = 0;
};

constexpr Frame frame(uint8_t flag, uint8_t type, uint8_t count = 0) {
  Frame f{};
  if (count > 60 || (count != 0 && (flag != 1 || type != 3))) return f;
  f.data[0] = 0xAF;
  f.data[1] = flag;
  f.data[2] = type;
  f.data[3] = count * 2;
  f.data[4] = 0;
  for (uint16_t i = 0; i < count; ++i) {
    f.data[5 + i*2] = uint8_t(i);
    f.data[6 + i*2] = 0;
  }
  f.size = 6 + count*2;
  uint8_t sum = 0;
  for (uint16_t i = 0; i < f.size - 1; ++i) sum ^= f.data[i];
  f.data[f.size - 1] = sum;
  return f;
}

constexpr bool selfTest() {
  const auto ackMap = frame(2,7);
  const auto ackPower = frame(2,2);
  const auto zero = frame(1,3);
  const auto twenty = frame(1,3,20);
  const auto sixty = frame(1,3,60);
  if (ackMap.size != 6 || ackMap.data[5] != 0xAA || ackPower.data[5] != 0xAF ||
      zero.data[5] != 0xAD || twenty.size != 46 || twenty.data[3] != 40 ||
      twenty.data[43] != 19 || twenty.data[45] != 0x85 ||
      sixty.size != 126 || sixty.data[123] != 59 || frame(1,3,61).size != 0) return false;
  Parser p;
  const uint8_t off[] = {0xAF,0x01,0x02,0x01,0x00,0x00,0xAD};
  const uint8_t on[] = {0xAF,0x01,0x02,0x01,0x00,0x01,0xAC};
  for (uint8_t i=0; i<6; ++i) if (p.feed(off[i]) != Message::None) return false;
  if (p.feed(off[6]) != Message::PowerOff) return false;
  for (uint8_t i=0; i<6; ++i) if (p.feed(on[i]) != Message::None) return false;
  if (p.feed(on[6]) != Message::PowerOn) return false;
  for (uint8_t i=0; i<6; ++i) p.feed(off[i]);
  if (p.feed(0xAB) != Message::Invalid) return false;
  uint8_t sum=0;
  const uint8_t hdr[] = {0xAF,0x01,0x07,0xA4,0x01};
  for (auto b : hdr) { sum ^= b; if (p.feed(b) != Message::None) return false; }
  for (uint16_t i=0; i<420; ++i) {
    uint8_t b = uint8_t(i % 251);
    sum ^= b;
    if (p.feed(b) != Message::None) return false;
  }
  if (p.feed(sum) != Message::Map || p.partial()) return false;
  for (uint16_t n=7;n<=420;n+=7) {
    uint8_t hdr2[]={0xAF,1,7,uint8_t(n),uint8_t(n>>8)};
    uint8_t chk=0;
    for(auto b:hdr2) { chk^=b; if(p.feed(b)!=Message::None) return false; }
    for(uint16_t i=0;i<n;++i) if(p.feed(0)!=Message::None) return false;
    if(p.feed(chk)!=Message::Map) return false;
  }
  const auto lengthAck=frame(2,3);
  for(uint8_t i=0;i<5;++i) if(p.feed(lengthAck.data[i])!=Message::None) return false;
  if(p.feed(lengthAck.data[5])!=Message::LengthAck) return false;
  StartupState startup;
  if(startup.shouldSendLength(20,0) || startup.acceptPowerOff()) return false;
  startup.onMap();
  if(!startup.acceptPowerOff() || startup.shouldSendLength(-2,100) ||
     startup.shouldSendLength(-1,100) || !startup.shouldSendLength(15,100) ||
     !startup.shouldSendLength(20,100)) return false;
  for (uint8_t n=0;n<=60;++n) {
    if (!startup.shouldSendLength(n,100)) return false;
    const auto f=frame(1,3,n);
    if (f.size!=6+2*n || f.data[3]!=2*n || (n && f.data[3+2*n]!=n-1)) return false;
  }
  if (startup.shouldSendLength(61,100)) return false;
  startup.onLengthSent(100);
  if(startup.shouldSendLength(20,599) || !startup.shouldSendLength(20,600)) return false;
  startup.onLengthAck();
  if(startup.shouldSendLength(20,1000)) return false;
  startup.onMap();
  if(!startup.shouldSendLength(0,1001)) return false;
  // A valid but unsupported frame must not lead to a startup response.
  for (uint8_t i=0; i<5; ++i) if (p.feed(ackMap.data[i]) != Message::None) return false;
  if (p.feed(ackMap.data[5]) != Message::Ignored) return false;
  return true;
}
static_assert(selfTest(), "Hampton Bay UART1 protocol vectors must agree with the trace");
}
