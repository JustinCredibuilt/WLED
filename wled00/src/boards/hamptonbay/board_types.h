#pragma once
#include <cstdint>

namespace HamptonBayBoard {
constexpr uint8_t DataPin=12;
constexpr uint8_t RailEnablePin=0;
constexpr uint8_t AferoRxPin=4;
constexpr uint8_t AferoTxPin=20;
constexpr uint8_t CurrentAdcPin=5;
constexpr uint8_t MicrophoneAdcPin=3; // identified; audio support is experimental
constexpr unsigned MaxPucks=60;
constexpr uint8_t DefaultBrightness=32;
constexpr bool DefaultBootOn=false;
struct Pixel { uint32_t c=0; uint16_t wwcw=0; };
}
