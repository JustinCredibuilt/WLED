#pragma once
#include "board_types.h"
#include <vector>
struct BusConfig;
struct CctPixel;
namespace WLEDpixelBus { class PixelBus; }

namespace HamptonBayBoard {
// Board boot hooks, called before generic WLED bus creation.
void begin();
void service();
void prepareBootState();
int detectedCount();
bool outputPermitted();
uint16_t channelLimit();

// Board output hooks. These keep protocol, calibrated RGBW, length-dependent
// factory budget and whole-frame load estimation out of WLED's generic core.
void applyBusProfile(BusConfig& config);
void configureBuses(std::vector<BusConfig>& configs);
bool acceptsBus(const BusConfig& config);
void composeColor(uint32_t& color,CctPixel& cct,int16_t cctValue);
void limitPixel(uint32_t& color,CctPixel& cct,unsigned pixel);
bool renderFrame(const Pixel* pixels,unsigned length,unsigned skip,uint16_t brightness,
                 WLEDpixelBus::PixelBus& bus,uint8_t& appliedBrightness);
}
