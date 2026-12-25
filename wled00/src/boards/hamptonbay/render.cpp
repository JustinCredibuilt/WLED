#ifdef WLED_BOARD_HAMPTON_BAY
#include "wled.h"
#include "board.h"
#include "cct_reference.h"
#include "color_mix.h"
#include "factory_budget.h"
#include "frame_load.h"

namespace HamptonBayBoard {
void prepareBootState() {
  turnOnAtBoot=DefaultBootOn;
  bootPreset=0;
}
void applyBusProfile(BusConfig& config) {
  auto& props=config.properties;
  props.custom=true;
  props.numChannels=6;
  props.channelMap[0]=WLEDpixelBus::CH_CW;
  props.channelMap[1]=WLEDpixelBus::CH_WW;
  props.channelMap[2]=WLEDpixelBus::CH_UNUSED;
  props.channelMap[3]=WLEDpixelBus::CH_R;
  props.channelMap[4]=WLEDpixelBus::CH_B;
  props.channelMap[5]=WLEDpixelBus::CH_G;
  props.invertOutput=true;
  props.timing=WLEDpixelBus::LedTiming(333,1000,667,667,65);
}
void configureBuses(std::vector<BusConfig>& configs) {
  // Never fall back to a stored/hardcoded length after invalid detection.
  const int measured=detectedCount();
  configs.clear();
  if(measured>0 && measured<=int(MaxPucks)) {
    uint8_t pins[OUTPUT_MAX_PINS]={DataPin,255,255,255,255};
    configs.emplace_back(TYPE_CUSTOM,pins,0,unsigned(measured));
    auto& bc=configs.back();
    // The generic 5V estimate is invalid for this controller.
    bc.milliAmpsPerLed=0;
    bc.milliAmpsMax=0;
    bc.colorOrder=COL_ORDER_GRB;
    applyBusProfile(bc);
  }
}
bool acceptsBus(const BusConfig& bc) {
  return bc.pins[0]==DataPin && bc.count>=1 &&
    bc.count<=MaxPucks && !bc.skipAmount &&
    bc.type==TYPE_CUSTOM && !bc.properties.is16bit;
}
void composeColor(uint32_t& c,CctPixel& cct,int16_t cctValue) {
  const unsigned kelvin=cctValue<0 ? unsigned(approximateKelvinFromRGB(c)) :
    HamptonBayCct::kelvinFromWled(cctValue);
  const auto mixed=HamptonBayColorMix::compose({R(c),G(c),B(c),W(c)});
  c=RGBW32(mixed.r,mixed.g,mixed.b,mixed.w);
  const auto calibrated=HamptonBayCct::scale(kelvin,mixed.w);
  cct.cw=calibrated.cw;
  cct.ww=calibrated.ww;
}
void limitPixel(uint32_t& c,CctPixel& cct,unsigned pix) {
  const unsigned count=unsigned(detectedCount());
  const uint16_t benchChannelSum=channelLimit();
  const HamptonBayFactoryBudget::Channels requested{cct.cw,cct.ww,R(c),B(c),G(c)};
  const auto factory=HamptonBayFactoryBudget::limit(requested,count);
  const auto limited=HamptonBayFactoryBudget::guard(factory,benchChannelSum);
  c=RGBW32(limited.r,limited.g,limited.b,W(c));
  cct.cw=limited.cw;
  cct.ww=limited.ww;
  static uint16_t lastReported=0;
  static uint32_t lastReportedAt=0;
  const uint32_t now=millis();
  if (pix==0 && outputPermitted() &&
      (lastReported!=benchChannelSum || uint32_t(now-lastReportedAt)>=500)) {
    lastReported=benchChannelSum; lastReportedAt=now;
    DEBUG_PRINTF_P("HB REF: pixel0 cap=%u rgb=%u,%u,%u cw=%u ww=%u\n",
      unsigned(benchChannelSum),unsigned(R(c)),unsigned(G(c)),unsigned(B(c)),
      unsigned(cct.cw),unsigned(cct.ww));
  }
}
bool renderFrame(const Pixel* pixels,unsigned length,unsigned skip,uint16_t brightness,
                 WLEDpixelBus::PixelBus& bus,uint8_t& appliedBrightness) {
  if(!outputPermitted()) return false;
  const unsigned count=unsigned(detectedCount());
  if(count!=length || length>MaxPucks || skip) return false;
  unsigned load=0;
  for(unsigned i=0;i<length;++i) {
    const auto p=pixels[i];
    const CctPixel cct{p.wwcw};
    load+=HamptonBayFrameLoad::cost(cct.cw,cct.ww,R(p.c),G(p.c),B(p.c));
  }
  const auto factor=HamptonBayFrameLoad::factor(load,count);
  for(unsigned i=0;i<length;++i) {
    const auto p=pixels[i];
    CctPixel cct{p.wwcw};
    const auto scale=[factor](uint8_t v){ return HamptonBayFrameLoad::scale(v,factor); };
    cct.cw=scale(cct.cw); cct.ww=scale(cct.ww);
    bus.setPixelColor(i,RGBW32(scale(R(p.c)),scale(G(p.c)),scale(B(p.c)),scale(W(p.c))),cct.wwcw);
  }
  appliedBrightness=uint8_t((uint32_t(factor)*brightness)/(255U<<8));
  static uint32_t frameLog=0;
  if(uint32_t(millis()-frameLog)>=500) {
    frameLog=millis();
    DEBUG_PRINTF_P("HB FRAME: predictedDeltaUv=%u stockBudgetUv=%u scale=%u\n",
      load,HamptonBayFrameLoad::budget(count),unsigned(factor));
  }
  return true;
}
}
#endif
