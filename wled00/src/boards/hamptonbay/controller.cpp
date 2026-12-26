#ifdef WLED_BOARD_HAMPTON_BAY
#include "wled.h"
#include "board.h"
#include "protocol.h"
#include "peer_policy.h"
#include "button_trace.h"
#include <soc/gpio_reg.h>
#include <soc/soc.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <driver/ledc.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <climits>
#include <driver/spi_master.h>
#include <esp_timer.h>
#include <atomic>
#include "length_model.h"
#include "output_policy.h"

namespace {
constexpr uint8_t RX_PIN = HamptonBayBoard::AferoRxPin;
constexpr uint8_t TX_PIN = HamptonBayBoard::AferoTxPin;
constexpr uint8_t RAIL_TEST_PIN = HamptonBayBoard::RailEnablePin;
std::atomic<int> detectedPucks{-2}; // -2 pending; -1 invalid; 0..60 measured
std::atomic<bool> startupMapSeen{false};
std::atomic<bool> startupLengthAcked{false};
std::atomic<bool> standaloneReady{false};
std::atomic<int> detectedIdleMv{-1}, probeOffMv{-1};
std::atomic<int> observedAdcMv{-1}, observedAverageMv{-1}, observedCeilingMv{-1}, observedEmergencyMv{-1};
std::atomic<uint32_t> mapsSeen{0}, acksSeen{0}, lengthSent{0}, uartBytesSeen{0};
std::atomic<const char*> firstFault{nullptr};
std::atomic<bool> normalRequested{false}, normalRailActive{false};
std::atomic<bool> normalRailReady{false}, normalOutputPermit{false}, normalFinished{false};
// Normal operation is not time-limited. A fault or stale ADC sample latches
// the native rail OFF; the startup probe retains its own bounded timeout.
std::atomic<uint32_t> lastHealthyAdcMs{0};
std::atomic<uint16_t> normalStageLimit{12};
constexpr uint8_t CURRENT_ADC_PIN = HamptonBayBoard::CurrentAdcPin;
constexpr adc_channel_t CURRENT_ADC_CHANNEL = ADC_CHANNEL_5;
adc_oneshot_unit_handle_t currentAdc = nullptr;
adc_cali_handle_t currentCali = nullptr;

// Factory source 5 uses ADC1 channel 5, 12-bit, attenuation 3.
// This is an input-only voltage observer, NOT a calibrated current limiter.
bool beginCurrentObserver() {
  if (!PinManager::allocatePin(CURRENT_ADC_PIN,false,PinOwner::HamptonBay)) {
    DEBUG_PRINTLN("HB ADC: GPIO5 allocation failed");
    return false;
  }
  adc_oneshot_unit_init_cfg_t unit{};
  unit.unit_id=ADC_UNIT_1;
  esp_err_t result=adc_oneshot_new_unit(&unit,&currentAdc);
  if (result!=ESP_OK) {
    DEBUG_PRINTF_P("HB ADC: init failed %d\n",int(result));
    return false;
  }
  adc_oneshot_chan_cfg_t channel{};
  channel.atten=ADC_ATTEN_DB_12;
  channel.bitwidth=ADC_BITWIDTH_12;
  result=adc_oneshot_config_channel(currentAdc,CURRENT_ADC_CHANNEL,&channel);
  if (result!=ESP_OK) {
    DEBUG_PRINTF_P("HB ADC: channel config failed %d\n",int(result));
    return false;
  }
  adc_cali_curve_fitting_config_t config{};
  config.unit_id=ADC_UNIT_1;
  config.chan=CURRENT_ADC_CHANNEL;
  config.atten=channel.atten;
  config.bitwidth=channel.bitwidth;
  result=adc_cali_create_scheme_curve_fitting(&config,&currentCali);
  DEBUG_PRINTF_P("HB ADC: curve calibration result %d\n",int(result));
  return result==ESP_OK;
}

void sendFrame(const HamptonBay::Frame& f) {
  if (f.size) Serial1.write(f.data.data(), f.size);
}

bool beginProbeRail() {
  // Factory observation: GPIO0 routed to LEDC channel 0, timer 0, zero duty
  // initially, followed by ledc_stop with idle-high after length detection.
  // This is a probe-only build, not a calibrated current limiter.
  // Rail may be enabled only by bounded detection before normal WLED setup.
  if (!PinManager::allocatePin(RAIL_TEST_PIN,true,PinOwner::HamptonBay)) return false;
  pinMode(RAIL_TEST_PIN,OUTPUT);
  digitalWrite(RAIL_TEST_PIN,LOW);
  ledc_timer_config_t timer{};
  timer.speed_mode=LEDC_LOW_SPEED_MODE;
  timer.duty_resolution=LEDC_TIMER_16_BIT;
  timer.timer_num=LEDC_TIMER_0;
  timer.freq_hz=1000;
  timer.clk_cfg=LEDC_USE_PLL_DIV_CLK;
  if (ledc_timer_config(&timer)!=ESP_OK) return false;
  ledc_channel_config_t channel{};
  channel.gpio_num=RAIL_TEST_PIN;
  channel.speed_mode=LEDC_LOW_SPEED_MODE;
  channel.channel=LEDC_CHANNEL_0;
  channel.intr_type=LEDC_INTR_DISABLE;
  channel.timer_sel=LEDC_TIMER_0;
  channel.duty=0;
  channel.hpoint=0;
  if (ledc_channel_config(&channel)!=ESP_OK) return false;
  DEBUG_PRINTLN("HB LENGTH: rail initialized at zero duty");
  return true;
}
constexpr uint8_t PROBE_DATA_PIN=HamptonBayBoard::DataPin;
constexpr uint8_t PROBE_RED=127; // one red channel only; 0x80 produced no response
std::atomic<HamptonBayOutput::AdcProfile> sensorProfile{HamptonBayOutput::AdcProfile::Unknown};
uint32_t probeRailRaisedMs=0;
std::atomic<int> chargePeakMv{-1};
constexpr unsigned PROBE_TIMEOUT_MS=10000;
std::atomic<bool> probeExpired{false};
std::atomic<const char*> probeFailure{nullptr};
std::atomic<int> probePhase{0}, probeIndex{-1}, probePeakMv{-1}, probeTripMv{-1}, probeTripRaw{-1}, probePoweredIdleMv{-1};
void noteProbeFailure(const char* why) {
  const char* expected=nullptr;
  probeFailure.compare_exchange_strong(expected,why);
}
spi_device_handle_t probeSpi=nullptr;
alignas(4) uint8_t probeFrame[60*48+49];

void railOff() {
  if (ledc_stop(LEDC_LOW_SPEED_MODE,LEDC_CHANNEL_0,0)!=ESP_OK) {
    pinMode(RAIL_TEST_PIN,OUTPUT);
    digitalWrite(RAIL_TEST_PIN,LOW);
  }
}
void probeTimeout(void*) {
  noteProbeFailure("timer");
  probeExpired.store(true);
  railOff();
}
bool beginProbeSpi() {
  if (!PinManager::allocatePin(PROBE_DATA_PIN,true,PinOwner::HamptonBay)) return false;
  spi_bus_config_t bus{};
  bus.mosi_io_num=PROBE_DATA_PIN;
  bus.miso_io_num=bus.sclk_io_num=bus.quadwp_io_num=bus.quadhd_io_num=-1;
  bus.data4_io_num=bus.data5_io_num=bus.data6_io_num=bus.data7_io_num=-1;
  bus.max_transfer_sz=sizeof(probeFrame);
  if (spi_bus_initialize(SPI2_HOST,&bus,SPI_DMA_CH_AUTO)!=ESP_OK) {
    PinManager::deallocatePin(PROBE_DATA_PIN,PinOwner::HamptonBay);
    return false;
  }
  spi_device_interface_config_t config{};
  config.clock_speed_hz=6000000;
  config.spics_io_num=-1;
  config.queue_size=1;
  if (spi_bus_add_device(SPI2_HOST,&config,&probeSpi)!=ESP_OK) {
    spi_bus_free(SPI2_HOST);
    PinManager::deallocatePin(PROBE_DATA_PIN,PinOwner::HamptonBay);
    return false;
  }
  return true;
}

// Factory-style MOSI symbols, six bytes CW WW reserved R B G.
// Always emits all 60 positions with at most one red channel nonzero.
bool sendProbe(int index) {
  if (!probeSpi || index>=60 || index < -1) return false;
  memset(probeFrame,0x3f,60*48);
  if (index>=0) {
    for (unsigned bit=0;bit<8;++bit)
      if (PROBE_RED & (0x80u>>bit)) probeFrame[unsigned(index)*48+3*8+bit]=0x0f;
  }
  probeFrame[60*48]=0x3f;
  memset(probeFrame+60*48+1,0xff,48);
  spi_transaction_t transaction{};
  transaction.length=sizeof(probeFrame)*8;
  transaction.tx_buffer=probeFrame;
  return spi_device_polling_transmit(probeSpi,&transaction)==ESP_OK;
}

HamptonBayLength::Samples probeSamples() {
  HamptonBayLength::Samples result{};
  for (unsigned i=0;i<result.mv.size();++i) {
    int sum=0;
    for (unsigned j=0;j<16;++j) {
      if (probeExpired.load()) return {};
      int raw=0,mv=0;
      const bool charging=probePhase.load()==2 && uint32_t(millis()-probeRailRaisedMs)<HamptonBayOutput::railChargeMs;
      const int limit=HamptonBayOutput::startupCeiling(sensorProfile.load(),charging,uint32_t(millis()-probeRailRaisedMs));
      if (adc_oneshot_read(currentAdc,CURRENT_ADC_CHANNEL,&raw)!=ESP_OK ||
          raw<0 || raw>=4090 ||
          adc_cali_raw_to_voltage(currentCali,raw,&mv)!=ESP_OK ||
          mv<0 || mv>limit) {
        railOff();
        probeExpired.store(true);
        noteProbeFailure("adc"); probeTripRaw.store(raw); probeTripMv.store(mv);
        DEBUG_PRINTF_P("HB LENGTH: ADC guard tripped raw=%d mV=%d\n",raw,mv);
        return {};
      }
      if(mv>probePeakMv.load()) probePeakMv.store(mv);
      if(charging && mv>chargePeakMv.load()) chargePeakMv.store(mv);
      sum+=mv;
      delayMicroseconds(100);
    }
    result.mv[i]=sum/16;
    delay(3);
  }
  result.valid=true;
  return result;
}

bool settleWithGuard(unsigned duration) {
  const uint32_t start=millis();
  while (uint32_t(millis()-start)<duration) {
    if (!probeSamples().valid) return false;
  }
  return !probeExpired.load();
}
// Only the guarded, one-puck test ever raises the rail. It is intentionally
// powered down before WLED can create a bus or begin normal animations.
int runProbe() {
  if (!beginProbeRail()) return -1;
  railOff();
  if (!beginCurrentObserver() || !beginProbeSpi()) return -1;
  // Afero may reset the C6 once before sending its startup map. Do not
  // energize the rail during that window. If the module is held in MODE_N
  // or absent, allow independent operation after a bounded wait.
  const uint32_t waitStart=millis();
  while (!startupMapSeen.load() && uint32_t(millis()-waitStart)<5000) delay(10);
  DEBUG_PRINTF_P("HB LENGTH: startup map=%d after %lums; rail still OFF\n",
                 int(startupMapSeen.load()),(unsigned long)millis());
  delay(300); // let any residual power from a prior reset decay before measuring
  esp_timer_handle_t timer=nullptr;
  esp_timer_create_args_t args{};
  args.callback=probeTimeout;
  args.name="hb-probe-off";
  HamptonBayLength::Result result{};
  bool timerStarted=false;
  if (esp_timer_create(&args,&timer)==ESP_OK &&
      esp_timer_start_once(timer,PROBE_TIMEOUT_MS*1000ULL)==ESP_OK) {
    timerStarted=true;
    // First send all black while rail is off; establish unloaded baseline.
    probePhase.store(1);
    const bool blank=sendProbe(-1);
        auto unpowered=blank ? probeSamples() : HamptonBayLength::Samples{};
    const uint32_t baselineStart=millis();
    while (blank && !probeExpired.load() &&
           HamptonBayLength::stableMean(unpowered)<0 &&
           uint32_t(millis()-baselineStart)<750) {
      delay(50);
      unpowered=probeSamples();
    }
    const int offMv=HamptonBayLength::stableMean(unpowered);
    probeOffMv.store(offMv);
    DEBUG_PRINTF_P("HB LENGTH: unpowered baseline=%d mV\n",offMv);
    const auto profile=HamptonBayOutput::adcProfile(offMv);
    sensorProfile.store(profile);
    probeRailRaisedMs=millis();
    if (profile!=HamptonBayOutput::AdcProfile::Unknown && !probeExpired.load() &&
        ledc_stop(LEDC_LOW_SPEED_MODE,LEDC_CHANNEL_0,1)==ESP_OK) {
      probePhase.store(2);
      if (settleWithGuard(40) && sendProbe(-1) && settleWithGuard(500)) {
        const auto powered=probeSamples();
        const int onMv=HamptonBayLength::stableMean(powered);
        probePoweredIdleMv.store(onMv);
        DEBUG_PRINTF_P("HB LENGTH: rail off=%d idle=%d mV\n",offMv,onMv);
        if (onMv>=0) result=HamptonBayLength::detect([](unsigned index) {
          probePhase.store(3); probeIndex.store(int(index));
          if (probeExpired.load() || !sendProbe(-1)) return HamptonBayLength::Probe::Invalid;
          if (!settleWithGuard(50)) return HamptonBayLength::Probe::Invalid;
          auto idle=probeSamples();
          if (!idle.valid || probeExpired.load() || !sendProbe(int(index))) return HamptonBayLength::Probe::Invalid;
          if (!settleWithGuard(150)) return HamptonBayLength::Probe::Invalid;
          auto test=probeSamples();
          const bool black=sendProbe(-1);
          auto response=black ? HamptonBayLength::compare(idle,test) : HamptonBayLength::Probe::Invalid;
          DEBUG_PRINTF_P("HB LENGTH: index=%u idle=%d test=%d response=%d\n",index,
                         HamptonBayLength::stableMean(idle),HamptonBayLength::stableMean(test),int(response));
          return response;
        });
        if (result.valid && !HamptonBayLength::railConsistent(offMv,onMv,result.count)) {
          DEBUG_PRINTLN("HB LENGTH: rail baseline inconsistent with count; refusing result");
          result={};
        }
        if (result.valid) detectedIdleMv.store(onMv);
        if(result.valid && result.count && !HamptonBayOutput::profileBaseline(profile,int(result.count),onMv)) {
          noteProbeFailure("unvalidated profile/count/idle"); result={};
        }
      }
    }
  }
  // Rail OFF precedes resource release or normal WLED setup on every path.
  railOff();
  if (timerStarted) esp_timer_stop(timer);
  if (timer) esp_timer_delete(timer);
  sendProbe(-1);
  if (spi_bus_remove_device(probeSpi)!=ESP_OK || spi_bus_free(SPI2_HOST)!=ESP_OK) {
    DEBUG_PRINTLN("HB LENGTH: SPI cleanup failed; refusing measured count");
    return -1;
  }
  probeSpi=nullptr;
  PinManager::deallocatePin(PROBE_DATA_PIN,PinOwner::HamptonBay);
  DEBUG_PRINTF_P("HB LENGTH: result valid=%d count=%u expired=%d; rail OFF\n",
                 int(result.valid),result.count,int(probeExpired.load()));
  return result.valid && !probeExpired.load() ? int(result.count) : -1;
}
// Main loop owns pixel buffers; guard task and liveness watchdog own rail.
void suspendNormalRail(const char* reason) {
  normalOutputPermit.store(false);
  normalRailReady.store(false);
  normalStageLimit.store(12);
  if (normalRailActive.exchange(false)) {
    railOff();
    DEBUG_PRINTF_P("HB NORMAL: rail OFF (%s)\n",reason);
  }
}
void latchNormalFault(const char* reason) {
  const char* expected=nullptr;
  firstFault.compare_exchange_strong(expected,reason);
  normalFinished.store(true);
  suspendNormalRail(reason);
  // Also deenergize if an enable was in flight at the fault boundary.
  railOff();
}
void normalWatchdog(void*) {
  if(normalRailActive.load() &&
     HamptonBayOutput::adcStale(millis(),lastHealthyAdcMs.load()))
    latchNormalFault("ADC monitor stale");
}

bool readNormalMv(int& mv) {
  int raw=0;
  return currentAdc && currentCali &&
    adc_oneshot_read(currentAdc,CURRENT_ADC_CHANNEL,&raw)==ESP_OK &&
    raw>=0 && raw<4090 &&
    adc_cali_raw_to_voltage(currentCali,raw,&mv)==ESP_OK && mv>=0;
}
bool peerReady() {
  return HamptonBayPeer::ready(startupLengthAcked.load(),standaloneReady.load());
}

void normalGuardTask(void*) {
  esp_timer_handle_t timer=nullptr;
  bool timerStarted=false;
  uint32_t lastOff=millis();
  while (!normalFinished.load()) {
    if (!normalRequested.load()) {
      if (normalRailActive.load()) {suspendNormalRail("user OFF");lastOff=millis();}
      vTaskDelay(pdMS_TO_TICKS(10)); continue;
    }
    if (!peerReady()) {
      if(normalRailActive.load()) {latchNormalFault("peer readiness lost");break;}
      vTaskDelay(pdMS_TO_TICKS(10)); continue;
    }
    const int count=detectedPucks.load(), idle=detectedIdleMv.load();
    const auto profile=sensorProfile.load();
    if(!HamptonBayOutput::profileBaseline(profile,count,idle)) {latchNormalFault("invalid count/baseline");break;}
    const int ceiling=HamptonBayOutput::profileHard(profile,count,idle);
    const int emergency=HamptonBayOutput::profileInstant(profile,count,idle);
    observedCeilingMv.store(ceiling); observedEmergencyMv.store(emergency);
    if (uint32_t(millis()-lastOff)<350) { vTaskDelay(pdMS_TO_TICKS(10));continue; }
    int mv=0;
    const bool offValid=readNormalMv(mv);
    observedAdcMv.store(offValid?mv:-1);
    if (!offValid||HamptonBayOutput::adcProfile(mv)!=profile) {latchNormalFault("invalid unpowered baseline");break;}
    if(!timerStarted) {
      esp_timer_create_args_t args{};
      args.callback=normalWatchdog;args.name="hb-adc-watchdog";
      if(esp_timer_create(&args,&timer)!=ESP_OK ||
         esp_timer_start_periodic(timer,100000ULL)!=ESP_OK) {
        latchNormalFault("unable to arm ADC watchdog");break;
      }
      timerStarted=true;
    }
    if(normalFinished.load()||!normalRequested.load()) continue;
    normalStageLimit.store(12);
    lastHealthyAdcMs.store(millis());
    normalRailActive.store(true);
    if(ledc_stop(LEDC_LOW_SPEED_MODE,LEDC_CHANNEL_0,1)!=ESP_OK||normalFinished.load()) {
      latchNormalFault("rail enable failed");break;
    }
    DEBUG_PRINTF_P("HB NORMAL: rail ON count=%d sustained=%d instantaneous=%d factory budget active\n",count,ceiling,emergency);
    const uint32_t raised=millis();
    uint32_t nextLog=raised+1000,nextAdjust=raised+300;
    int filteredQ8=idle*256;
    HamptonBayOutput::Window window{unsigned(idle)};
    int peak=idle;
    while(normalRailActive.load()&&!normalFinished.load()) {
      if(!normalRequested.load()) {suspendNormalRail("user OFF");lastOff=millis();break;}
      if(!peerReady()) {latchNormalFault("peer readiness lost");break;}
      const bool sampleValid=readNormalMv(mv);
      observedAdcMv.store(sampleValid?mv:-1);
      if(!sampleValid||mv>emergency) {
        DEBUG_PRINTF_P("HB NORMAL: instantaneous ADC guard sample %d mV\n",mv);
        latchNormalFault("ADC invalid or emergency ceiling exceeded");break;
      }
      lastHealthyAdcMs.store(millis());
      if(mv>peak) peak=mv;
      const bool exceeded=window.push(unsigned(mv),unsigned(ceiling));
      observedAverageMv.store(int(window.average()));
      if(exceeded) {
        DEBUG_PRINTF_P("HB NORMAL: sustained ADC guard avg=%u peak=%d mV\n",window.average(),peak);
        latchNormalFault("sustained ADC envelope exceeded");break;
      }
      filteredQ8+=(mv*256-filteredQ8)/8;
      const auto now=millis();
      if(uint32_t(now-raised)>=100 && !normalRailReady.load()) {
        if(profile==HamptonBayOutput::AdcProfile::LowBias && !HamptonBayOutput::profileBaseline(profile,count,int(window.average()))) {
          latchNormalFault("powered-dark ADC baseline mismatch");break;
        }
        normalRailReady.store(true);
      }
      if(profile==HamptonBayOutput::AdcProfile::LowBias && normalRailReady.load() && window.average()<40) {
        latchNormalFault("powered ADC response lost");break;
      }
      if (int32_t(now-nextAdjust)>=0) {
        normalStageLimit.store(HamptonBayOutput::startupRamp(normalStageLimit.load()));
        nextAdjust=now+100;
      }
      if(int32_t(now-nextLog)>=0) {
        DEBUG_PRINTF_P("HB NORMAL: adc=%d avg=%d window=%u peak=%d sustained=%d instantaneous=%d ramp=%u\n",mv,filteredQ8/256,window.average(),peak,ceiling,emergency,unsigned(normalStageLimit.load()));
        nextLog=now+1000; peak=mv;
      }
      vTaskDelay(pdMS_TO_TICKS(2));
    }
  }
  latchNormalFault("guard stopped");
  if(timerStarted) esp_timer_stop(timer);
  if(timer) esp_timer_delete(timer);
  vTaskDelete(nullptr);
}
void startupTask(void*) {
  HamptonBay::Parser p;
  HamptonBayButtonTrace::Observer buttons;
  HamptonBay::StartupState startup;
  // Input register only, no pin mode changes. Exclude ADC, UART, LED data,
  // rail and embedded-flash signals; observe stable candidate-pad changes.
  constexpr uint32_t buttonMask=(1UL<<1)|(1UL<<2)|(1UL<<6)|(1UL<<7)|
    (1UL<<8)|(1UL<<9)|(1UL<<13)|(1UL<<14)|(1UL<<15)|(1UL<<18)|
    (1UL<<19)|(1UL<<21)|(1UL<<22)|(1UL<<23);
  uint32_t gpioStable=REG_READ(GPIO_IN_REG)&buttonMask;
  uint32_t gpioPending=gpioStable, gpioSince=millis();
  uint32_t lastPacketLog=millis()-100;
  DEBUG_PRINTF_P("HB BTN GPIO initial=%08lX mask=%08lX at %lums\n",
                 (unsigned long)gpioStable,(unsigned long)buttonMask,(unsigned long)millis());
  uint32_t lastByte=millis(), start=lastByte, nextStatus=lastByte+1000;
  uint32_t rxTotal=0, invalid=0, ignored=0;
  bool initialOffLogged=false;
  for (;;) {
    if (uint32_t(millis()-lastByte)>250) {if(p.partial()) p.reset();buttons.reset();}
    const uint32_t sample=REG_READ(GPIO_IN_REG)&buttonMask;
    const uint32_t sampleAt=millis();
    if(sample!=gpioPending) {gpioPending=sample;gpioSince=sampleAt;}
    else if(sample!=gpioStable && uint32_t(sampleAt-gpioSince)>=30) {
      DEBUG_PRINTF_P("HB BTN GPIO at %lums changed=%08lX levels=%08lX\n",
        (unsigned long)sampleAt,(unsigned long)(gpioStable^sample),(unsigned long)sample);
      gpioStable=sample;
    }
    for (unsigned n=0;n<1024 && Serial1.available();++n) {
      const int b=Serial1.read();
      if (b<0) break;
      lastByte=millis();
      if(rxTotal==0) standaloneReady.store(false); // any peer traffic revokes standalone eligibility
      if (rxTotal++<12) DEBUG_PRINTF_P("HB UART1 byte %02X\n",unsigned(b));
      const auto report=buttons.feed(uint8_t(b));
      if(report.valid && uint32_t(lastByte-lastPacketLog)>=100) {
        lastPacketLog=lastByte;
        // Log only public light state fields for known power/map commands.
        // Unknown payloads are deliberately not logged.
        if(report.flag==1 && report.type==2 && report.length==1)
          DEBUG_PRINTF_P("HB BTN UART at %lums flag=1 type=2 len=1 power=%u\n",
              (unsigned long)lastByte,unsigned(report.first[0]));
        else if(report.flag==1 && report.type==7 && report.length>=7)
          DEBUG_PRINTF_P("HB BTN UART at %lums flag=1 type=7 len=%u pixel0=%02X,%02X,%02X,%02X,%02X,%02X,%02X\n",
              (unsigned long)lastByte,unsigned(report.length),unsigned(report.first[0]),
              unsigned(report.first[1]),unsigned(report.first[2]),unsigned(report.first[3]),
              unsigned(report.first[4]),unsigned(report.first[5]),unsigned(report.first[6]));
        else DEBUG_PRINTF_P("HB BTN UART at %lums flag=%u type=%u len=%u\n",
              (unsigned long)lastByte,unsigned(report.flag),unsigned(report.type),unsigned(report.length));
      }
      switch (p.feed(uint8_t(b))) {
        case HamptonBay::Message::Map:
          mapsSeen.fetch_add(1);
          startup.onMap();
          startupLengthAcked.store(startup.lengthAcked);
          sendFrame(HamptonBay::frame(2,7));
          startupMapSeen.store(true);
          DEBUG_PRINTF_P("HB UART1: map ACK at %lums, probe=%d\n",
                         (unsigned long)millis(),detectedPucks.load());
          break;
        case HamptonBay::Message::PowerOff:
          if (startup.acceptPowerOff() && !normalRailActive.load()) {
            sendFrame(HamptonBay::frame(2,2));
            if (!initialOffLogged) {
              initialOffLogged=true;
              DEBUG_PRINTF_P("HB UART1: logical OFF ACK at %lums\n",(unsigned long)millis());
            }
          }
          break;
        case HamptonBay::Message::PowerOn:
          DEBUG_PRINTLN("HB UART1: power-on unsupported; WLED local control only");
          break;
        case HamptonBay::Message::LengthAck:
          acksSeen.fetch_add(1);
          startup.onLengthAck();
          startupLengthAcked.store(startup.lengthAcked);
          DEBUG_PRINTF_P("HB UART1: length ACK at %lums\n",(unsigned long)millis());
          break;
        case HamptonBay::Message::Invalid: ++invalid; break;
        case HamptonBay::Message::Ignored: ++ignored; break;
        default: break;
      }
    }
    uartBytesSeen.store(rxTotal);
    const int measured=detectedPucks.load();
    const uint32_t now=millis();
    if(HamptonBayPeer::standalone(measured,rxTotal,uint32_t(now-start)) &&
       !standaloneReady.exchange(true)) {
      DEBUG_PRINTLN("HB UART1: absent peer after quiet startup; guarded local control permitted");
    }
    if (startup.shouldSendLength(measured,now)) {
      sendFrame(HamptonBay::frame(1,3,uint8_t(measured)));
      startup.onLengthSent(now);
      lengthSent.fetch_add(1);
      DEBUG_PRINTF_P("HB UART1: measured length report count=%d attempt=%u at %lums\n",
                     measured,unsigned(startup.lengthAttempts),(unsigned long)now);
    }
    // Bounded startup observability; no perpetual debug flood.
    if (int32_t(now-nextStatus)>=0 && uint32_t(now-start)<20000) {
      DEBUG_PRINTF_P("HB UART1: RX=%lu invalid=%lu ignored=%lu map=%d lenAck=%d probe=%d at %lums\n",
                     (unsigned long)rxTotal,(unsigned long)invalid,(unsigned long)ignored,
                     int(startup.mapSeen),int(startup.lengthAcked),measured,(unsigned long)now);
      nextStatus+=1000;
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}
}

int HamptonBayBoard::detectedCount() { return detectedPucks.load(); }
uint16_t HamptonBayBoard::channelLimit() { return normalStageLimit.load(); }
bool HamptonBayBoard::outputPermitted() {
  return normalOutputPermit.load() && normalRailActive.load() && !normalFinished.load();
}

// Main-loop ownership of pixel buffers; guard task owns the physical rail.
// Send a black frame first after the power-up guard has settled.
void HamptonBayBoard::service() {
  static uint16_t previousStage=12;
  const uint16_t currentStage=normalStageLimit.load();
  if (previousStage!=currentStage) {
    previousStage=currentStage;
    if (normalOutputPermit.load() && normalRailActive.load() && !normalFinished.load())
      strip.trigger(); // ensure a static effect is rendered with the new cap
  }
  const bool request=bri!=0 && HamptonBayOutput::allowed(detectedPucks.load());
  normalRequested.store(request);
  if (request && normalRailReady.load() && normalRailActive.load() &&
      !normalFinished.load() && !normalOutputPermit.load()) {
    BusManager::blank();
    normalOutputPermit.store(true);
    BusManager::show();
    strip.trigger();
    DEBUG_PRINTLN("HB OUTPUT: first black frame, local effects permitted");
  }
}

void HamptonBayBoard::begin() {
  const managed_pin_type pins[] = {{RX_PIN,false}, {TX_PIN,true}};
  if (!PinManager::allocateMultiplePins(pins, 2, PinOwner::HamptonBay)) {
    DEBUG_PRINTLN("HB UART1: unable to reserve factory pins");
    return;
  }

  Serial1.setRxBufferSize(1024);
  Serial1.begin(115200, SERIAL_8N1, RX_PIN, TX_PIN);
  if (xTaskCreate(startupTask,"HB-Afero",4096,nullptr,2,nullptr) != pdPASS) {
    Serial1.end();
    PinManager::deallocateMultiplePins(pins,2,PinOwner::HamptonBay);
    DEBUG_PRINTLN("HB UART1: task start failed");
    return;
  }
  DEBUG_PRINTLN("HB UART1: listening before puck detection");
  detectedPucks.store(runProbe());
  if (HamptonBayOutput::allowed(detectedPucks.load()) && xTaskCreate(normalGuardTask,"HB-Guard",3072,nullptr,3,nullptr)!=pdPASS) {
    latchNormalFault("guard task failed");
    DEBUG_PRINTLN("HB OUTPUT: guard task failed, rail stays OFF");
  }
  DEBUG_PRINTF_P("HB UART1: probe published %d at %lums\n",
                 detectedPucks.load(),(unsigned long)millis());
}

namespace {
class HamptonBayStatus : public Usermod {
public:
  void setup() override {}
  void loop() override {}
  void addToJsonInfo(JsonObject& root) override {
    JsonObject hb=root.createNestedObject("hb");
    hb["diag"]="hb-extension-inrush-bench";
    hb["chargePeakMv"]=chargePeakMv.load();
    hb["adcProfile"]=int(sensorProfile.load());
    const char* probeWhy=probeFailure.load();
    hb["probeFailure"]=probeWhy?probeWhy:"none";
    hb["probePhase"]=probePhase.load();
    hb["probeIndex"]=probeIndex.load();
    hb["probePeakMv"]=probePeakMv.load();
    hb["probeTripMv"]=probeTripMv.load();
    hb["probeTripRaw"]=probeTripRaw.load();
    hb["probePoweredIdleMv"]=probePoweredIdleMv.load();
    hb["count"]=detectedPucks.load();
    hb["probeOffMv"]=probeOffMv.load();
    hb["idleMv"]=detectedIdleMv.load();
    hb["probeExpired"]=probeExpired.load();
    hb["uartBytes"]=uartBytesSeen.load();
    hb["maps"]=mapsSeen.load();
    hb["lengthReports"]=lengthSent.load();
    hb["lengthAcks"]=acksSeen.load();
    hb["mapSeen"]=startupMapSeen.load();
    hb["lengthAcked"]=startupLengthAcked.load();
    hb["standalone"]=standaloneReady.load();
    hb["request"]=normalRequested.load();
    hb["railActive"]=normalRailActive.load();
    hb["railReady"]=normalRailReady.load();
    hb["permit"]=normalOutputPermit.load();
    hb["faulted"]=normalFinished.load();
    const char* fault=firstFault.load();
    hb["fault"]=fault?fault:"none";
    hb["adcMv"]=observedAdcMv.load();
    hb["avgMv"]=observedAverageMv.load();
    hb["ceilingMv"]=observedCeilingMv.load();
    hb["emergencyMv"]=observedEmergencyMv.load();
    hb["ramp"]=normalStageLimit.load();
  }
};
static HamptonBayStatus hbStatus;
REGISTER_USERMOD(hbStatus);
}
#endif
