#pragma once

// Wall clock backed by the STM32 hardware RTC running on the LSE crystal. Unlike
// VolatileRTCClock (which counts millis()), it keeps time through Stop2 sleep, where
// SysTick is halted, and across MCU resets while the backup domain stays powered.
//
// Header-only on purpose: it needs the "stm32duino/STM32duino RTC" library, which only
// the builds that include this header depend on.

#include <Mesh.h>
#include <STM32RTC.h>

class STM32RTCClock : public mesh::RTCClock {
public:
  // min_epoch: if the RTC holds an earlier time (fresh power-up), start from this instead.
  void begin(uint32_t min_epoch = 1715770351) {   // 15 May 2024, same base as VolatileRTCClock
    STM32RTC& rtc = STM32RTC::getInstance();
    rtc.setClockSource(STM32RTC::LSE_CLOCK);
    rtc.begin();   // keeps the running time if the RTC was already initialised
    if (rtc.getEpoch() < min_epoch) {
      rtc.setEpoch(min_epoch);
    }
  }

  uint32_t getCurrentTime() override { return STM32RTC::getInstance().getEpoch(); }
  void setCurrentTime(uint32_t time) override { STM32RTC::getInstance().setEpoch(time); }
};
