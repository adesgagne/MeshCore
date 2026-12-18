#pragma once

#define RADIOLIB_STATIC_ONLY 1
#include <RadioLib.h>
#include <helpers/radiolib/RadioLibWrappers.h>
#include <helpers/stm32/STM32Board.h>
#include <helpers/radiolib/CustomSTM32WLxWrapper.h>
#include <helpers/ArduinoHelpers.h>
#include <helpers/SensorManager.h>

// Defaults match ST's B-WL5M-SUBG1 reference board (LED1 = PB15, active HIGH;
// USER1 button = PA0, pulled up, active LOW). Override from platformio.ini for a
// custom carrier PCB, or -U them to drop the LED/button entirely.

class STM32WL5MOCBoard : public STM32Board {
public:
    void begin() override {
        STM32Board::begin();

    #ifdef P_LORA_TX_LED
        pinMode(P_LORA_TX_LED, OUTPUT);
        digitalWrite(P_LORA_TX_LED, !LED_STATE_ON);
    #endif
    #ifdef PIN_USER_BTN
        pinMode(PIN_USER_BTN, INPUT_PULLUP);
    #endif
    }

    const char* getManufacturerName() const override {
        return "STM32WL5MOC";
    }

#ifdef P_LORA_TX_LED
    // STM32Board assumes an active LOW LED; honour LED_STATE_ON instead.
    void onBeforeTransmit() override {
        digitalWrite(P_LORA_TX_LED, LED_STATE_ON);
    }
    void onAfterTransmit() override {
        digitalWrite(P_LORA_TX_LED, !LED_STATE_ON);
    }
#endif

    uint16_t getBattMilliVolts() override {
    #ifdef PIN_VBAT_READ
        // Battery through a resistor divider into an ADC pin; ADC_MULTIPLIER is the
        // divider ratio (e.g. 2.0 for two equal resistors).
        analogReadResolution(12);
        uint32_t raw = 0;
        for (int i = 0; i < 8; i++) {
            raw += analogRead(PIN_VBAT_READ);
        }
        return (uint16_t)((double)raw * ADC_MULTIPLIER * 3300.0 / 8 / 4096);
    #else
        return 0;   // not wired on the B-WL5M-SUBG1
    #endif
    }
};

extern STM32WL5MOCBoard board;
extern WRAPPER_CLASS radio_driver;
extern VolatileRTCClock rtc_clock;
extern SensorManager sensors;

bool radio_init();
mesh::LocalIdentity radio_new_identity();
