#include <Arduino.h>
#include "target.h"
#include <helpers/ArduinoHelpers.h>

#include <SubGhz.h>

STM32WL5MOCBoard board;

// ---- RF switch ------------------------------------------------------------------
// The WL5MOC integrates its RF switch, driven from FE_CTRL1..3 = PC4, PC5, PC3.
// Those pins are internal to the module, so the core's WL5MOCH variant leaves them
// out of the Arduino digital pin table and plain digitalWrite() cannot reach them.
// We give them virtual pin numbers (well past NUM_DIGITAL_PINS and RadioLib's own
// virtual radio pins) and drive them through the ST HAL in a thin RadioLib HAL that
// wraps the stock STM32WLx one.
enum {
  VPIN_FE_CTRL3 = NUM_DIGITAL_PINS + 16,   // PC3
  VPIN_FE_CTRL1,                           // PC4
  VPIN_FE_CTRL2,                           // PC5
};

static bool feCtrlPin(uint32_t pin, uint16_t& gpio_pin) {
  switch (pin) {
    case VPIN_FE_CTRL3: gpio_pin = GPIO_PIN_3; return true;
    case VPIN_FE_CTRL1: gpio_pin = GPIO_PIN_4; return true;
    case VPIN_FE_CTRL2: gpio_pin = GPIO_PIN_5; return true;
    default: return false;
  }
}

class WL5MOCRadioHal : public ArduinoHal {
  RadioLibHal* _inner;   // RadioLib's STM32WLx HAL: handles NSS/BUSY/IRQ/RESET virtual pins
public:
  explicit WL5MOCRadioHal(RadioLibHal* inner) : ArduinoHal(SubGhz.SPI, SubGhz.spi_settings), _inner(inner) { }

  void pinMode(uint32_t pin, uint32_t mode) override {
    uint16_t gpio_pin;
    if (feCtrlPin(pin, gpio_pin)) {
      __HAL_RCC_GPIOC_CLK_ENABLE();
      GPIO_InitTypeDef init = {};
      init.Pin = gpio_pin;
      init.Mode = GPIO_MODE_OUTPUT_PP;
      init.Pull = GPIO_NOPULL;
      init.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
      HAL_GPIO_Init(GPIOC, &init);
    } else {
      _inner->pinMode(pin, mode);
    }
  }
  void digitalWrite(uint32_t pin, uint32_t value) override {
    uint16_t gpio_pin;
    if (feCtrlPin(pin, gpio_pin)) {
      HAL_GPIO_WritePin(GPIOC, gpio_pin, value ? GPIO_PIN_SET : GPIO_PIN_RESET);
    } else {
      _inner->digitalWrite(pin, value);
    }
  }
  uint32_t digitalRead(uint32_t pin) override {
    uint16_t gpio_pin;
    if (feCtrlPin(pin, gpio_pin)) {
      return HAL_GPIO_ReadPin(GPIOC, gpio_pin) == GPIO_PIN_SET ? HIGH : LOW;
    }
    return _inner->digitalRead(pin);
  }
};

static STM32WLx_Module* createRadioModule() {
  STM32WLx_Module* mod = new STM32WLx_Module();
  mod->hal = new WL5MOCRadioHal(mod->hal);
  return mod;
}

RADIO_CLASS radio = createRadioModule();

WRAPPER_CLASS radio_driver(radio, board);

// Truth table taken from ST's HAL for this module (HAL_RADIO_SetSwitchConfig() in
// stm32wlxx_hal.c, STM32WL5Mxx section). Note it differs from the NUCLEO-WL55JC:
//
//            PC3 (CTRL3)  PC4 (CTRL1)  PC5 (CTRL2)
//   OFF         LOW          LOW          LOW
//   RX          HIGH         HIGH         HIGH
//   TX_LP       HIGH         HIGH         LOW
//   TX_HP       HIGH         LOW          HIGH
static const uint32_t rfswitch_pins[] = {VPIN_FE_CTRL3, VPIN_FE_CTRL1, VPIN_FE_CTRL2, RADIOLIB_NC, RADIOLIB_NC};
static const Module::RfSwitchMode_t rfswitch_table[] = {
  {STM32WLx::MODE_IDLE,  {LOW,  LOW,  LOW}},
  {STM32WLx::MODE_RX,    {HIGH, HIGH, HIGH}},
  {STM32WLx::MODE_TX_LP, {HIGH, HIGH, LOW}},
  {STM32WLx::MODE_TX_HP, {HIGH, LOW,  HIGH}},
  END_OF_MODE_TABLE,
};

VolatileRTCClock rtc_clock;
SensorManager sensors;

#ifndef LORA_CR
  #define LORA_CR      5
#endif

#ifndef STM32WL_TCXO_VOLTAGE
  // Integrated 32MHz TCXO, supplied from the radio's TCXO regulator at 1.7V
  #define STM32WL_TCXO_VOLTAGE 1.7
#endif

#ifndef LORA_TX_POWER
  #define LORA_TX_POWER 22
#endif

bool radio_init() {
  radio.setRfSwitchTable(rfswitch_pins, rfswitch_table);

  // Both PA paths are in the table, so RadioLib uses RFO_HP above 14dBm (max 22dBm)
  // and RFO_LP at or below it (max 15dBm).
  int status = radio.begin(LORA_FREQ, LORA_BW, LORA_SF, LORA_CR, RADIOLIB_SX126X_SYNC_WORD_PRIVATE, LORA_TX_POWER, 16, STM32WL_TCXO_VOLTAGE, 0);

  if (status != RADIOLIB_ERR_NONE) {
    Serial.print("ERROR: radio init failed: ");
    Serial.println(status);
    return false;  // fail
  }

  #ifdef RX_BOOSTED_GAIN
    radio.setRxBoostedGainMode(RX_BOOSTED_GAIN);
  #endif

  radio.setCRC(1);

  return true;  // success
}

mesh::LocalIdentity radio_new_identity() {
  RadioNoiseListener rng(radio);
  return mesh::LocalIdentity(&rng);  // create new random identity
}
