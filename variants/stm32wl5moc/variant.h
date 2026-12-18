#pragma once

// The STM32WL5MOC is a SiP built around the STM32WL55 die (CM4 + CM0+, 256KB flash,
// 64KB RAM) with the RF switch, matching network, 32MHz TCXO and 32.768kHz LSE
// crystal integrated. We build for the CM4 core with the core's own WL5MOCH variant,
// whose defaults (Serial on USART2 PA2/PA3, MSI system clock) suit the module.
#include <variant_generic.h>

#undef RNG
