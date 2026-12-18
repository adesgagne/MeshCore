# STM32WL5MOC

MeshCore for ST's STM32WL5MOC LoRa module: an STM32WL55 die (Cortex-M4 plus Cortex-M0+, 256 KB flash, 64 KB RAM) with the RF switch, matching network, 32 MHz TCXO and LSE crystal built in. Only the M4 core is used.

The default pins match ST's **B-WL5M-SUBG1** board. For a custom carrier board, change the `-D` flags in `platformio.ini`.

| What | Default | Flag |
|---|---|---|
| TX LED | PB15 (LED1), on when HIGH | `P_LORA_TX_LED`, `LED_STATE_ON` |
| User button | PA0 (USER1), pressed when LOW | `PIN_USER_BTN`, `USER_BTN_PRESSED` |
| Serial port | USART2, TX on PA2 and RX on PA3, 115200 baud | `PIN_SERIAL_TX`, `PIN_SERIAL_RX` |
| Battery reading | off | `PIN_VBAT_READ`, `ADC_MULTIPLIER` |
| TX power | 22 dBm (high-power path; the low-power path is used at 14 dBm or below) | `LORA_TX_POWER` |
| Radio preset | USA/Canada: 910.525 MHz, SF7, BW 62.5, CR5 | `LORA_FREQ`, `LORA_SF`, `LORA_BW`, `LORA_CR` |

These are only first-boot defaults. Every node on a mesh must use the same frequency, bandwidth, spreading factor and coding rate. Change them on a running node with the CLI (`set radio 910.525,62.5,7,5`) or in the companion app.

The radio settings below are fixed by the module itself:

- **RF switch:** driven by PC3, PC4 and PC5, which are inside the module and have no pad. The truth table comes from ST's HAL (`HAL_RADIO_SetSwitchConfig`, in the `STM32WL5Mxx` section) and is not the same as the NUCLEO-WL55JC's.
- **TCXO:** 1.7 V, supplied through the radio's TCXO regulator.

## Builds

| Environment | Role |
|---|---|
| `stm32wl5moc_repeater` | Repeater |
| `stm32wl5moc_companion_radio_usb` | Companion radio over serial |
| `stm32wl5moc_room_server` | Room server |
| `stm32wl5moc_kiss_modem` | KISS modem |
| `stm32wl5moc_lowpower_node` | Battery node driven by a host MCU over UART, sleeping in Stop2 between messages ([examples/lowpower_node](../../examples/lowpower_node/README.md)) |

```sh
pio run -e stm32wl5moc_repeater
```

## Flashing with a Black Magic Probe

You need `gdb-multiarch` on your `PATH` (`sudo apt install gdb-multiarch`).

```sh
pio run -e stm32wl5moc_repeater -t upload                          # BMP on /dev/ttyACM0
pio run -e stm32wl5moc_repeater -t upload --upload-port /dev/ttyACM2
```

The upload powers the target from the probe (`tpwr`), connects under reset, loads the ELF and checks it with `compare-sections`. It erases only the flash sectors the firmware uses, so the node's identity, contacts and settings in LittleFS (the top 32 KB) are kept. To change the default port for good, put it in `platformio.local.ini`:

```ini
[stm32wl5moc]
upload_port = /dev/ttyACM2
```

To erase everything, including the node identity:

```sh
gdb-multiarch -nx --batch -ex "target extended-remote /dev/ttyACM0" \
  -ex "monitor tpwr enable" -ex "monitor connect_rst enable" \
  -ex "monitor swd_scan" -ex "attach 1" -ex "monitor erase_mass" -ex "kill"
```

The BMP's second ACM port, usually `/dev/ttyACM1`, is its UART. Wire it to PA2 and PA3 to get the serial console, or to use the companion build without an ST-LINK.

## Debugging

In VS Code, use the `cortex-debug` extension with `"servertype": "bmp"`. Set `executable` to `.pio/build/<env>/firmware.elf` and `BMPGDBSerialPort` to `/dev/ttyACM0`. Add `monitor connect_rst enable` and `monitor tpwr enable` to `preLaunchCommands`.
