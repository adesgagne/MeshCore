# Low-power node

A MeshCore node for battery devices that send messages occasionally. A host MCU (for example a u-blox ANNA-B112) controls it over a UART. Between messages the STM32WL sleeps in Stop2 with the radio off.

Each time the host wakes it, the node:

1. Sends a group-channel message, or a direct message to a stored contact (acknowledged, with retries).
2. Listens for a short window after transmitting (default 2 s), to catch the ACK or a reply.
3. Goes back to sleep.

It never repeats other nodes' packets. It also wakes itself every 24 h to send an advert, so other nodes keep its name and public key. Only STM32WL is supported (`stm32wl5moc_lowpower_node`).

## Wiring

| STM32WL5MOC | Host |
|---|---|
| PA3 (LPUART1 RX) | TX |
| PA2 (LPUART1 TX) | RX |
| GND | GND |

The link runs at 115200 baud, 8N1, with 3.3 V logic. To change the speed, set `LP_UART_BAUD`. On the B-WL5M-SUBG1, PA2 and PA3 are also wired to the ST-LINK virtual COM port, so disconnect one of them.

## Protocol

The protocol is ASCII. Each line ends with `\n`; a `\r` before it is ignored. Every command gets exactly one reply, `OK …` or `ERR <reason>`. Events (`SENT`, `ACK`, `FAIL`, `MSG`, `CHMSG`, `SLEEP`, `WAKE`) can arrive at any time while the node is awake.

### A transaction

```
host -> \n                          wake-up byte (it may be corrupted, which is fine)
node <- WAKE                        wait for this before sending, timeout ~100 ms, then retry
host -> SEND temp=21.4 batt=3.71
node <- OK 12                       12 = message id
node <- SENT 12                     message is on air
                                    listen window (SET RXWIN)
node <- SLEEP                       back in Stop2; the host can stop listening
```

The host must keep its UART receiver on from `WAKE` until `SLEEP`. To cut the listen window short, send `SLEEP`. The node then finishes anything already queued and sleeps.

### Commands

| Command | Reply | Notes |
|---|---|---|
| `PING` | `OK PONG` | |
| `VER` | `OK <version>` | |
| `INFO` | `OK <pubkey-hex> <freq-kHz> <bw-Hz> <sf> <cr> <tx-dBm> <name>` | The name is last and may contain spaces. |
| `TIME` | `OK <epoch>` | Reads the hardware RTC. |
| `TIME <epoch>` | `OK` | Set it at least once. The RTC keeps running through sleep and resets. |
| `NAME [name]` | `OK` | Name used in adverts and as the channel-message prefix. |
| `CHANNEL <psk-base64> [name]` | `OK` / `ERR KEY` | The single group channel. The key is 16 or 32 bytes, base64-encoded. |
| `CHANNEL` | `OK <name>` / `ERR NOCHANNEL` | |
| `CONTACT <pubkey-hex64> <name>` | `OK` / `ERR FULL` | Adds or renames a direct-message contact. At most 16. |
| `DELCONTACT <name-or-key-prefix>` | `OK` / `ERR NOTFOUND` | |
| `CONTACTS` | `CONTACT <pubkey> <name>` lines, then `OK` | |
| `SEND <text>` | `OK <id>`, then `SENT <id>` or `FAIL <id>` | Channel message, received as `<name>: <text>`. |
| `DM <name-or-key-prefix> <text>` | `OK <id>`, then `ACK <id>` or `FAIL <id>` | One at a time (`ERR BUSY`). Up to 3 attempts; the last one floods. |
| `ADVERT [ZERO]` | `OK` | Flood advert, or zero-hop with `ZERO`. |
| `SET RXWIN <ms>` | `OK` | Listen window after each transmit, 0–60000. Default 2000. |
| `SET ADVINT <hours>` | `OK` | Periodic advert interval, 0 = off. Default 24. |
| `SET TX <dBm>` | `OK` | -9 to 22. |
| `SET RADIO <freq>,<bw>,<sf>,<cr>` | `OK` | For example `SET RADIO 910.525,62.5,7,5`. Must match the mesh. |
| `SLEEP` | `OK` | Sleep now. A DM still waiting for its ACK reports `FAIL`. |
| `REBOOT` | `OK` | |

Errors: `ERR CMD` (unknown command), `ERR ARG`, `ERR TOOLONG` (text over about 150 bytes), `ERR BUSY`, `ERR NOTFOUND`, `ERR NOCHANNEL`, `ERR SEND`.

Settings, contacts and the identity are stored in flash and survive reboots and reflashing over the BMP.

### Events

| Event | Meaning |
|---|---|
| `READY <name>` | Boot finished. |
| `WAKE` / `SLEEP` | Leaving or entering Stop2. `WAKE` also appears when the RTC wakes the node to send its advert. |
| `SENT <id>` / `FAIL <id>` | A channel message was transmitted, or could not be. |
| `ACK <id>` / `FAIL <id>` | A direct message was acknowledged, or got no ACK after all attempts. |
| `MSG <key-prefix-8hex> <text>` | A direct message from a stored contact, received during a listen window. It is ACKed automatically. |
| `CHMSG <name>: <text>` | A message on our channel, received during a listen window. |

### First-time setup (once, from the host)

```
TIME 1797600000
NAME Tank-07
CHANNEL <base64 key of your private channel> Telemetry
CONTACT 3f9a…(64 hex chars)… Gateway
ADVERT
```

Direct messages need the recipient to already know this node. A companion app or a room server learns the node's public key from its advert, so send `ADVERT` once while the recipient is in range. Channel messages only need the shared key.

## Limits

- **Listening is limited to the window.** The node only receives during the window after it transmits. MeshCore has no store-and-forward for client nodes, so a DM sent to it while it sleeps is lost. Use the window for ACKs and immediate replies.
- **It doesn't repeat.** It never relays other nodes' traffic, by design.
- **Time comes from the host.** The node doesn't learn the time from the mesh. Set it with `TIME`, because message timestamps come from this clock.

## Power (estimate, not yet measured)

These are rough numbers for one message per hour at 910.525 MHz, SF7, BW 62.5, 22 dBm, with a 60-byte payload:

| Phase | Current | Duration | Charge |
|---|---|---|---|
| Stop2, RTC on LSE, radio asleep | ~1–2 µA | rest of the hour | ~0.002 mAh/h |
| Transmit (about 0.23 s on air) | ~120 mA | 0.25 s | ~0.008 mAh |
| Listen window (radio RX + MCU idling in WFI) | ~6–7 mA | 2 s | ~0.004 mAh |
| DM: waiting for a flood ACK, if used | ~6–7 mA | up to ~4 s | ~0.007 mAh |

That works out to roughly 0.3–0.5 mAh/day. Measure it on your hardware with a power analyser on the module's supply. Disconnect the probe first, since an attached SWD debugger can keep clocks running, and the B-WL5M-SUBG1's sensors, LEDs and ST-LINK draw current of their own. Shortening `SET RXWIN` or lowering `SET TX` reduces consumption.

## Build and flash

```sh
pio run -e stm32wl5moc_lowpower_node -t upload     # Black Magic Probe, see variants/stm32wl5moc/README.md
```

The probe connects under reset (`connect_rst`), so flashing works even while the node is in Stop2.
