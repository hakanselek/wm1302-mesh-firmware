# WM1302 mesh firmware

An unofficial, experimental fork of the [Meshtastic®](https://meshtastic.org) firmware that uses a WM1302 (SX1302) LoRa concentrator as its radio, driven by an ESP32.

This project is not affiliated with or endorsed by the Meshtastic project. For supported devices, use the [official firmware](https://github.com/meshtastic/firmware).

> [!WARNING]
> Based on Meshtastic 2.8.4. This version builds for both boards below and was tested against a simulated module, but it has not been verified on real hardware yet.

## Hardware

- A WM1302 SPI module with its on-board SX1262
- An ESP32 DevKit or a LOLIN32 Lite

Connect an antenna before you power the module. Above 17 dBm its power amplifier switches on, and at full power it draws up to 415 mA: give the module its own 3.3 V supply, with a common ground.

| Signal                      | LOLIN32 Lite | ESP32 DevKit |
| --------------------------- | ------------ | ------------ |
| SPI SCK                     | 18           | 18           |
| SPI MISO                    | 19           | 19           |
| SPI MOSI                    | 23           | 23           |
| SX1302 CS                   | 27           | 27           |
| SX1302 RESET                | 14           | 14           |
| SX1262 CS                   | 26           | 26           |
| SX1262 RESET                | 17           | 32           |
| SX1262 BUSY                 | 16           | 33           |
| I2C SDA, temperature sensor | 32           | 21           |
| I2C SCL, temperature sensor | 33           | 22           |

The temperature sensor is optional. To use other pins, override the `WM1302_*` defines in [`wm1302_board.h`](lib/SX1302/src/wm1302_board.h) with build flags, for example `-D WM1302_CS=5`.

## Build and flash

With [PlatformIO](https://platformio.org) installed:

```bash
git clone -b wm1302 https://github.com/hakanselek/wm1302-mesh-firmware.git
cd wm1302-mesh-firmware
pio run -e wm1302-lolin32-lite -t upload
```

| Target                                                 | Use                                                                                      |
| ------------------------------------------------------ | ---------------------------------------------------------------------------------------- |
| `wm1302-lolin32-lite`                                  | LOLIN32 Lite                                                                             |
| `wm1302-devkit`                                        | ESP32 DevKit                                                                             |
| `wm1302-lolin32-lite-monitor`, `wm1302-devkit-monitor` | Receive only: logs frames on eight 125 kHz channels between 867.1 and 868.5 MHz, no mesh |

After the first start, set the region to EU_868 in the Meshtastic app.

## Serial log

Open the serial port at 115200 baud. These lines tell you how the radio is doing:

| Line                                             | Meaning                                                    |
| ------------------------------------------------ | ---------------------------------------------------------- |
| `SX1302: configure OK`                           | The concentrator is running                                |
| `no concentrator answers on SPI`                 | Check the SPI wiring, CS, RESET and the module's power     |
| `channel check radio (SX1262) does not answer`   | Receive only: check the SX1262's BUSY, RESET and CS wiring |
| `only region EU_868 is supported; radio stopped` | Set the region to EU_868                                   |
| `is below the supported 12 dBm; receive only`    | Raise the transmit power to 12 dBm or more                 |
| `is above the supported 26 dBm; using ...`       | The line ends with the power used instead                  |

## Limits

- EU_868 only (869.4 to 869.65 MHz), with any of its presets.
- 12 to 26 dBm transmit power, 17 dBm by default. Change it in the app's LoRa settings or with `meshtastic --set lora.tx_power 26`. A higher value gives 26, 0 gives the default, and below 12 dBm the node only receives.
- A power above 26 dBm that an earlier firmware left in the settings counts as not chosen, so an update never raises the power by itself.
- The power levels are Semtech's reference values and have not been measured on this module. The band allows 500 mW e.r.p., so at 26 dBm use an antenna with at most 3 dBi gain.
- One channel at a time. The node hears the preset it is set to, and it is not a LoRaWAN gateway.
- At most 10% airtime in any hour, as the band requires.
- No transmission without a working SX1262, which checks that the channel is free before each packet.

## Following the official releases

The changes live on the `wm1302` branch, on top of an official release tag. To move to a newer release:

```bash
git remote add upstream https://github.com/meshtastic/firmware.git
git fetch upstream --tags
git merge <release-tag>
```

## License

GPL-3.0, see [LICENSE](LICENSE). This is a modified version of the official Meshtastic firmware 2.8.4, changed since September 2026. The changes are the commits after tag `v2.8.4.518d1da`.

`lib/SX1302` is based on Semtech's SX1302 HAL and keeps its [license](lib/SX1302/LICENSE.TXT).

Meshtastic® is a registered trademark of Meshtastic LLC. Meshtastic software components are released under various licenses, see [GitHub](https://github.com/meshtastic) for details. No warranty is provided - use at your own risk.
