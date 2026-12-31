#pragma once
#ifndef WM1302_AUX_ENABLE
#define WM1302_AUX_ENABLE 1
#endif
#ifndef WM1302_AUX_RESET
#if defined(ARDUINO_LOLIN32_LITE)
#define WM1302_AUX_RESET 17
#else
#define WM1302_AUX_RESET 32
#endif
#endif
#ifndef WM1302_AUX_BUSY
#if defined(ARDUINO_LOLIN32_LITE)
#define WM1302_AUX_BUSY 16
#else
#define WM1302_AUX_BUSY 33
#endif
#endif
#ifndef WM1302_AUX_RSSI_THRESHOLD
#define WM1302_AUX_RSSI_THRESHOLD -80
#endif
// Carrier clock/RF routing must be verified on hardware. -1 selects a crystal.
#ifndef WM1302_AUX_TCXO_VOLTAGE
#define WM1302_AUX_TCXO_VOLTAGE -1
#endif
#ifndef WM1302_AUX_DIO2_RF_SWITCH
#define WM1302_AUX_DIO2_RF_SWITCH 1
#endif
// Carrier defaults. PlatformIO lolin32_lite selects a conflict-free Lite pin map; all pins remain overrideable with -DWM1302_*
// flags.
#ifndef WM1302_SCK
#define WM1302_SCK 18
#endif
#ifndef WM1302_MISO
#define WM1302_MISO 19
#endif
#ifndef WM1302_MOSI
#define WM1302_MOSI 23
#endif
#ifndef WM1302_CS
#define WM1302_CS 27
#endif
#ifndef WM1302_RESET
#define WM1302_RESET 14
#endif
#ifndef WM1302_AUX_CS
#define WM1302_AUX_CS 26
#endif
#ifndef WM1302_SDA
#if defined(ARDUINO_LOLIN32_LITE)
#define WM1302_SDA 32
#else
#define WM1302_SDA 21
#endif
#endif
#ifndef WM1302_SCL
#if defined(ARDUINO_LOLIN32_LITE)
#define WM1302_SCL 33
#else
#define WM1302_SCL 22
#endif
#endif
#ifndef WM1302_SPI_HZ
#define WM1302_SPI_HZ 2000000
#endif
