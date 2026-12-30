#pragma once

// Board
#define BOARD_BOOT_PIN 0

// Status LEDs
#define LED_BLUE   12
#define LED_GREEN  13
#define LED_ORANGE 14
#define LED_RED    15

// Radio 0: E22-400MM22S (SX1268)
#define E22_BUSY  1
#define E22_MISO  2
#define E22_MOSI  3
#define E22_CS    4
#define E22_SCK   5
#define E22_DIO1  6
#define E22_RXEN  7
#define E22_TXEN  8
#define E22_RESET 9
#define E22_DIO2  17
#define E22_DIO3  21

// Radio 1: LR2021 (915 MHz)
// R32-R34 tie LR2021 SPI (26/33/47) to W5500 SPI (37/38/39); keep 26/33/47 as INPUT during W5500 tests
#define LR2021_GPIO7 10
#define LR2021_GPIO8 11
#define LR2021_GPIO9 16
#define LR2021_NRST  18
#define LR2021_MISO  26
#define LR2021_SCK   33
#define LR2021_CS    34
#define LR2021_MOSI  47
#define LR2021_BUSY  48

// Ethernet: W5500
#define W5500_PMODE0 35
#define W5500_PMODE1 36
#define W5500_PMODE2 44  // RXD0 on ESP32-S3
#define W5500_MISO   37
#define W5500_SCK    38
#define W5500_MOSI   39
#define W5500_CS     40
#define W5500_RESET  41
#define W5500_INT    42
