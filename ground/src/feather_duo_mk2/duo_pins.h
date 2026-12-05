#pragma once
#include<stdint.h>

namespace Pins {
        static constexpr uint8_t BOOT = 0; 
    static constexpr uint8_t E22_BUSY = 1; 
    static constexpr uint8_t E22_SPI_MISO = 2; 
    static constexpr uint8_t E22_SPI_MOSI = 3; 
    static constexpr uint8_t E22_CS = 4; 
    static constexpr uint8_t E22_SPI_SCK = 5; 
    static constexpr uint8_t E22_DIO1 = 6; 
    static constexpr uint8_t E22_RXEN = 7; 
    static constexpr uint8_t E22_TXEN = 8; 
    static constexpr uint8_t E22_RESET = 9; 
    static constexpr uint8_t LORA_GPIO7 = 10; 
    static constexpr uint8_t LORA_GPIO8 = 11; 
    static constexpr uint8_t LED_BLUE = 12; 
    static constexpr uint8_t LED_GREEN = 13; 
    static constexpr uint8_t LED_ORANGE = 14; 
    static constexpr uint8_t LED_RED = 15; 
    static constexpr uint8_t LORA_GPIO9 = 16; 
    static constexpr uint8_t E22_GPIO9 = 17; 
    static constexpr uint8_t LORA_nRSTD = 18; 
    static constexpr uint8_t E22_DIO3 = 21; 
    static constexpr uint8_t LORA_SPI_MISO = 26; 
    static constexpr uint8_t LORA_SPI_SCK = 33; 
    static constexpr uint8_t LORA_CS = 34; 
    static constexpr uint8_t ETH_SPI_MISO = 37;
    static constexpr uint8_t ETH_SPI_SCK = 38;
    static constexpr uint8_t ETH_SPI_MOSI = 39;
    static constexpr uint8_t ETH_CS = 40;
    static constexpr uint8_t ETH_RESET = 41;
    static constexpr uint8_t ETH_INT = 42;  
    static constexpr uint8_t LORA_SPI_MOSI = 47; 
    static constexpr uint8_t LORA_BUSY = 48; 
}