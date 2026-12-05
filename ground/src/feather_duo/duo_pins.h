#pragma once
#include<stdint.h>

namespace Pins {
    static constexpr uint8_t BOOT = 0; 
    static constexpr uint8_t E22_BUSY_0 = 1; 
    static constexpr uint8_t SPI_MISO_0 = 2; 
    static constexpr uint8_t SPI_MOSI_0 = 3; 
    static constexpr uint8_t E22_CS_0 = 4; 
    static constexpr uint8_t SPI_SCK_0 = 5; 
    static constexpr uint8_t E22_DIO1_0 = 6; 
    static constexpr uint8_t E22_RXEN_0 = 7; 
    static constexpr uint8_t E22_TXEN_0 = 8; 
    static constexpr uint8_t E22_RESET_0 = 9; 
    static constexpr uint8_t SPI_MISO_1 = 10; 
    static constexpr uint8_t SPI_MOSI_1 = 11; 
    static constexpr uint8_t LED_BLUE = 12; 
    static constexpr uint8_t LED_GREEN = 13; 
    static constexpr uint8_t LED_ORANGE = 14; 
    static constexpr uint8_t LED_RED = 15; 
    static constexpr uint8_t SPI_SCK_1 = 16; 
    static constexpr uint8_t E22_CS_1 = 17; 
    static constexpr uint8_t E22_BUSY_1 = 18; 
    static constexpr uint8_t E22_RXEN_1 = 21; 
    static constexpr uint8_t E22_TXEN_1 = 26; 
    static constexpr uint8_t E22_DIO3_1 = 33; 
    static constexpr uint8_t E22_DIO2_1 = 34; 
    static constexpr uint8_t ETH_SPI_MISO = 37;
    static constexpr uint8_t ETH_SPI_SCK = 38;
    static constexpr uint8_t ETH_SPI_MOSI = 39;
    static constexpr uint8_t ETH_CS = 40;
    static constexpr uint8_t ETH_RESET = 41;
    static constexpr uint8_t ETH_INT = 42;

    //FIX
    static constexpr uint8_t E22_DIO2_0 = 42; 
    static constexpr uint8_t E22_DIO3_0 = 45; 
    static constexpr uint8_t E22_RESET_1 = 47; 
    static constexpr uint8_t E22_DIO1_1 = 48; 
}