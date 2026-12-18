// #include<Arduino.h>
// #include<SPI.h>
// // #include<Ethernet.h>

// // #include"FreeRTOS.h"
// // #include"E22.h"
// #include"duo_pins.h"
// // #include"Packet.h"
// // #include"Output.h"
// // #include"Command.h"
// // #include"Queue.h"
// // #include "midas_shell_commands.h"
// // #include "esp_eeprom.h"
// // #include "duo.h"


// #define WAIT_FOR_SERIAL
// #define MCU_TEST


// #ifdef MCU_TEST
// bool light_state = false;
// #endif


// void setup() {
//     Serial.begin(9600);
//     Serial.println("Hello!");

//     #ifdef WAIT_FOR_SERIAL
//         while (!Serial) {};
//         Serial.println("Serial ready");
//     #endif

//     delay(1000);

//     // SPIClass SPI0(HSPI);
//     // SPIClass SPI1(FSPI);

//     SPI.begin(Pins::SPI_SCK_0, Pins::SPI_MISO_0, Pins::SPI_MOSI_0);
//     // SPI1.begin(Pins::SPI_SCK_1, Pins::SPI_MISO_1, Pins::SPI_MOSI_1);

//     pinMode(Pins::LED_BLUE, OUTPUT);
//     pinMode(Pins::LED_GREEN, OUTPUT);
//     pinMode(Pins::LED_ORANGE, OUTPUT);
//     pinMode(Pins::LED_RED, OUTPUT);
//     digitalWrite(Pins::LED_RED, LOW);

// }


// void loop() {

//     #ifdef MCU_TEST
//         Serial.println("hello world");

// 		light_state = !light_state;

// 		digitalWrite(Pins::LED_RED, light_state ? HIGH : LOW);
// 		digitalWrite(Pins::LED_ORANGE, light_state ? HIGH : LOW);
// 		digitalWrite(Pins::LED_GREEN, light_state ? HIGH : LOW);
// 		digitalWrite(Pins::LED_BLUE, light_state ? HIGH : LOW);
//         delay(500);
//     #endif
// }