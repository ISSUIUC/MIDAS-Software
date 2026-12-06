#pragma once

#include<Arduino.h>
// #include"E22.h"
#include <RadioLib.h>
#include"Command.h"
#include"Queue.h"
#include "midas_shell.h"
#include "esp_eeprom.h"



struct e22RadioConfig
{
    SX1268 * radio;
    Queue<TelemetryCommand>* cmd_queue;
    uint32_t frequency;
    uint32_t desired_frequency;
    uint8_t serial;
    uint8_t desired_serial;
    uint8_t indicator_led;
};

struct loraRadioConfig
{
    LR2021 * radio;
    Queue<TelemetryCommand>* cmd_queue;
    uint32_t frequency;
    uint32_t desired_frequency;
    uint8_t serial;
    uint8_t desired_serial;
    uint8_t indicator_led;
};

struct DuoSystems
{
    e22RadioConfig e22cfg;
    loraRadioConfig loracfg;
    EEPROMController eeprom;
    MShell* shell;
};