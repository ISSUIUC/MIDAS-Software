#pragma once

#include<Arduino.h>
#include"E22.h"
#include <RadioLib.h>
#include"Command.h"
#include"Queue.h"
#include "midas_shell.h"
#include "esp_eeprom.h"



struct RadioConfig
{
    void* radio;
    bool is_LR2021;
    Queue<TelemetryCommand>* cmd_queue;
    uint32_t frequency;
    uint32_t desired_frequency;
    uint8_t serial;
    uint8_t desired_serial;
    uint8_t indicator_led;
};

struct DuoSystems
{
    RadioConfig cfg[2];
    ConfigLoRa_t lora_config;
    EEPROMController eeprom;
    MShell* shell;
};