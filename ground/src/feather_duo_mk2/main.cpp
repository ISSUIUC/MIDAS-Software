// insert hardware test code here
// just copied main.cpp as a placeholder

#include<Arduino.h>
#include<SPI.h>
#include <RadioLib.h>
// #include<Ethernet.h>

#include"FreeRTOS.h"
#include"E22.h"
#include"duo_pins.h"
#include"Packet.h"
#include"Output.h"
#include"Command.h"
#include"Queue.h"
#include "midas_shell_commands.h"
#include "esp_eeprom.h"
#include "duo.h"

Queue<TelemetryCommand> radio0_cmds;
Queue<TelemetryCommand> radio1_cmds;



bool init_radio(SX1268& radio, uint32_t frequency) {
    if(radio.setup() != SX1268Error::NoError) return false;
    if(radio.set_frequency(frequency) != SX1268Error::NoError) return false;
    if(radio.set_modulation_params(8, LORA_BW_250, LORA_CR_4_8, false) != SX1268Error::NoError) return false;
    if(radio.set_tx_power(22) != SX1268Error::NoError) return false;

    return true;
}

// bool init_lora2021(ConfigLoRa_t& radio_cfg, LR2021& radio, uint32_t frequency) {
//     radio.begin(radio_cfg);

// }


void Radio_Rx_Thread(RadioConfig* arg) {
    RadioConfig* cfg = (RadioConfig*)arg;
    bool led_state = false;
    bool reset_state = false;
    bool initial_ack_flag = true;
    TelemetryCommand to_send;
    to_send.command = CommandType::EMPTY;

    while(true) {
        TelemetryPacket packet{};
        bool noError = false;
        bool isLR2021 = cfg->is_LR2021;
        if (isLR2021) {
            LR2021* radio = (LR2021*)(cfg->radio);
            int16_t res = radio->receive((uint8_t*)&packet, sizeof(packet), 0UL);
            noError = (res == RADIOLIB_ERR_NONE);
        } else {
            SX1268* radio = (SX1268*)(cfg->radio);
            SX1268Error res = radio->recv((uint8_t*)&packet, sizeof(packet), -1);
            noError = (res == SX1268Error::NoError);
        }
        if(noError) {
            led_state = !led_state;
            digitalWrite(cfg->indicator_led, led_state);
            FullTelemetryData data = DecodePacket(packet, cfg->frequency / 1e6);
            if (isLR2021) {
                LR2021* radio = (LR2021*)(cfg->radio);
                data.rssi = radio->getRSSI();
            } else {
                SX1268* radio = (SX1268*)(cfg->radio);
                data.rssi = radio->get_last_snr();
            }
            printPacketJson(data);

            if(initial_ack_flag) {
                reset_state = data.cmd_ack;
                initial_ack_flag = false;
            }

            if(data.cmd_ack != reset_state) {
                reset_state = data.cmd_ack;
                Serial.println(json_command_ack);
                to_send.command = CommandType::EMPTY;
            }

            if(to_send.command == CommandType::EMPTY) {
                if(!cfg->cmd_queue->receive(&to_send)){
                    to_send.command = CommandType::EMPTY;
                }
            }

            if(to_send.command != CommandType::EMPTY) {
                to_send.setSerial(cfg->serial);
                if (isLR2021) {
                    LR2021* radio = (LR2021*)(cfg->radio);
                    (void)radio->transmit((uint8_t*)&to_send, sizeof(to_send));
                } else {
                    SX1268* radio = (SX1268*)(cfg->radio);
                    (void)radio->send((uint8_t*)&to_send, sizeof(to_send));
                }
                Serial.println(json_command_sent);
            }
        }

        if(cfg->desired_frequency != cfg->frequency){
            cfg->frequency = cfg->desired_frequency;
            if (isLR2021) {
                LR2021* radio = (LR2021*)(cfg->radio);
                radio->setFrequency(cfg->frequency);
            } else {
                SX1268* radio = (SX1268*)(cfg->radio);
                radio->set_frequency(cfg->frequency);
            }
        }

        if(cfg->desired_serial != cfg->serial){
            cfg->serial = cfg->desired_serial;
        }
    }
}


void Shell_Thread(void *arg)
{
    DuoSystems* systems = (DuoSystems*)arg;

    char line_buf[MShell::max_line_len];
    char tmp_buf[MShell::max_line_len];
    uint8_t d_read = 0;

    while(true) {
        int num_bytes_avail = Serial.available();

        if(num_bytes_avail > 0) {
            Serial.read(tmp_buf, num_bytes_avail);
            for(int i = 0; i < num_bytes_avail; i++) {

                if(tmp_buf[i] == '\r') {
                    continue;
                }

                if(tmp_buf[i] == '\b' || tmp_buf[i] == 0x7F) {
                    if(d_read > 0) {
                        d_read--;
                        if(systems->shell->settings.echo) {
                            Serial.print("\b \b"); // erase character on terminal
                        }
                    }
                    continue;
                }

                if(systems->shell->settings.echo) {
                    Serial.print(tmp_buf[i]);
                }

                if(tmp_buf[i] == '\n') {
                    // Process the line instead of adding it!
                    line_buf[d_read] = '\0'; // Null terminate command
                    d_read = 0;

                    MCommandExecutionResult c_res = systems->shell->execute_line(line_buf, systems);
                    Serial.print("<done> ");
                    if (c_res == MCommandExecutionResult::OK) { Serial.println(json_command_success); }
                    else { Serial.println(json_command_bad); }

                    if(systems->shell->settings.echo) {
                        Serial.print("> ");
                        Serial.flush();
                    }

                    continue;
                }

                if(d_read >= MShell::max_line_len - 1) {
                    continue;
                }

                // Otherwise add to the buf
                line_buf[d_read++] = tmp_buf[i];
            }
            Serial.flush();
        }

        delay(10);
    }
}

/*
    
*/

void setup() {
    Serial.begin(460800);

    DuoSystems systems;
    
    SPIClass SPI0(HSPI);
    

    SX1268 Radio0(SPI0, Pins::E22_CS_0, Pins::E22_BUSY_0, Pins::E22_DIO1_0, Pins::E22_RXEN_0, Pins::E22_TXEN_0, Pins::E22_RESET_0);
    Module radioMod(ArduinoHal, Pins::LR2021_CS, Pins::LR2021_GPIO9, Pins::LR2021_nRST, Pins::LR2021_BUSY);
    LR2021 Radio1(radioMod);
    // LR2021 Radio1(SPI0, Pins::LR2021_CS, Pins::LR2021_BUSY, Pins::LR2021_DIO1, Pins::LR2021_RXEN, Pins::LR2021_TXEN, Pins::LR2021_RESET);
    pinMode(Pins::LED_BLUE, OUTPUT);
    pinMode(Pins::LED_GREEN, OUTPUT);

    //begin(radio1);
    pinMode(Pins::LED_ORANGE, OUTPUT);
    pinMode(Pins::LED_RED, OUTPUT);
    digitalWrite(Pins::LED_RED, LOW);

    SPI0.begin(Pins::SPI_SCK_0, Pins::SPI_MISO_0, Pins::SPI_MOSI_0);

    if(!systems.eeprom.init()) {
        digitalWrite(Pins::LED_RED, HIGH);
        while(true);
    }

    m_shell_setup(); // Set up the MIDAS shell
    systems.shell = &m_shell_inst;
    m_shell_init_commands(systems.shell);
    
    if(!init_radio(Radio0, systems.eeprom.data.frequency[0])) {
        Serial.println(json_init_failure);
        digitalWrite(Pins::LED_RED, HIGH);
        while(true);
    }
    // @todo init LR2021 here

    ConfigLoRa_t radio1_lora_cfg{
        .frequency=systems.eeprom.data.frequency[1],
        .bandwidth=RADIOLIB_UNIT_KILO(250),
        .spreadingFactor=8,
        .power=22,
        .preambleLength=8
    };
    
    if (Radio1.begin(radio1_lora_cfg)) {
        Serial.println(json_init_failure);
        digitalWrite(Pins::LED_RED, HIGH);
    }

    Serial.println(json_init_success);
    digitalWrite(Pins::LED_GREEN, HIGH);

    RadioConfig radio0_cfg {
        .radio=&Radio0,
        .is_LR2021=false,
        .cmd_queue=&radio0_cmds,
        .frequency=systems.eeprom.data.frequency[0],
        .desired_frequency=systems.eeprom.data.frequency[0],
        .serial=systems.eeprom.data.serial[0],
        .desired_serial=systems.eeprom.data.serial[0],
        .indicator_led=Pins::LED_ORANGE,
    };


    RadioConfig radio1_cfg{
        .radio = &Radio1,
        .is_LR2021=true,
        .cmd_queue = &radio1_cmds,
        .frequency=systems.eeprom.data.frequency[1],
        .desired_frequency=systems.eeprom.data.frequency[1],
        .serial=systems.eeprom.data.serial[1],
        .desired_serial=systems.eeprom.data.serial[1],
        .indicator_led=Pins::LED_BLUE,
    };

    systems.cfg[0] = radio0_cfg;
    systems.cfg[1] = radio1_cfg;

    xTaskCreatePinnedToCore(Radio_Rx_Thread, "Radio0_thread", 8192, &systems.cfg[0], 0, nullptr, 1);
    xTaskCreatePinnedToCore(Radio_Rx_Thread, "Radio1_thread", 8192, &systems.cfg[1], 0, nullptr, 1);
    xTaskCreatePinnedToCore(Shell_Thread, "Shell_thread", 8192, &systems, 0, nullptr, 1);
    while(true) {
        delay(10000);
    }
}

void loop() {
    delay(10000);
}