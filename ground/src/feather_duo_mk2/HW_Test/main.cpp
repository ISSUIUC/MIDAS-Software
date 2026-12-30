#include <Arduino.h>
#include <SPI.h>
#include <stdio.h>

#define SERIAL_MONITOR
// #define SIMPLE_LED_TEST
// #define ENABLE_E22_TEST
#define ENABLE_W5500_TEST

#if defined(ENABLE_E22_TEST) && defined(ENABLE_W5500_TEST)
#error "Enable only one of ENABLE_E22_TEST or ENABLE_W5500_TEST (both bind default SPI)"
#endif

#ifdef ENABLE_W5500_TEST
#include <Ethernet.h>
#include <EthernetUdp.h>
#endif

#include "pins.h"

#ifdef ENABLE_E22_TEST
#include "../E22.h"
#endif

#ifdef SIMPLE_LED_TEST
bool led_state = false;
#endif

#ifdef ENABLE_E22_TEST
SX1268 e22(SPI, E22_CS, E22_BUSY, E22_DIO1, E22_RXEN, E22_TXEN, E22_RESET);
SX1268Error e22_err = SX1268Error::UnknownError;
#endif

#ifdef ENABLE_W5500_TEST
// dummy MAC for bring-up (non-const for Ethernet.begin)
uint8_t w5500_mac[6] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED };

// static IP setup (.50 subnet avoids colliding with home Wi-Fi)
const IPAddress MK2_IP(192, 168, 50, 2);
const IPAddress LAPTOP_IP(192, 168, 50, 1);
const IPAddress SUBNET_MASK(255, 255, 255, 0);
const IPAddress GATEWAY_IP(192, 168, 50, 1);
const IPAddress DNS_IP(192, 168, 50, 1);
constexpr uint16_t UDP_PORT = 5005;

EthernetUDP udp;
bool w5500_ready = false;
const char* w5500_init_err = "not initialized";
EthernetHardwareStatus w5500_hw_status = EthernetNoHardware;
uint32_t packet_seq = 0;

static void print_link_status(bool during_boot) {
    EthernetLinkStatus link = Ethernet.linkStatus();
    if (link == LinkON) {
        Serial.println("[W5500] LinkON");
    } else if (link == LinkOFF) {
        if (during_boot) {
            Serial.println("[W5500] LinkOFF (check Ethernet cable / laptop port; link may still be negotiating)");
        } else {
            Serial.println("[W5500] LinkOFF (check Ethernet cable / laptop port)");
        }
    } else {
        Serial.println("[W5500] LinkStatus Unknown");
    }
}
#endif

void setup() {
    Serial.begin(115200);
    // wait up to 2s for USB serial to reconnect
    uint32_t start_ms = millis();
    while (!Serial && (millis() - start_ms) < 2000U) {
        delay(10);
    }

    // keep all SPI CS pins HIGH before starting SPI
    pinMode(E22_CS, OUTPUT);
    digitalWrite(E22_CS, HIGH);

    pinMode(LR2021_CS, OUTPUT);
    digitalWrite(LR2021_CS, HIGH);

    pinMode(W5500_CS, OUTPUT);
    digitalWrite(W5500_CS, HIGH);

    // R32-R34 tie LR2021 SPI (26/33/47) to W5500 SPI (37/38/39), keep LR2021 pins as INPUT
    pinMode(LR2021_MISO, INPUT);
    pinMode(LR2021_SCK, INPUT);
    pinMode(LR2021_MOSI, INPUT);

#ifdef SIMPLE_LED_TEST
    pinMode(LED_BLUE, OUTPUT);
    pinMode(LED_GREEN, OUTPUT);
    pinMode(LED_ORANGE, OUTPUT);
    pinMode(LED_RED, OUTPUT);
#endif

#ifdef ENABLE_E22_TEST
    SPI.begin(E22_SCK, E22_MISO, E22_MOSI);
    e22_err = e22.setup();
#endif

#ifdef ENABLE_W5500_TEST
    // reset W5500 (needs >= 500 us low, ~1 ms PLL lock after high)
    pinMode(W5500_RESET, OUTPUT);
    digitalWrite(W5500_RESET, LOW);
    delay(10);
    digitalWrite(W5500_RESET, HIGH);
    delay(50);

    // init SPI on W5500 pins before Ethernet.begin()
    SPI.begin(W5500_SCK, W5500_MISO, W5500_MOSI);
    Ethernet.init(W5500_CS);
    Ethernet.begin(w5500_mac, MK2_IP, DNS_IP, GATEWAY_IP, SUBNET_MASK);

    // check W5500 SPI response and open UDP socket
    w5500_hw_status = Ethernet.hardwareStatus();
    if (w5500_hw_status == EthernetNoHardware) {
        w5500_init_err = "EthernetNoHardware (check SPI pins, W5500_RESET, and 3V3 power)";
        Serial.print("[W5500] FAIL: ");
        Serial.println(w5500_init_err);
    } else if (w5500_hw_status != EthernetW5500) {
        w5500_init_err = "unexpected hardwareStatus";
        Serial.print("[W5500] FAIL: unexpected hardwareStatus = ");
        Serial.println(static_cast<int>(w5500_hw_status));
    } else {
        Serial.print("[W5500] SPI OK (EthernetW5500), local IP = ");
        Serial.println(Ethernet.localIP());
        if (udp.begin(UDP_PORT) == 1) {
            w5500_ready = true;
            w5500_init_err = nullptr;
            Serial.print("[W5500] UDP socket bound on port ");
            Serial.println(UDP_PORT);
        } else {
            w5500_init_err = "udp.begin() returned 0";
            Serial.print("[W5500] FAIL: ");
            Serial.println(w5500_init_err);
        }
    }

    // wait up to 3s for ethernet link negotiation
    if (w5500_ready) {
        uint32_t link_wait_start = millis();
        while (Ethernet.linkStatus() == LinkOFF && (millis() - link_wait_start) < 3000U) {
            delay(100);
        }
        print_link_status(true);
    }
#endif
}

void loop() {
#ifdef SERIAL_MONITOR
    Serial.println("Feather Duo MK2 HW_Test alive!");
#endif

#ifdef SIMPLE_LED_TEST
    led_state = !led_state;
    digitalWrite(LED_BLUE, led_state ? HIGH : LOW);
    digitalWrite(LED_GREEN, led_state ? HIGH : LOW);
    digitalWrite(LED_ORANGE, led_state ? HIGH : LOW);
    digitalWrite(LED_RED, led_state ? HIGH : LOW);
#endif

#ifdef ENABLE_E22_TEST
    if (e22_err == SX1268Error::NoError) {
        Serial.println("E22 setup PASSED!");
    } else {
        Serial.print("E22 setup FAILED, code = ");
        Serial.println(static_cast<int>(e22_err));
    }
#endif

#ifdef ENABLE_W5500_TEST
    if (!w5500_ready) {
        Serial.print("[W5500] NOT READY: ");
        Serial.print(w5500_init_err != nullptr ? w5500_init_err : "unknown setup error");
        if (w5500_hw_status != EthernetW5500 && w5500_hw_status != EthernetNoHardware) {
            Serial.print(" (code=");
            Serial.print(static_cast<int>(w5500_hw_status));
            Serial.print(")");
        }
        Serial.println();
    } else if (Ethernet.linkStatus() == LinkOFF) {
        print_link_status(false);
    } else {
        char payload[1024];
        float dummy_alt = 100.0f + static_cast<float>(packet_seq % 100U);
        int len = snprintf(
            payload,
            sizeof(payload),
            R"({"type": "data", "value": {)"
            R"("barometer_altitude": %.2f, )"
            R"("latitude": 40.11060, )"
            R"("longitude": -88.20730, )"
            R"("altitude": 230, )"
            R"("battery_voltage": 7.80, )"
            R"("FSM_State": 1, )"
            R"("frequency": 433.00, )"
            R"("RSSI": -45.00, )"
            R"("sat_count": 8, )"
            R"("serial": 1, )"
            R"("seq": %lu, )"
            R"("err_flags": 0)"
            "}}\n",
            dummy_alt,
            static_cast<unsigned long>(packet_seq));

        if (len <= 0 || static_cast<size_t>(len) >= sizeof(payload)) {
            Serial.println("[W5500] FAIL: snprintf payload truncated or error");
        } else {
            int began = udp.beginPacket(LAPTOP_IP, UDP_PORT);
            size_t written = udp.write(
                reinterpret_cast<const uint8_t*>(payload),
                static_cast<size_t>(len));
            int sent = udp.endPacket();

            if (began == 1 && written == static_cast<size_t>(len) && sent == 1) {
                Serial.print("[W5500] TX SENT seq=");
                Serial.print(packet_seq);
                Serial.print(" bytes=");
                Serial.print(len);
                Serial.print(" -> ");
                Serial.print(LAPTOP_IP);
                Serial.print(":");
                Serial.println(UDP_PORT);
            } else {
                Serial.print("[W5500] TX FAIL seq=");
                Serial.print(packet_seq);
                Serial.print(" (begin=");
                Serial.print(began);
                Serial.print(" written=");
                Serial.print(written);
                Serial.print("/");
                Serial.print(len);
                Serial.print(" end=");
                Serial.print(sent);
                Serial.println("; check subnet/ARP/laptop IP)");
            }
            packet_seq++;
        }
    }
#endif

    delay(1000);
}
