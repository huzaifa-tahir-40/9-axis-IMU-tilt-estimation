// Wi-Fi and MQTT: the connection from the board to the broker.
#ifndef MQTT_LINK_H
#define MQTT_LINK_H

#include <Arduino.h>

// Your network. The ESP32 needs a 2.4 GHz Wi-Fi.
#define WIFI_NAME     "Hubspot"
#define WIFI_PASSWORD "huzaifatahir40H1123"
#define MQTT_BROKER   "10.96.165.135"      // address of the computer that runs the broker (see: ipconfig)
#define MQTT_PORT     1883

// Call once in setup(): starts connecting to the Wi-Fi.
void startLink();

// Call in every loop(): keeps the connection alive. Wi-Fi reconnects by itself;
// the broker is tried every 5 seconds. What happens is reported on Serial.
void keepLink();

// Sends one message. false if there is no connection to the broker right now.
bool publish(const char* topic, const char* message);

// "MQTT connected", "no broker" or "no Wi-Fi".
const char* linkState();

#endif
