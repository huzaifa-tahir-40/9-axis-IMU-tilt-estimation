#include "mqtt_link.h"

#include <WiFi.h>
#include <PubSubClient.h>

static WiFiClient wifi;
static PubSubClient mqtt(wifi);

void startLink() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                                // radio always on: no pauses of 100 ms and more
  WiFi.begin(WIFI_NAME, WIFI_PASSWORD);
  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
}

void keepLink() {
  static bool wifiWas = false;
  static uint32_t lastTry = 0;

  bool wifiNow = WiFi.status() == WL_CONNECTED;
  if (wifiNow != wifiWas) {
    wifiWas = wifiNow;
    if (wifiNow) Serial.printf("Wi-Fi: connected to %s, this board is %s\n", WIFI_NAME, WiFi.localIP().toString().c_str());
    else Serial.println("Wi-Fi: connection lost");
  }
  if (!wifiNow) return;
  if (mqtt.connected()) { mqtt.loop(); return; }

  // No broker. One try can take a few seconds while the broker does not answer.
  if (lastTry != 0 && millis() - lastTry < 5000) return;
  lastTry = millis();
  if (mqtt.connect("esp32-imu-ekf")) {
    wifi.setNoDelay(true);                             // send every message at once, do not collect several
    Serial.printf("MQTT: connected to %s:%d\n", MQTT_BROKER, MQTT_PORT);
  } else {
    Serial.printf("MQTT: no broker at %s:%d (is Mosquitto running there?)\n", MQTT_BROKER, MQTT_PORT);
  }
}

bool publish(const char* topic, const char* message) {
  return mqtt.connected() && mqtt.publish(topic, message);
}

const char* linkState() {
  if (mqtt.connected()) return "MQTT connected";
  return WiFi.status() == WL_CONNECTED ? "no broker" : "no Wi-Fi";
}
