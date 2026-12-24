// Select the ESP32 or ESP8266 board in the IDE. Both use the same AP protocol.
#if defined(ESP8266)
#include <ESP8266WiFi.h>
#include <ESPAsyncTCP.h>
#include <SoftwareSerial.h>
SoftwareSerial robot(14, 12);  // RX D5, TX D6
#elif defined(ESP32)
#include <WiFi.h>
#include <AsyncTCP.h>
HardwareSerial &robot = Serial2;
// Original WROOM wiring. Do not also run a USB serial console on these pins.
constexpr int robotRX = 3, robotTX = 1;
#else
#error "Choose ESP32 WROOM or ESP8266 NodeMCU"
#endif
#include <ESPAsyncWebServer.h>

const char *ssid = "LFR_Master_AP";
const char *password = "12345678";  // Change before use on your board.
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

void onEvent(AsyncWebSocket *, AsyncWebSocketClient *, AwsEventType type,
             void *arg, uint8_t *data, size_t len) {
  if (type != WS_EVT_DATA || !len || len > 48) return;
  AwsFrameInfo *frame = static_cast<AwsFrameInfo *>(arg);
  if (!frame->final || frame->index || frame->len != len || frame->opcode != WS_TEXT) return;

  // Forward one bounded line. The Uno validates the complete tuning command.
  if (data[len - 1] == '\n') --len;
  if (len && data[len - 1] == '\r') --len;
  if (!len || data[0] != 'P' || len > 46) return;
  char command[48];
  for (size_t i = 0; i < len; ++i) {
    if (data[i] < ' ' || data[i] > '~') return;
    command[i] = char(data[i]);
  }
  command[len++] = '\n';
  command[len] = 0;
  robot.print(command);
}

void setup() {
#if defined(ESP8266)
  robot.begin(9600);
#else
  robot.begin(9600, SERIAL_8N1, robotRX, robotTX);
#endif
  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, password);
#if defined(ESP32)
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
#endif
  ws.onEvent(onEvent);
  server.addHandler(&ws);
  server.begin();
}

void loop() {
  static char line[64];
  static size_t used = 0;
  static bool discard = false;
  while (robot.available()) {
    char c = robot.read();
    if (c == '\n') {
      if (used && !discard && ws.count()) {
        line[used] = 0;
        ws.textAll(line);
      }
      used = 0;
      discard = false;
    } else if (c != '\r') {
      if (used < sizeof(line) - 1 && c) line[used++] = c;
      else discard = true;
    }
  }
  ws.cleanupClients();
  delay(1);
}
