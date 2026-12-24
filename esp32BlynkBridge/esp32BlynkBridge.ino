#define BLYNK_TEMPLATE_ID   "YOUR_TEMPLATE_ID"
#define BLYNK_TEMPLATE_NAME "LFR Master"
#define BLYNK_AUTH_TOKEN    "YOUR_AUTH_TOKEN"

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>

char ssid[] = "YOUR_WIFI_SSID";
char pass[] = "YOUR_WIFI_PASS";

float kp, ki, kd;
int baseSpeed;
bool synced = false;
char latest[64];
BlynkTimer timer;

// Drain the full UART stream. Send just the latest sample on each Blynk tick.
void receiveLine(const char *line) {
  if (strncmp(line, "CFG,", 4) == 0) {
    float p, i, d;
    int speed;
    if (sscanf(line, "CFG,%f,%f,%f,%d", &p, &i, &d, &speed) == 4) {
      kp = p;
      ki = i;
      kd = d;
      baseSpeed = speed;
      synced = true;
    }
  } else {
    strcpy(latest, line); // Both buffers have the same capacity.
  }
}

void handleTelemetry() {
  if (!latest[0]) return;
  float error;
  int sensor, left, right, base;
  if (sscanf(latest, "%f,%d,%d,%d,%d", &error, &sensor, &left, &right, &base) == 5) {
    Blynk.virtualWrite(V0, error);
    Blynk.virtualWrite(V5, sensor);
    Blynk.virtualWrite(V2, left);
    Blynk.virtualWrite(V3, right);
  }
  latest[0] = 0;
}

void setup() {
  Serial2.begin(9600, SERIAL_8N1, 16, 17);
  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);
  timer.setInterval(500L, handleTelemetry);
}

void loop() {
  Blynk.run();
  timer.run();
  static char line[sizeof(latest)];
  static size_t used = 0;
  static bool discard = false;
  while (Serial2.available()) {
    char c = Serial2.read();
    if (c == '\n') {
      line[used] = 0;
      if (used && !discard) receiveLine(line);
      used = 0;
      discard = false;
    } else if (c != '\r') {
      if (used < sizeof(line) - 1 && c) line[used++] = c;
      else discard = true;
    }
  }
}

// Wait for CFG so moving one slider cannot zero the other parameters.
void sendToUno() {
  if (synced) Serial2.printf("P%.3f,I%.3f,D%.3f,S%d\n", kp, ki, kd, baseSpeed);
}
BLYNK_WRITE(V10) { kp = param.asFloat(); sendToUno(); }
BLYNK_WRITE(V11) { ki = param.asFloat(); sendToUno(); }
BLYNK_WRITE(V12) { kd = param.asFloat(); sendToUno(); }
BLYNK_WRITE(V13) { baseSpeed = param.asInt(); sendToUno(); }
