#include <DHT.h>
#include <math.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#define DHT_PIN 5      // GPIO5 (D1 on NodeMCU/D1 mini per PDF; change to 4 for D2)
#define DHT_TYPE DHT22

static const unsigned long SAMPLE_INTERVAL_MS = 2500UL;
static const unsigned long MAX_SAMPLE_AGE_MS  = 5000UL;
static const size_t RX_BUF_SIZE = 64;

DHT dht(DHT_PIN, DHT_TYPE);

char rxBuf[RX_BUF_SIZE];
size_t rxLen = 0;
bool rxOverflow = false;

bool firstPoll = true;
bool hasValid = false;
float tempC = NAN;
float humidityPct = NAN;

unsigned long lastAttemptMs = 0;
unsigned long lastValidMs = 0;
unsigned long sampleSeq = 0;
unsigned long dhtOkCount = 0;
unsigned long dhtErrCount = 0;
unsigned long crcErrCount = 0;

uint8_t crc8(const char* data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint8_t)data[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

void sendFrame(const char* payload) {
  uint8_t crc = crc8(payload, strlen(payload));
  char frame[140];
  snprintf(frame, sizeof(frame), "%s*%02X", payload, crc);
  Serial.println(frame);
}

void sendError(const char* id, const char* reason) {
  char payload[128];
  snprintf(payload, sizeof(payload), "ERROR,%s,%s,%lu,%lu,%lu",
           id, reason, dhtErrCount, crcErrCount, millis() / 1000UL);
  sendFrame(payload);
}

bool verifyAndStripCrc(char* line) {
  char* star = strrchr(line, '*');
  if (!star || star[1] == '\0' || star[2] == '\0' || star[3] != '\0') {
    return false;
  }
  int hi = hexVal(star[1]);
  int lo = hexVal(star[2]);
  if (hi < 0 || lo < 0) return false;

  uint8_t expected = (uint8_t)((hi << 4) | lo);
  uint8_t actual = crc8(line, (size_t)(star - line));
  if (expected != actual) return false;

  *star = '\0';
  return true;
}

void handleLine(char* line) {
  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == ' ' || line[len - 1] == '\t')) {
    line[--len] = '\0';
  }
  if (len == 0) return;

  if (!verifyAndStripCrc(line)) {
    crcErrCount++;
    sendError("0", "CRC_MISMATCH");
    return;
  }

  if (strncmp(line, "READ,", 5) != 0) {
    sendError("0", "UNKNOWN_CMD");
    return;
  }

  const char* id = line + 5;
  size_t idLen = strlen(id);
  if (idLen == 0 || idLen > 12) {
    sendError("0", "BAD_ID");
    return;
  }
  for (size_t i = 0; i < idLen; i++) {
    if (!isdigit((unsigned char)id[i])) {
      sendError("0", "BAD_ID");
      return;
    }
  }

  unsigned long ageMs = hasValid ? (millis() - lastValidMs) : (MAX_SAMPLE_AGE_MS + 1UL);
  if (!hasValid || ageMs > MAX_SAMPLE_AGE_MS) {
    sendError(id, "SENSOR_INVALID");
    return;
  }

  char payload[128];
  snprintf(payload, sizeof(payload),
           "DATA,%s,%lu,%.2f,%.2f,%lu,%lu,%lu,%lu,%lu,%lu",
           id, sampleSeq, tempC, humidityPct, ageMs,
           dhtOkCount, dhtErrCount, crcErrCount,
           (unsigned long)ESP.getFreeHeap(), millis() / 1000UL);
  sendFrame(payload);
}

void setup() {
  Serial.begin(115200);
  dht.begin();
  delay(1500);
}

void loop() {
  unsigned long now = millis();
  if (firstPoll || (now - lastAttemptMs >= SAMPLE_INTERVAL_MS)) {
    firstPoll = false;
    lastAttemptMs = now;
    float h = dht.readHumidity();
    float t = dht.readTemperature();
    if (!isnan(h) && !isnan(t)) {
      tempC = t;
      humidityPct = h;
      hasValid = true;
      lastValidMs = millis();
      sampleSeq++;
      dhtOkCount++;
    } else {
      dhtErrCount++;
    }
  }

  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      if (rxOverflow) {
        sendError("0", "OVERFLOW");
      } else {
        rxBuf[rxLen] = '\0';
        handleLine(rxBuf);
      }
      rxLen = 0;
      rxOverflow = false;
    } else if (c != '\r') {
      if (!rxOverflow) {
        if (rxLen < RX_BUF_SIZE - 1) rxBuf[rxLen++] = c;
        else rxOverflow = true;
      }
    }
    yield();
  }
  delay(1);
}