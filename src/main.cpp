#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <MQTT.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_SHT31.h>
#include <node_config.h>

#define SHT31_ADDRESS 0x44
#define SDA_PIN 21
#define SCL_PIN 22
#define MQ2_PIN 36

const unsigned long SENSOR_INTERVAL = 2000;
const unsigned long MQ2_SAMPLE_INTERVAL = 100;
const unsigned long HEARTBEAT_INTERVAL = 2000;
const unsigned long WIFI_RETRY_INTERVAL = 10000;
const unsigned long MQTT_RETRY_INTERVAL = 5000;
const unsigned long SENSOR_RETRY_INTERVAL = 10000;

Adafruit_SHT31 sht31 = Adafruit_SHT31();

WiFiClient network;
MQTTClient mqtt(512);

unsigned long lastSensorTime = 0;
unsigned long lastMQ2SampleTime = 0;
unsigned long lastHeartbeatTime = 0;
unsigned long lastWiFiTry = 0;
unsigned long lastMQTTTry = 0;
unsigned long lastSensorTry = 0;

uint32_t telemetrySequence = 0;

char bootId[16] = {0};

bool sht31Ready = false;

// Continuous ADC_11db sampling (0 - 3.3V range) in 2-second window
// to capture fast gas bursts without missing between 2s telemetry publishes.
const uint8_t MQ2_BURST_SAMPLES = 4;

float mq2WindowSumV = 0.0f;
float mq2WindowMinV = 99.0f;
float mq2WindowPeakV = 0.0f;
uint16_t mq2WindowLastRaw = 0;
uint16_t mq2WindowCount = 0;

float readMQ2SampleVoltage()
{
  uint32_t sumMv = 0;
  for (uint8_t i = 0; i < MQ2_BURST_SAMPLES; i++)
  {
    sumMv += analogReadMilliVolts(MQ2_PIN);
    delay(1);
  }
  mq2WindowLastRaw = analogRead(MQ2_PIN);
  return (static_cast<float>(sumMv) / MQ2_BURST_SAMPLES) / 1000.0f;
}

void sampleMQ2Window()
{
  float v = readMQ2SampleVoltage();
  mq2WindowSumV += v;
  if (v < mq2WindowMinV)
    mq2WindowMinV = v;
  if (v > mq2WindowPeakV)
    mq2WindowPeakV = v;
  mq2WindowCount++;
}

void consumeMQ2Window(float &reportV, float &avgV, float &minV, float &peakV, uint16_t &count)
{
  if (mq2WindowCount == 0)
  {
    sampleMQ2Window();
  }

  count = mq2WindowCount;
  avgV = mq2WindowSumV / static_cast<float>(count);
  minV = mq2WindowMinV;
  peakV = mq2WindowPeakV;

  // Report peak when a rapid gas puff occurred during the 2s window;
  // otherwise report the smooth multi-sample average.
  reportV = (peakV - avgV >= 0.05f) ? peakV : avgV;

  mq2WindowSumV = 0.0f;
  mq2WindowMinV = 99.0f;
  mq2WindowPeakV = 0.0f;
  mq2WindowCount = 0;
}

// WIFI CONNECTION
void maintainWiFi()
{
  if (WiFi.status() == WL_CONNECTED)
  {
    return;
  }

  unsigned long now = millis();

  if (now - lastWiFiTry >= WIFI_RETRY_INTERVAL)
  {
    lastWiFiTry = now;

    Serial.println("[WIFI] Reconnecting...");

    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
}

// MQTT CONNECTION
void maintainMQTT()
{
  if (WiFi.status() != WL_CONNECTED)
  {
    return;
  }

  if (mqtt.connected())
  {
    return;
  }

  unsigned long now = millis();

  if (now - lastMQTTTry < MQTT_RETRY_INTERVAL)
  {
    return;
  }

  lastMQTTTry = now;

  Serial.println("[MQTT] Connecting...");

  bool connected = false;

  if (strlen(MQTT_USER) > 0)
  {
    connected = mqtt.connect(
        MQTT_CLIENT_ID,
        MQTT_USER,
        MQTT_PASSWORD);
  }
  else
  {
    connected = mqtt.connect(MQTT_CLIENT_ID);
  }

  if (connected)
  {
    Serial.println("[MQTT] Connected!");

    bool published = mqtt.publish(
        MQTT_STATUS_TOPIC,
        "online",
        true,
        1);

    if (published)
    {
      Serial.println("[STATUS] ONLINE published");
    }
    else
    {
      Serial.println("[STATUS] Publish failed");
    }
  }
  else
  {
    Serial.printf(
        "[MQTT] Connection failed: %d\n",
        (int)mqtt.lastError());
  }
}

// SHT31 SENSOR HEALTH
void maintainSHT31()
{
  if (sht31Ready)
  {
    return;
  }

  unsigned long now = millis();

  if (now - lastSensorTry >= SENSOR_RETRY_INTERVAL)
  {
    lastSensorTry = now;

    Serial.println("[SHT31] Initializing...");

    sht31Ready = sht31.begin(SHT31_ADDRESS);

    if (sht31Ready)
    {
      Serial.println("[SHT31] Sensor ready");
    }
    else
    {
      Serial.println("[SHT31] Sensor unavailable");
    }
  }
}

// READ AND PUBLISH TELEMETRY
void publishTelemetry()
{
  float mq2Voltage = 0.0f;
  float mq2Avg = 0.0f;
  float mq2Min = 0.0f;
  float mq2Peak = 0.0f;
  uint16_t mq2Samples = 0;
  consumeMQ2Window(mq2Voltage, mq2Avg, mq2Min, mq2Peak, mq2Samples);

  if (!sht31Ready)
  {
    Serial.printf(
        "[SENSOR] SHT31 unavailable | MQ2: %.3f V (avg=%.3f min=%.3f peak=%.3f n=%u)\n",
        mq2Voltage,
        mq2Avg,
        mq2Min,
        mq2Peak,
        (unsigned)mq2Samples);
    return;
  }

  float temperature = sht31.readTemperature();
  float humidity = sht31.readHumidity();

  if (
      !isfinite(temperature) ||
      !isfinite(humidity) ||
      temperature < -40.0f ||
      temperature > 125.0f ||
      humidity < 0.0f ||
      humidity > 100.0f)
  {
    sht31Ready = false;

    Serial.printf(
        "[SENSOR] Invalid SHT31 reading | MQ2: %.3f V (avg=%.3f peak=%.3f)\n",
        mq2Voltage,
        mq2Avg,
        mq2Peak);
    return;
  }

  telemetrySequence++;

  char payload[320];

  int written = snprintf(
      payload,
      sizeof(payload),
      "{"
      "\"node_id\":\"%s\","
      "\"schema_version\":2,"
      "\"boot_id\":\"%s\","
      "\"seq\":%lu,"
      "\"uptime_ms\":%lu,"
      "\"temperature\":%.2f,"
      "\"humidity\":%.2f,"
      "\"mq2_voltage\":%.3f,"
      "\"sensor_status\":\"OK\""
      "}",
      NODE_ID,
      bootId,
      (unsigned long)telemetrySequence,
      (unsigned long)millis(),
      temperature,
      humidity,
      mq2Voltage);

  if (written < 0 ||
      written >= (int)sizeof(payload))
  {
    Serial.println("[MQTT] Telemetry payload too large");
    return;
  }

  Serial.printf(
      "[SENSOR] Temp: %.2f C | Hum: %.2f %% | MQ2: %.3f V (raw=%u avg=%.3f min=%.3f peak=%.3f n=%u)\n",
      temperature,
      humidity,
      mq2Voltage,
      (unsigned)mq2WindowLastRaw,
      mq2Avg,
      mq2Min,
      mq2Peak,
      (unsigned)mq2Samples);

  if (!mqtt.connected())
  {
    Serial.println("[MQTT] Telemetry skipped: offline");
    return;
  }

  bool published = mqtt.publish(
      MQTT_TELEMETRY_TOPIC,
      payload,
      false,
      0);

  if (published)
  {
    Serial.printf(
        "[TELEMETRY] Published seq=%lu\n",
        (unsigned long)telemetrySequence);
  }
  else
  {
    Serial.println("[TELEMETRY] Publish failed");
  }
}

// HEARTBEAT
void publishHeartbeat()
{
  if (!mqtt.connected())
  {
    return;
  }

  char payload[256];

  int written = snprintf(
      payload,
      sizeof(payload),
      "{"
      "\"node_id\":\"%s\","
      "\"uptime_ms\":%lu,"
      "\"wifi_rssi\":%ld,"
      "\"sht31_ok\":%s,"
      "\"mqtt_connected\":true"
      "}",
      NODE_ID,
      (unsigned long)millis(),
      (long)WiFi.RSSI(),
      sht31Ready ? "true" : "false");

  if (written < 0 ||
      written >= (int)sizeof(payload))
  {
    Serial.println("[HEARTBEAT] Payload too large");
    return;
  }

  bool published = mqtt.publish(
      MQTT_HEARTBEAT_TOPIC,
      payload,
      false,
      0);

  if (published)
  {
    Serial.println("[HEARTBEAT] Published");
  }
  else
  {
    Serial.println("[HEARTBEAT] Publish failed");
  }
}

// SETUP
void setup()
{
  Serial.begin(115200);

  Wire.begin(SDA_PIN, SCL_PIN);

  pinMode(MQ2_PIN, INPUT);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  snprintf(
      bootId,
      sizeof(bootId),
      "%08lx",
      (unsigned long)esp_random());

  Serial.println("FIRE SCOUT ESP32 FIRMWARE V2.2");

  sht31Ready = sht31.begin(SHT31_ADDRESS);

  if (sht31Ready)
  {
    Serial.println("[SHT31] Found");
  }
  else
  {
    Serial.println("[SHT31] Not found");
  }

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  lastWiFiTry = millis();
  lastSensorTry = millis();

  mqtt.begin(MQTT_HOST, MQTT_PORT, network);

  mqtt.setKeepAlive(10);

  mqtt.setWill(
      MQTT_STATUS_TOPIC,
      "offline",
      true,
      1);

  Serial.println("[SYSTEM] Setup complete");
}

// MAIN LOOP
void loop()
{
  maintainWiFi();
  maintainMQTT();
  maintainSHT31();

  if (mqtt.connected())
  {
    mqtt.loop();
  }

  unsigned long now = millis();

  if (now - lastMQ2SampleTime >= MQ2_SAMPLE_INTERVAL)
  {
    lastMQ2SampleTime = now;
    sampleMQ2Window();
  }

  if (now - lastSensorTime >= SENSOR_INTERVAL)
  {
    lastSensorTime = now;
    publishTelemetry();
  }

  if (now - lastHeartbeatTime >= HEARTBEAT_INTERVAL)
  {
    lastHeartbeatTime = now;
    publishHeartbeat();
  }
}