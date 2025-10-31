#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <PubSubClient.h>

#include "secrets.h"

#define LED_PIN 2

// Globals for orientation tracking
float pitch = 0, roll = 0, yaw = 0;
unsigned long lastTime = 0;

// Gyro bias calibration and sensitivity tuning
float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;
// Set sensitivity to neutral (1.0). Increase only if you need amplification.
const float sensitivityGain = 1.0f;
// Slightly higher accelWeight helps correct gyro drift faster (reduces roll drift)
const float accelWeight = 0.12f;
// Dead-zone to ignore tiny angle noise (degrees)
const float angleDeadZone = 0.6f;
// Gyro threshold for yaw integration (deg/s) to avoid integrating noise
const float gyroYawThreshold = 0.6f;

Adafruit_MPU6050 mpu;
WiFiClientSecure espClient; 
PubSubClient client(espClient);

const char* mqtt_server = "mqtt.ably.io";
const int mqtt_port = 8883;
String mqtt_client_id;
const char* mqtt_username = ABLY_MQTT_USERNAME; // from include/secrets.h
const char* mqtt_password = ABLY_MQTT_PASSWORD; // from include/secrets.h

void setup_wifi() {
  delay(10);
  Serial.println();
  Serial.print("Connecting to ");
  Serial.println(ssid);

  WiFi.begin(ssid, password);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("");
  Serial.println("WiFi connected.");
  Serial.println("IP address: ");
  Serial.println(WiFi.localIP());
}

void reconnect() {
  while (!client.connected()) {
    Serial.print("Attempting MQTT connection...");
    if (client.connect(mqtt_client_id.c_str(), mqtt_username, mqtt_password)) {
      Serial.println("connected");
    } else {
      Serial.print("failed, rc=");
      Serial.print(client.state());
      Serial.println(" try again in 5 seconds");
      delay(5000);
    }
  }
}

void setup() {
  Serial.begin(9600);
  pinMode(LED_PIN, OUTPUT);

  setup_wifi();
  // Set up time via NTP so TLS cert validation works
  configTime(0, 0, "pool.ntp.org", "time.google.com");

  // For quick testing only: skip certificate verification. Replace with
  // espClient.setCACert(root_ca_pem) in production.
  espClient.setInsecure();

  // Build a unique client id from MAC
  mqtt_client_id = String("esp32-") + WiFi.macAddress();

  client.setServer(mqtt_server, mqtt_port);

  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050 chip");
    while (1) {
      delay(10);
    }
  }
  Serial.println("MPU6050 Found!");

  // Use smaller ranges for higher resolution (more sensitive to small motions)
  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);    // increase accel sensitivity
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);         // increase gyro sensitivity
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);      // keep reasonable bandwidth

  // Short gyro bias calibration at startup
  Serial.println("Calibrating gyro bias...");
  float sumGX = 0, sumGY = 0, sumGZ = 0;
  const int calSamples = 200;
  for (int i = 0; i < calSamples; ++i) {
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);
    sumGX += g.gyro.x;
    sumGY += g.gyro.y;
    sumGZ += g.gyro.z;
    delay(5);
  }
  gyroBiasX = sumGX / calSamples;
  gyroBiasY = sumGY / calSamples;
  gyroBiasZ = sumGZ / calSamples;
  Serial.print("gyroBias: ");
  Serial.print(gyroBiasX); Serial.print(", ");
  Serial.print(gyroBiasY); Serial.print(", ");
  Serial.println(gyroBiasZ);

  // initialize timing
  lastTime = millis();
}

void loop() {
  if (!client.connected()) {
    reconnect();
  }
  client.loop();

  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  // Calculate delta time (in seconds)
  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0f;
  if (dt <= 0) dt = 0.001f; // guard
  lastTime = now;

  // Complementary filter for pitch/roll (simple, no magnetometer for yaw)
  float accelPitch = atan2(-a.acceleration.x, sqrt(a.acceleration.y * a.acceleration.y + a.acceleration.z * a.acceleration.z)) * 180.0 / PI;
  float accelRoll = atan2(a.acceleration.y, a.acceleration.z) * 180.0 / PI;

  // subtract gyro biases measured at startup
  float gx = g.gyro.x - gyroBiasX;
  float gy = g.gyro.y - gyroBiasY;
  float gz = g.gyro.z - gyroBiasZ;

  // fuse gyro + accel with adjustable accel weight
  pitch = (1.0f - accelWeight) * (pitch + gy * dt) + accelWeight * accelPitch;
  roll  = (1.0f - accelWeight) * (roll  + gx * dt) + accelWeight * accelRoll;
  yaw  += gz * dt;  // yaw still integrates (will drift without magnetometer)

  // optional sensitivity amplification for small motions (tune or remove)
  pitch *= sensitivityGain;
  roll  *= sensitivityGain;

  // apply dead-zone to remove tiny jitter
  if (fabs(pitch) < angleDeadZone) pitch = 0;
  if (fabs(roll)  < angleDeadZone) roll  = 0;

  // only integrate yaw when gyro rate is above threshold to avoid drift from noise
  if (fabs(gz) < gyroYawThreshold) {
    // ignore tiny yaw rates
  } else {
    yaw += gz * dt;
  }

  // Build JSON payload with orientation (no timestamp or device)
  char payload[128];
  snprintf(payload, sizeof(payload),
           "{\"pitch\":%.2f,\"roll\":%.2f,\"yaw\":%.2f}",
           pitch, roll, yaw);

  Serial.println(payload);
  bool ok = client.publish("channel1", payload);
  Serial.print("publish result: ");
  Serial.println(ok ? "OK" : "FAILED");
  if (!ok) {
    Serial.print("client state: ");
    Serial.println(client.state());
  }

  delay(100);  // faster for smoother control
}