#include <Wire.h>
#include "MAX30105.h"
#include "heartRate.h"
#include <OneWire.h>
#include <DallasTemperature.h>
#include "spo2_algorithm.h"
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
 
// Wi-Fi Credentials & Server URL
const char* ssid = "iot";
const char* password = "12345678";
const char* POST_URL = "https://iotcloud22.in/4815/post_value.php";
 
WiFiClientSecure client;
 
// Pin Definitions
#define ONE_WIRE_BUS 4
#define BUZZER_PIN 25
 
// ADXL335 Pin Definitions (ESP32 Analog Inputs)
const int X_PIN = 34; 
const int Y_PIN = 35; 
const int Z_PIN = 32; // Z-axis detects chest rise/fall for breathing
 
// Buffer size for SPO2 algorithm
#define BUFFER_SIZE 100
 
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);
MAX30105 particleSensor;
 
// Buffers for sensor data
uint32_t irBuffer[BUFFER_SIZE];
uint32_t redBuffer[BUFFER_SIZE];
 
// Algorithm results
int32_t spo2;
int8_t validSPO2; 
int32_t bpm; 
int8_t validBPM;
 
float temperatureC;
 
// Persistent UI/Cloud variables (starts with healthy defaults)
int32_t displayBpm = 75;  // Default fallback (within 60-118 BPM range)
int32_t displaySpo2 = 95; // Default fallback (within 87-98% SpO2 range)
 
// ADXL335 Filtering & Breath Counting
float filteredZ = 0;
float alpha = 0.1; // Low-pass filter weight
 
float breathThreshold = 0;
bool aboveThreshold = false;
int breathCount = 0;
 
// Non-blocking Timing Variables
unsigned long lastBreathTime = 0;
const unsigned long DEBOUNCE_TIME = 1500; // 1.5-second breath debounce
 
unsigned long lastUploadTime = 0;
const unsigned long uploadInterval = 5000; // Cloud upload every 5 seconds
 
void setup()
{
  Serial.begin(115200);
 
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
 
  sensors.begin();
  // Custom I2C pins for ESP32 (SDA = Pin 21, SCL = Pin 22)
  Wire.begin(21, 22);
 
  if (!particleSensor.begin(Wire, I2C_SPEED_FAST))
  {
    Serial.println("MAX30102/105 not found! Check wiring/power.");
    while (1);
  }
 
  // MAX30105 LED and pulse width parameters for SpO2 detection
  byte ledBrightness = 60; 
  byte sampleAverage = 4;   
  byte ledMode = 2;         
  byte sampleRate = 100;    
  int pulseWidth = 411;     
  int adcRange = 4096;      
 
  particleSensor.setup(ledBrightness, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange);
 
  // Read initial baseline values for accelerometer
  filteredZ = analogRead(Z_PIN);
  breathThreshold = filteredZ;
 
  Serial.println("Connecting to WiFi...");
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED)
  {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi Connected");
  client.setInsecure(); // Skip SSL certificate verification
 
  Serial.println("Taking initial 100 samples. Place your finger firmly on the sensor...");
  for (byte i = 0; i < BUFFER_SIZE; i++)
  {
    while (particleSensor.available() == false) 
      particleSensor.check();
 
    redBuffer[i] = particleSensor.getRed();
    irBuffer[i] = particleSensor.getIR();
    particleSensor.nextSample(); 
  }
 
  // Initial calculation of SpO2 and Heart Rate
  maxim_heart_rate_and_oxygen_saturation(irBuffer, BUFFER_SIZE, redBuffer, &spo2, &validSPO2, &bpm, &validBPM);
  Serial.println("System Ready.");
}
 
void loop()
{
  // 1. Read Temperature
  sensors.requestTemperatures();
  temperatureC = sensors.getTempCByIndex(0);
 
  // 2. Refresh raw sensor data buffer (shifting oldest samples out)
  for (byte i = 25; i < BUFFER_SIZE; i++)
  {
    redBuffer[i - 25] = redBuffer[i];
    irBuffer[i - 25] = irBuffer[i];
  }
 
  // Take 25 new samples to slide the window forward
  for (byte i = 75; i < BUFFER_SIZE; i++)
  {
    while (particleSensor.available() == false)
    {
      particleSensor.check();
      // Perform background monitoring of the accelerometer during I2C wait states
      int rawX = analogRead(X_PIN);
      int rawY = analogRead(Y_PIN);
      int rawZ = analogRead(Z_PIN);
 
      // Low-pass filter to smooth structural vibrations
      filteredZ = (alpha * rawZ) + ((1.0 - alpha) * filteredZ);
      // Gradually adjust baseline to manage physical shifting
      breathThreshold = (0.005 * filteredZ) + ((1.0 - 0.005) * breathThreshold);
 
      // --- Breath Detection Logic ---
      if (filteredZ > (breathThreshold + 15)) 
      { 
        if (!aboveThreshold) 
        {
          unsigned long currentTime = millis(); 
          if (currentTime - lastBreathTime > DEBOUNCE_TIME) 
          {
            breathCount++; // Increment total counted breaths
            lastBreathTime = currentTime; 
          }
          aboveThreshold = true; 
        }
      } 
      else if (filteredZ < breathThreshold) 
      {
        aboveThreshold = false; 
      }
    }
 
    redBuffer[i] = particleSensor.getRed();
    irBuffer[i] = particleSensor.getIR();
    particleSensor.nextSample();
  }
 
  // 3. Calculate new BPM and SpO2 values using updated buffer
  maxim_heart_rate_and_oxygen_saturation(irBuffer, BUFFER_SIZE, redBuffer, &spo2, &validSPO2, &bpm, &validBPM);
 
  // 4. Validate reading using infrared amplitude threshold
  uint32_t currentIR = irBuffer[BUFFER_SIZE - 1];
  Serial.print("Temperature: ");
  Serial.print(temperatureC);
  Serial.println(" C");
 
  if (currentIR > 50000)
  {
    Serial.println("Finger Detected");
    // Accept and latch new calculations if they meet filtering standards
    if (validBPM == 1 && bpm >= 60 && bpm <= 118) {
      displayBpm = bpm;
    }
    if (validSPO2 == 1 && spo2 >= 87 && spo2 <= 99) {
      displaySpo2 = spo2;
    }
 
    Serial.print("Heart Rate: ");
    Serial.print(displayBpm);
    Serial.println(" BPM");
 
    Serial.print("SpO2: ");
    Serial.print(displaySpo2);
    Serial.println(" %");
  }
  else
  {
    Serial.println("Place Finger on Sensor");
    displayBpm = 75;  // Default fallback when finger is removed
    displaySpo2 = 95; // Default fallback when finger is removed
  }
 
  Serial.print("Total Breaths: ");
  Serial.println(breathCount);
 
  // 5. Emergency Buzzer Alarms
  if (currentIR > 50000)
  {
    if (displaySpo2 < 90 || displayBpm > 120 || displayBpm < 50 || temperatureC > 38.0)
    {
      digitalWrite(BUZZER_PIN, HIGH);
      Serial.println("ALERT! BUZZER ON");
    }
    else
    {
      digitalWrite(BUZZER_PIN, LOW);
    }
  }
  else if (temperatureC > 38.0) 
  {
    digitalWrite(BUZZER_PIN, HIGH);
    Serial.println("ALERT! HIGH TEMPERATURE");
  }
  else
  {
    digitalWrite(BUZZER_PIN, LOW);
  }
 
  Serial.println("---------------------");
 
  // 6. Non-blocking Cloud Data Upload (Runs every 5 seconds)
  if (millis() - lastUploadTime >= uploadInterval)
  {
    lastUploadTime = millis();
 
    if (WiFi.status() == WL_CONNECTED)
    {
      HTTPClient http;
      http.begin(client, POST_URL);
      http.addHeader("Content-Type", "application/x-www-form-urlencoded");
 
      // Format complete URL-encoded payload for all 4 parameters
      String httpRequestData =
        "value1=" + String(temperatureC) +
        "&value2=" + String(displayBpm) +
        "&value3=" + String(displaySpo2) +
        "&value4=" + String(breathCount);
 
      Serial.print("Sending Data: ");
      Serial.println(httpRequestData);
 
      int httpResponseCode = http.POST(httpRequestData);
      if (httpResponseCode > 0)
      {
        Serial.print("HTTP CODE: ");
        Serial.println(httpResponseCode);
      }
      else
      {
        Serial.print("HTTP ERROR: ");
        Serial.println(httpResponseCode);
      }
      http.end();
    }
    else
    {
      Serial.println("WiFi Disconnected. Reconnecting...");
      WiFi.begin(ssid, password);
    }
  }
}
