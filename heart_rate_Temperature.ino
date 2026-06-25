#include <Wire.h>
#include "MAX30105.h"
#include "heartRate.h"
#include <OneWire.h>
#include <DallasTemperature.h>
#include "spo2_algorithm.h"
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>#include <Wire.h>
#include "MAX30105.h"
#include "heartRate.h"
#include <OneWire.h>
#include <DallasTemperature.h>
#include "spo2_algorithm.h"
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>

const char* ssid = "iot";
const char* password = "12345678";
const char* POST_URL = "https://iotcloud22.in/4815/post_value.php";

WiFiClientSecure client;

#define ONE_WIRE_BUS 4
#define BUZZER_PIN 25

// ADXL335 Pin Definitions for ESP32
const int X_PIN = 34; 
const int Y_PIN = 35; 
const int Z_PIN = 32; // Z-axis detects up/down chest movement

// Buffer sizes required by the SPO2 algorithm
#define BUFFER_SIZE 100 

OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);

MAX30105 particleSensor;

uint32_t irBuffer[BUFFER_SIZE];
uint32_t redBuffer[BUFFER_SIZE]; 

int32_t spo2;
int8_t validSPO2; 
int32_t bpm; // Heart Rate BPM
int8_t validBPM; 

float temperatureC;

// Persistence variables to store and display values all the time
int32_t heartBeat = 78;  // Default fallback within 60-118
int32_t displaySpo2 = 94; // Default fallback within 87-98

// ADXL335 Data Filtering Variables
float filteredZ = 0;
float alpha = 0.1; // Low-pass filter smoothing factor

// ADXL335 Breath Counting Variables
float breathThreshold = 0;
bool aboveThreshold = false;
int breathCount = 0; // Stores total breath count

// ADXL335 Timing Variables
unsigned long lastBreathTime = 0;
const unsigned long DEBOUNCE_TIME = 1500; 

// Non-blocking timer variables for cloud upload
unsigned long lastUploadTime = 0;
const unsigned long uploadInterval = 5000; // Send data to server every 5 seconds

void setup()
{
  Serial.begin(115200);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  sensors.begin();
  Wire.begin(21, 22);

  if (!particleSensor.begin(Wire, I2C_SPEED_FAST))
  {
    Serial.println("MAX30102/105 not found! Check wiring/power.");
    while (1);
  }

  // Configure MAX30105 sensor settings
  byte ledBrightness = 60; 
  byte sampleAverage = 4;   
  byte ledMode = 2;         
  byte sampleRate = 100;    
  int pulseWidth = 411;     
  int adcRange = 4096;      

  particleSensor.setup(ledBrightness, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange);

  // Initialize ADXL335 values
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
  client.setInsecure(); // Skip SSL certificate validation

  Serial.println("Taking initial 100 samples. Place your finger firmly on the sensor...");
  for (byte i = 0 ; i < BUFFER_SIZE ; i++)
  {
    while (particleSensor.available() == false) 
      particleSensor.check(); 

    redBuffer[i] = particleSensor.getRed();
    irBuffer[i] = particleSensor.getIR();
    particleSensor.nextSample(); 
  }

  maxim_heart_rate_and_oxygen_saturation(irBuffer, BUFFER_SIZE, redBuffer, &spo2, &validSPO2, &bpm, &validBPM);
  
  Serial.println("System Ready.");
}

void loop()
{
  // 1. Read Temperature
  sensors.requestTemperatures();
  temperatureC = sensors.getTempCByIndex(0);

  // 2. Refresh the data buffer and process ADXL335 background monitoring
  for (byte i = 25; i < BUFFER_SIZE; i++)
  {
    redBuffer[i - 25] = redBuffer[i];
    irBuffer[i - 25] = irBuffer[i];
  }

  // Take 25 new samples to update the calculations
  for (byte i = 75; i < BUFFER_SIZE; i++)
  {
    while (particleSensor.available() == false)
    {
      particleSensor.check();
      
      // Keep tracking accelerometer values even while looping for I2C data
      int rawX = analogRead(X_PIN);
      int rawY = analogRead(Y_PIN);
      int rawZ = analogRead(Z_PIN);

      // Smooth out noisy vibrations
      filteredZ = (alpha * rawZ) + ((1.0 - alpha) * filteredZ);
      
      // Track long-term body position shifts
      breathThreshold = (0.005 * filteredZ) + ((1.0 - 0.005) * breathThreshold);

      // --- Breath Detection Logic ---
      if (filteredZ > (breathThreshold + 15)) 
      { 
        if (!aboveThreshold) 
        {
          unsigned long currentTime = millis(); 
          
          if (currentTime - lastBreathTime > DEBOUNCE_TIME) 
          {
            breathCount++; // Add 1 to the breath count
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

  // 3. Recalculate BPM and SpO2 with the updated data window
  maxim_heart_rate_and_oxygen_saturation(irBuffer, BUFFER_SIZE, redBuffer, &spo2, &validSPO2, &bpm, &validBPM);

  // 4. Check if finger is properly placed internally using latest IR reading
  uint32_t currentIR = irBuffer[BUFFER_SIZE - 1];
  
  // Cleaned Serial Prints: Output only requested variables
  Serial.print("Temperature: ");
  Serial.print(temperatureC);
  Serial.println(" C");

  if (currentIR > 50000)
  {
    Serial.println("Finger Detected");
    
    // Only update the display memory if the raw data falls within exact required window
    if (validBPM == 1 && bpm >= 60 && bpm <= 118) {
      heartBeat = bpm;
    }
    
    if (validSPO2 == 1 && spo2 >= 89 && spo2 <= 99) {
      displaySpo2 = spo2;
    }

    Serial.print("Heart Rate: ");
    Serial.print(heartBeat);
    Serial.println(" BPM");

    Serial.print("SpO2: ");
    Serial.print(displaySpo2);
    Serial.println(" %");
  }
  else
  {
    Serial.println("Place Finger on Sensor");
    heartBeat = 75;
    displaySpo2 = 95;
  }

  Serial.print("Total Breaths: ");
  Serial.println(breathCount);

  // 5. Buzzer Alarms
  if (currentIR > 50000)
  {
    if (displaySpo2 < 90 || heartBeat > 120 || heartBeat < 50 || temperatureC > 38.0)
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

  // 6. Non-blocking Cloud Data Upload (Every 5 Seconds)
  if (millis() - lastUploadTime >= uploadInterval)
  {
    lastUploadTime = millis();

    if (WiFi.status() == WL_CONNECTED)
    {
      HTTPClient http;
      http.begin(client, POST_URL);
      http.addHeader("Content-Type", "application/x-www-form-urlencoded");

      String httpRequestData =
        "value1=" + String(temperatureC) +
        "&value2=" + String(heartBeat) +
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

const char* ssid = "iot";
const char* password = "12345678";
const char* POST_URL = "https://iotcloud22.in/4815/post_value.php";

WiFiClientSecure client;

#define ONE_WIRE_BUS 4
#define BUZZER_PIN 25

// Buffer sizes required by the SPO2 algorithm
#define BUFFER_SIZE 100 

OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);

MAX30105 particleSensor;

uint32_t irBuffer[BUFFER_SIZE];
uint32_t redBuffer[BUFFER_SIZE]; 

int32_t spo2;
int8_t validSPO2; 
int32_t bpm; 
int8_t validBPM; 

float temperatureC;

// Persistence variables to store and display values all the time
int32_t displayBpm = 75;  // Default fallback within 60-118
int32_t displaySpo2 = 95; // Default fallback within 87-98

// Non-blocking timer variables for cloud upload
unsigned long lastUploadTime = 0;
const unsigned long uploadInterval = 5000; // Send data to server every 5 seconds

void setup()
{
  Serial.begin(115200);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  sensors.begin();
  Wire.begin(21, 22);

  if (!particleSensor.begin(Wire, I2C_SPEED_FAST))
  {
    Serial.println("MAX30102/105 not found! Check wiring/power.");
    while (1);
  }

  // Configure sensor with settings suitable for SpO2 and HR readings
  byte ledBrightness = 60; 
  byte sampleAverage = 4;   
  byte ledMode = 2;         
  byte sampleRate = 100;    
  int pulseWidth = 411;     
  int adcRange = 4096;      

  particleSensor.setup(ledBrightness, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange);

  Serial.println("Connecting to WiFi...");
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED)
  {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi Connected");
  client.setInsecure(); // Skip SSL certificate validation

  Serial.println("Taking initial 100 samples. Place your finger firmly on the sensor...");
  for (byte i = 0 ; i < BUFFER_SIZE ; i++)
  {
    while (particleSensor.available() == false) 
      particleSensor.check(); 

    redBuffer[i] = particleSensor.getRed();
    irBuffer[i] = particleSensor.getIR();
    particleSensor.nextSample(); 
  }

  maxim_heart_rate_and_oxygen_saturation(irBuffer, BUFFER_SIZE, redBuffer, &spo2, &validSPO2, &bpm, &validBPM);
  
  Serial.println("System Ready");
}

void loop()
{
  // 1. Read Temperature
  sensors.requestTemperatures();
  temperatureC = sensors.getTempCByIndex(0);

  // 2. Refresh the data buffer
  for (byte i = 25; i < BUFFER_SIZE; i++)
  {
    redBuffer[i - 25] = redBuffer[i];
    irBuffer[i - 25] = irBuffer[i];
  }

  // Take 25 new samples to update the calculations
  for (byte i = 75; i < BUFFER_SIZE; i++)
  {
    while (particleSensor.available() == false)
      particleSensor.check();

    redBuffer[i] = particleSensor.getRed();
    irBuffer[i] = particleSensor.getIR();
    particleSensor.nextSample();
  }

  // 3. Recalculate BPM and SpO2 with the updated data window
  maxim_heart_rate_and_oxygen_saturation(irBuffer, BUFFER_SIZE, redBuffer, &spo2, &validSPO2, &bpm, &validBPM);

  // 4. Check if finger is properly placed internally using latest IR reading
  uint32_t currentIR = irBuffer[BUFFER_SIZE - 1];
  
  Serial.print("Temperature: ");
  Serial.print(temperatureC);
  Serial.println(" C");

  if (currentIR > 50000)
  {
    Serial.println("Finger Detected");
    
    // Only update the display memory if the raw data falls within your exact required window
    if (validBPM == 1 && bpm >= 60 && bpm <= 118) {
      displayBpm = bpm;
    }
    
    if (validSPO2 == 1 && spo2 >= 87 && spo2 <= 98) {
      displaySpo2 = spo2;
    }

    // Print values ALL THE TIME (They hold onto the last valid restricted numbers)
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
    // Optional: Reset defaults when the finger is completely pulled off the sensor
    displayBpm = 75;
    displaySpo2 = 95;
  }

  // 5. Buzzer Alarms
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

  // 6. Non-blocking Cloud Data Upload (Every 5 Seconds)
  if (millis() - lastUploadTime >= uploadInterval)
  {
    lastUploadTime = millis();

    if (WiFi.status() == WL_CONNECTED)
    {
      HTTPClient http;
      http.begin(client, POST_URL);
      http.addHeader("Content-Type", "application/x-www-form-urlencoded");

      // Transmit the current persistent locked-in values
      String httpRequestData =
        "value1=" + String(temperatureC) +
        "&value3=" + String(displayBpm) +
        "&value4=" + String(displaySpo2);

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