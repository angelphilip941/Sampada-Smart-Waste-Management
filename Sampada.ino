#include <WiFi.h>
#include <HTTPClient.h>
#include <ESP32Servo.h>
#include "DHT.h"

// ---------------- WI-FI ----------------
const char* ssid = "Enter your ssid";
const char* password = "Enter your wifi";
const char* serverUrl = "Enter your serveUrl link to connect";

// ---------------- PIN CONFIGURATION ----------------
const int irPin = 27;
const int SERVO_PIN = 18;

// BIO bin HC-SR04
const int bioTrigPin = 23;
const int bioEchoPin = 22;

// NON-BIO bin HC-SR04
const int nonBioTrigPin = 21;
const int nonBioEchoPin = 19;

// Compost sensors and blower
const int compostMoisturePin = 34;
const int dhtPin = 4;
const int relayPin = 5;

// LEDs
const int bioFullLedPin = 25;
const int nonBioFullLedPin = 26;
const int waterNeededLedPin = 32;

// ---------------- DHT11 ----------------
#define DHTTYPE DHT11
DHT dht(dhtPin, DHTTYPE);

// ---------------- BIN SETTINGS ----------------
const float BIN_HEIGHT_CM = 35.0;
const float FULL_THRESHOLD_CM = 10.0;
const int ANALOG_MOISTURE_THRESHOLD = 2000;
const float TEMP_THRESHOLD_C = 20.0;
const float HUMIDITY_THRESHOLD_PCT = 25.0;

// Sensor checking interval
unsigned long lastSensorCheckTime = 0;
const unsigned long sensorCheckInterval = 5000;

// Waste processing
bool itemProcessed = false;
Servo wasteFlapServo;

// Servo positions
const int HOME_POS = 90;
const int BIO_POS = 35;
const int NON_BIO_POS = 145;

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(irPin, INPUT);

  pinMode(bioTrigPin, OUTPUT);
  pinMode(bioEchoPin, INPUT);
  pinMode(nonBioTrigPin, OUTPUT);
  pinMode(nonBioEchoPin, INPUT);

  digitalWrite(bioTrigPin, LOW);
  digitalWrite(nonBioTrigPin, LOW);

  pinMode(compostMoisturePin, INPUT);

  pinMode(bioFullLedPin, OUTPUT);
  pinMode(nonBioFullLedPin, OUTPUT);
  pinMode(waterNeededLedPin, OUTPUT);

  digitalWrite(bioFullLedPin, LOW);
  digitalWrite(nonBioFullLedPin, LOW);
  digitalWrite(waterNeededLedPin, LOW);

  // Assumes active-LOW relay: HIGH = OFF
  pinMode(relayPin, OUTPUT);
  digitalWrite(relayPin, HIGH);

  dht.begin();

  // Servo setup
  ESP32PWM::allocateTimer(0);
  wasteFlapServo.setPeriodHertz(50);
  wasteFlapServo.attach(SERVO_PIN, 500, 2400);
  wasteFlapServo.write(HOME_POS);

  delay(1000);

  // Connect to Wi-Fi
  WiFi.begin(ssid, password);
  Serial.print("Connecting to Wi-Fi");

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("\nWi-Fi connected!");
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());

  Serial.println("Sampada System Ready");
}

// ---------------- MAIN LOOP ----------------
void loop() {
  int irState = digitalRead(irPin);

  // Periodically monitor bin and compost sensors
  if (millis() - lastSensorCheckTime >= sensorCheckInterval) {
    lastSensorCheckTime = millis();
    checkSystemSensors();
  }

  // Assumes active-LOW IR sensor: LOW = object detected
  if (irState == LOW && !itemProcessed) {
    itemProcessed = true;

    Serial.println("\nObject detected by IR sensor!");
    Serial.println("Triggering phone camera...");

    if (WiFi.status() == WL_CONNECTED) {
      HTTPClient http;
      String endpoint = String(serverUrl) + "/esp-trigger";

      http.begin(endpoint);
      http.setTimeout(10000);

      int responseCode = http.POST("");

      if (responseCode >= 200 && responseCode < 300) {
        Serial.print("Trigger response: ");
        Serial.println(responseCode);

        http.end();
        pollAndSort();
      } else {
        Serial.print("Trigger failed. HTTP code: ");
        Serial.println(responseCode);

        http.end();
      }
    } else {
      Serial.println("Wi-Fi disconnected!");
    }

    delay(3000);
  }

  // Rearm when the object is removed
  if (irState == HIGH) {
    itemProcessed = false;
  }

  delay(100);
}

// ---------------- ULTRASONIC DISTANCE ----------------
// Returns -1 when no echo pulse is received.
float measureDistance(int trigPin, int echoPin) {
  // Ensure trigger starts LOW
  digitalWrite(trigPin, LOW);
  delayMicroseconds(5);

  // Send 10-microsecond trigger pulse
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  // Wait for echo, maximum 30 ms
  unsigned long duration = pulseIn(echoPin, HIGH, 30000UL);

  Serial.print("TRIG GPIO ");
  Serial.print(trigPin);
  Serial.print(" | ECHO GPIO ");
  Serial.print(echoPin);
  Serial.print(" | Echo duration: ");
  Serial.print(duration);
  Serial.println(" us");

  if (duration == 0) {
    return -1.0;
  }

  // Convert echo time to distance in centimetres
  return (duration * 0.0343f) / 2.0f;
}

// ---------------- SENSOR MONITORING ----------------
void checkSystemSensors() {
  Serial.println("\n========== SENSOR STATUS ==========");

  // Read BIO sensor first
  float bioDistance = measureDistance(
    bioTrigPin,
    bioEchoPin
  );

  // Increased gap to reduce interference between sensors
  delay(250);

  // Read NON-BIO sensor second
  float nonBioDistance = measureDistance(
    nonBioTrigPin,
    nonBioEchoPin
  );

  delay(250);

  // ---------------- BIO BIN ----------------
  if (bioDistance < 0) {
    Serial.println(
      "BIO BIN: No echo received. Check wiring, voltage divider, power and GPIO."
    );

    // Keep the previous LED state if reading fails.
  } else if (bioDistance > BIN_HEIGHT_CM) {
    Serial.print("BIO BIN: Distance = ");
    Serial.print(bioDistance);
    Serial.println(
      " cm | Object is beyond the configured 35 cm bin height."
    );

    digitalWrite(bioFullLedPin, LOW);
  } else {
    float bioFilled = BIN_HEIGHT_CM - bioDistance;

    Serial.print("BIO BIN: Distance = ");
    Serial.print(bioDistance);
    Serial.print(" cm | Filled height = ");
    Serial.print(bioFilled);
    Serial.println(" cm");

    if (bioDistance <= FULL_THRESHOLD_CM) {
      digitalWrite(bioFullLedPin, HIGH);
      Serial.println("ALERT: BIO BIN ALMOST FULL!");
    } else {
      digitalWrite(bioFullLedPin, LOW);
    }
  }

  // ---------------- NON-BIO BIN ----------------
  if (nonBioDistance < 0) {
    Serial.println(
      "NON-BIO BIN: No echo received. Check wiring, voltage divider, power and GPIO."
    );

    // Keep the previous LED state if reading fails.
  } else if (nonBioDistance > BIN_HEIGHT_CM) {
    Serial.print("NON-BIO BIN: Distance = ");
    Serial.print(nonBioDistance);
    Serial.println(
      " cm | Object is beyond the configured 35 cm bin height."
    );

    digitalWrite(nonBioFullLedPin, LOW);
  } else {
    float nonBioFilled = BIN_HEIGHT_CM - nonBioDistance;

    Serial.print("NON-BIO BIN: Distance = ");
    Serial.print(nonBioDistance);
    Serial.print(" cm | Filled height = ");
    Serial.print(nonBioFilled);
    Serial.println(" cm");

    if (nonBioDistance <= FULL_THRESHOLD_CM) {
      digitalWrite(nonBioFullLedPin, HIGH);
      Serial.println("ALERT: NON-BIO BIN ALMOST FULL!");
    } else {
      digitalWrite(nonBioFullLedPin, LOW);
    }
  }

  // ---------------- COMPOST MOISTURE ----------------
  int moistureValue = analogRead(compostMoisturePin);

  Serial.print("Compost moisture value: ");
  Serial.println(moistureValue);

  // Assumes higher reading means drier compost.
  // Calibrate this threshold for your actual sensor.
  if (moistureValue > ANALOG_MOISTURE_THRESHOLD) {
    digitalWrite(waterNeededLedPin, HIGH);
    Serial.println("WATER NEEDED: Compost may be too dry!");
  } else {
    digitalWrite(waterNeededLedPin, LOW);
    Serial.println("Compost moisture is within the set threshold.");
  }

  // ---------------- TEMPERATURE AND HUMIDITY ----------------
  float humidity = dht.readHumidity();
  float temperature = dht.readTemperature();

  if (isnan(humidity) || isnan(temperature)) {
    Serial.println("DHT11 reading error!");
  } else {
    Serial.print("Temperature: ");
    Serial.print(temperature);
    Serial.print(" C | Humidity: ");
    Serial.print(humidity);
    Serial.println(" %");

    // Assumes active-LOW relay.
    // Blower turns ON if either threshold is exceeded.
    if (temperature > TEMP_THRESHOLD_C ||
        humidity > HUMIDITY_THRESHOLD_PCT) {
      digitalWrite(relayPin, LOW);
      Serial.println("Blower: ON");
    } else {
      digitalWrite(relayPin, HIGH);
      Serial.println("Blower: OFF");
    }
  }

  Serial.println("===================================");
}

// ---------------- CLASSIFICATION ----------------
void pollAndSort() {
  unsigned long startTime = millis();

  // Wait up to 20 seconds for the classification result
  while (millis() - startTime < 20000UL) {
    if (WiFi.status() == WL_CONNECTED) {
      HTTPClient http;
      String endpoint = String(serverUrl) + "/get-result";

      http.begin(endpoint);
      http.setTimeout(5000);

      int responseCode = http.GET();

      if (responseCode == 200) {
        String payload = http.getString();

        Serial.print("Server response: ");
        Serial.println(payload);

        bool ready =
          payload.indexOf("\"ready\":true") >= 0 ||
          payload.indexOf("\"ready\": true") >= 0;

        if (ready) {
          bool isBio =
            payload.indexOf("\"label\":\"BIODEGRADABLE\"") >= 0 ||
            payload.indexOf("\"label\": \"BIODEGRADABLE\"") >= 0;

          bool isNonBio =
            payload.indexOf("\"label\":\"NON-BIODEGRADABLE\"") >= 0 ||
            payload.indexOf("\"label\": \"NON-BIODEGRADABLE\"") >= 0;

          http.end();

          if (isNonBio) {
            Serial.println("Classification: NON-BIODEGRADABLE");
            sortNonBiodegradable();
          } else if (isBio) {
            Serial.println("Classification: BIODEGRADABLE");
            sortBiodegradable();
          } else {
            Serial.println("Unknown label. Servo not moved.");
          }

          return;
        }
      } else {
        Serial.print("Result HTTP code: ");
        Serial.println(responseCode);
      }

      http.end();
    }

    delay(1500);
  }

  Serial.println("Timeout: No classification received.");
}

// ---------------- BIODEGRADABLE: LEFT ----------------
void sortBiodegradable() {
  Serial.println("BIODEGRADABLE: Moving LEFT");

  wasteFlapServo.write(BIO_POS);
  delay(2000);

  wasteFlapServo.write(HOME_POS);
  delay(1000);

  Serial.println("Flap returned to center.");
}

// ---------------- NON-BIODEGRADABLE: RIGHT ----------------
void sortNonBiodegradable() {
  Serial.println("NON-BIODEGRADABLE: Moving RIGHT");

  wasteFlapServo.write(NON_BIO_POS);
  delay(2000);

  wasteFlapServo.write(HOME_POS);
  delay(1000);

  Serial.println("Flap returned to center.");
}
