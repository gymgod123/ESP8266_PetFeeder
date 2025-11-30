#define BLYNK_TEMPLATE_ID "TMPL6ficqYq0G"
#define BLYNK_TEMPLATE_NAME "Iot"
#define BLYNK_AUTH_TOKEN "cw1H9OAdNKqtGUc7qn1yj-17ZB1NwFFT"
#define BLYNK_PRINT Serial

#include <ESP8266WiFi.h>
#include <BlynkSimpleEsp8266.h>
#include <HX711.h>
#include <Servo.h>
#include <NTPClient.h>
#include <WiFiUdp.h>

char ssid[] = "An";
char pass[] = "12345678";

#define DOUT D3
#define CLK  D4
HX711 scale;
float weight;
float targetWeight = 150.0;
const float WEIGHT_THRESHOLD = 50.0;

Servo myServo;
#define SERVO_PIN D6
bool servoIsRunning = false;
bool systemEnabled = false;
bool servoLocked = false;
unsigned long servoLockStart = 0;
const unsigned long SERVO_LOCK_DURATION = 120000UL;

const int relayPin = D5;
const int waterSensorAnalogPin = A0;
int analogValue;
float waterLevelPercent;
const unsigned long MAX_PUMP_RUN_TIME = 30000UL;
const float MIN_WATER_CHANGE = 1.0;
float minWaterThreshold = 225.0;
float maxWaterThreshold = 400.0;

BLYNK_WRITE(V30) {
  systemEnabled = param.asInt();
  if (!systemEnabled) {
    digitalWrite(relayPin, LOW);
    myServo.write(0);
  }
}

#define TRIG_FOOD D2
#define ECHO_FOOD D1
#define TRIG_WATER D7
#define ECHO_WATER D8
float distanceFood = -1, distanceWater = -1;
unsigned long foodCheckStartTime = 0, waterCheckStartTime = 0;
bool foodDistanceTooFar = false, waterDistanceTooFar = false;
const float DISTANCE_THRESHOLD = 6.0;
const unsigned long DISTANCE_TIMEOUT = 60000L;

bool pumpLocked = false;
unsigned long pumpLockStart = 0;
const unsigned long PUMP_LOCK_DURATION = 120000UL;

BlynkTimer timer;

WiFiUDP ntpUDP;
NTPClient timeClient(ntpUDP, "pool.ntp.org", 7 * 3600, 60000);

struct TimeSlot {
  int hour;
  int minute;
  bool enabled;
  bool eventTriggered;
};
TimeSlot timeList[5] = {{0,0,false,false},{0,0,false,false},{0,0,false,false},{0,0,false,false},{0,0,false,false}};

BLYNK_WRITE(V1) { targetWeight = param.asFloat(); }
BLYNK_WRITE(V2) { minWaterThreshold = param.asFloat(); }
BLYNK_WRITE(V3) { maxWaterThreshold = param.asFloat(); }

BLYNK_WRITE(V10) { long t = param[0].asLong(); timeList[0].hour = t / 3600; timeList[0].minute = (t % 3600) / 60; }
BLYNK_WRITE(V11) { long t = param[0].asLong(); timeList[1].hour = t / 3600; timeList[1].minute = (t % 3600) / 60; }
BLYNK_WRITE(V12) { long t = param[0].asLong(); timeList[2].hour = t / 3600; timeList[2].minute = (t % 3600) / 60; }
BLYNK_WRITE(V13) { long t = param[0].asLong(); timeList[3].hour = t / 3600; timeList[3].minute = (t % 3600) / 60; }
BLYNK_WRITE(V14) { long t = param[0].asLong(); timeList[4].hour = t / 3600; timeList[4].minute = (t % 3600) / 60; }

BLYNK_WRITE(V15) { timeList[0].enabled = param.asInt(); }
BLYNK_WRITE(V16) { timeList[1].enabled = param.asInt(); }
BLYNK_WRITE(V17) { timeList[2].enabled = param.asInt(); }
BLYNK_WRITE(V18) { timeList[3].enabled = param.asInt(); }
BLYNK_WRITE(V19) { timeList[4].enabled = param.asInt(); }

float readDistance(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  long duration = pulseIn(echoPin, HIGH, 30000);
  if (duration == 0) return -1;
  return duration * 0.034 / 2;
}

void handleFoodLogic(unsigned long now) {
  if (!systemEnabled) return;

  weight = scale.get_units(5);
  distanceFood = readDistance(TRIG_FOOD, ECHO_FOOD);
  Blynk.virtualWrite(V4, weight);

  if (distanceFood > 0) {
    if (distanceFood > DISTANCE_THRESHOLD) {
      if (foodCheckStartTime == 0) {
        foodCheckStartTime = now;
      } else if (now - foodCheckStartTime >= DISTANCE_TIMEOUT && !foodDistanceTooFar) {
        foodDistanceTooFar = true;
        servoLocked = true;
        servoLockStart = now;
        myServo.write(0);
        servoIsRunning = false;
        Blynk.logEvent("food_empty", "Kho chứa thức ăn trống");
      }
    } else {
      foodCheckStartTime = 0;
      foodDistanceTooFar = false;
    }
  }

  if (servoLocked && now - servoLockStart >= SERVO_LOCK_DURATION) {
    servoLocked = false;
    foodCheckStartTime = 0;
    foodDistanceTooFar = false;
  }

  if (!servoLocked && weight < WEIGHT_THRESHOLD) {
    if (!servoIsRunning) {
      myServo.write(120);
      servoIsRunning = true;
    }
  }
  else if (!servoLocked && weight >= targetWeight && servoIsRunning) {
    myServo.write(0);
    servoIsRunning = false;
  }

  Blynk.virtualWrite(V5, distanceFood);
}

void handleWaterLogic(unsigned long now) {
  if (!systemEnabled) {
    digitalWrite(relayPin, LOW);
    return;
  }

  analogValue = analogRead(waterSensorAnalogPin);
  Blynk.virtualWrite(V0, analogValue);

  distanceWater = readDistance(TRIG_WATER, ECHO_WATER);

  if (distanceWater > 0) {
    if (distanceWater > DISTANCE_THRESHOLD) {
      if (waterCheckStartTime == 0) {
        waterCheckStartTime = now;
      } else if (now - waterCheckStartTime >= DISTANCE_TIMEOUT && !waterDistanceTooFar) {
        waterDistanceTooFar = true;
        pumpLocked = true;
        pumpLockStart = now;
        Blynk.logEvent("low_water1", "Bình nước trống");
      }
    } else {
      waterCheckStartTime = 0;
      waterDistanceTooFar = false;
    }
  }

  if (pumpLocked && now - pumpLockStart >= PUMP_LOCK_DURATION) {
    pumpLocked = false;
    waterCheckStartTime = 0;
    waterDistanceTooFar = false;
  }

  static bool shouldPump = false;

  if (pumpLocked) {
    digitalWrite(relayPin, LOW);
    return;
  }

  if (analogValue < minWaterThreshold) {
    shouldPump = true;
  }

  if (shouldPump) {
    if (analogValue < maxWaterThreshold) {
      digitalWrite(relayPin, HIGH);
    } else {
      digitalWrite(relayPin, LOW);
      shouldPump = false;
    }
  } else {
    digitalWrite(relayPin, LOW);
  }

  Blynk.virtualWrite(V6, distanceWater);
}

void handleTimedFeedingAndWatering() {
  if (!systemEnabled) return;

  timeClient.update();
  int currentHour = timeClient.getHours();
  int currentMinute = timeClient.getMinutes();

  for (int i = 0; i < 5; i++) {
    if (timeList[i].enabled &&
        timeList[i].hour == currentHour &&
        timeList[i].minute == currentMinute &&
        !timeList[i].eventTriggered) {

      weight = scale.get_units(5);
      if (!servoLocked && weight < targetWeight) {
        const unsigned long maxFeedTime = 20000;
        unsigned long feedStart = millis();
        while (weight < targetWeight && millis() - feedStart < maxFeedTime) {
          myServo.write(100);
          delay(8000);
          myServo.write(0);
          delay(1000);
          weight = scale.get_units(5);
        }
      } else {
        Blynk.logEvent("food_full","Thức ăn đã đầy");
      }

      analogValue = analogRead(waterSensorAnalogPin);
      if (!pumpLocked && analogValue < maxWaterThreshold) {
        digitalWrite(relayPin, HIGH);
        unsigned long pumpStart = millis();
        const unsigned long maxPumpTime = 20000;
        while (analogValue < maxWaterThreshold && millis() - pumpStart < maxPumpTime) {
          delay(1000);
          analogValue = analogRead(waterSensorAnalogPin);
        }
        digitalWrite(relayPin, LOW);
      } else if (!pumpLocked) {
        Blynk.logEvent("water_full","Nước đã đầy");
      }

      timeList[i].eventTriggered = true;

    } else if (timeList[i].hour != currentHour || timeList[i].minute != currentMinute) {
      timeList[i].eventTriggered = false;
    }
  }
}

void sendSensorData() {
  unsigned long now = millis();
  handleFoodLogic(now);
  handleWaterLogic(now);
  handleTimedFeedingAndWatering();
}

void setup() {
  Serial.begin(9600);
  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);
  timeClient.begin();

  pinMode(relayPin, OUTPUT); 
  digitalWrite(relayPin, LOW);
  pinMode(TRIG_FOOD, OUTPUT); 
  pinMode(ECHO_FOOD, INPUT);
  pinMode(TRIG_WATER, OUTPUT); 
  pinMode(ECHO_WATER, INPUT);

  scale.begin(DOUT, CLK);
  scale.set_scale(1320.75);
  scale.tare();

  myServo.attach(SERVO_PIN);
  myServo.write(0);

  Blynk.syncVirtual(V30);
  timer.setInterval(1000L, sendSensorData);
}

void loop() {
  Blynk.run();
  timer.run();
}
