#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ESP32Servo.h>

const char* ssid = "";
const char* password = "";


const char* mqtt_server   = "test.mosquitto.org";
const char* subscribe_topic = "railway/gate1/control";
const char* publish_topic   = "railway/gate1/status";


#define TRIG_PIN 5
#define ECHO_PIN 4
#define IR_SENSOR_PIN 34
#define SERVO1_PIN 13
#define SERVO2_PIN 12


#define LED_YELLOW 25
#define LED_RED 26

WiFiClient espClient;
PubSubClient client(espClient);

Servo gateServo1;
Servo gateServo2;

int servo1_open_angle  = 120;
int servo2_open_angle  = 120;
int servo1_close_angle = 180;
int servo2_close_angle = 180;


unsigned long lastWarningMsgTime = 0;
const unsigned long warningMsgInterval = 1000;

bool warningReceived = false;


enum State {
  IDLE,
  WARNING_RECEIVED,
  GATE_CLOSING,
  WAIT_GATE_CLOSED,
  TRAIN_WAIT,
  GATE_OPENING,
  WAIT_GATE_OPENED
};

State currentState = IDLE;

volatile bool irTriggered = false;
volatile unsigned long lastTriggerTime = 0;

bool trainPresent = false;
unsigned long trainClearStart = 0;

const unsigned long trainClearDelay = 1000;
unsigned long warningStartTime = 0;
unsigned long lastBlinkTime = 0;
bool yellowLedState = false;

void IRAM_ATTR onIRTrigger() {
  unsigned long now = micros();
  if (now - lastTriggerTime > 1000) {
    irTriggered = true;
    lastTriggerTime = now;
  }
}

void setup_wifi() {
  Serial.print("Connecting to WiFi");
  WiFi.begin(ssid, password);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("\n✅ WiFi connected!");
}

void ensureConnection() {
  if (WiFi.status() != WL_CONNECTED) setup_wifi();

  if (!client.connected()) {
    while (!client.connected()) {
      Serial.print("Attempting MQTT connection...");
      String clientId = "ESP32Client-" + String(random(0xffff), HEX);

      if (client.connect(clientId.c_str())) {
        Serial.println("connected");
        client.subscribe(subscribe_topic);
      } else {
        Serial.print("failed, rc=");
        Serial.println(client.state());
        delay(2000);
      }
    }
  }
}

void callback(char* topic, byte* payload, unsigned int length) {
  String message = "";
  for (unsigned int i = 0; i < length; i++) message += (char)payload[i];

  Serial.print("MQTT message: ");
  Serial.println(message);

  if (message == "1") {
    warningReceived = true;
    currentState = WARNING_RECEIVED;
    warningStartTime = millis();
  }
  else if (message == "0") {
    warningReceived = false;
    trainPresent = false;
    digitalWrite(LED_YELLOW, LOW);
    currentState = IDLE;
  }
}

float getUltrasonicDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(3);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 25000);
  if (duration == 0) return 999;

  return (duration * 0.034 / 2);
}

bool rawTrainDetection() {
  bool ir = false;
  bool ultra = false;

  if (irTriggered) {
    irTriggered = false;
    ir = true;
  }

  float dist = getUltrasonicDistance();
  if (dist < 20 && dist > 3) {
    ultra = true;
  }

  return (ir || ultra);
}

bool isTrainDetected() {
  if (millis() - warningStartTime < 300) {
    irTriggered = false;
    return false;
  }

  bool detected = rawTrainDetection();

  if (detected) {
    trainPresent = true;
    trainClearStart = millis();
    return true;
  }

  float dist = getUltrasonicDistance();
  bool ir_state = digitalRead(IR_SENSOR_PIN) == LOW;

  bool sensorsClear = (!ir_state && dist > 25);

  if (trainPresent && sensorsClear && (millis() - trainClearStart > trainClearDelay)) {
    trainPresent = false;
  }

  return trainPresent;
}

void publishStatus(const char* message) {
  char buffer[120];
  snprintf(buffer, sizeof(buffer), "%s | Time: %lu", message, millis());
  client.publish(publish_topic, buffer);
}

void setGateClosed(bool closed) {
  if (closed) {
    gateServo1.write(servo1_close_angle);
    gateServo2.write(servo2_close_angle);
    digitalWrite(LED_RED, HIGH);
  } else {
    gateServo1.write(servo1_open_angle);
    gateServo2.write(servo2_open_angle);
    digitalWrite(LED_RED, LOW);
  }
}

void handleWarningLedBlink() {
  if (!warningReceived) {
    digitalWrite(LED_YELLOW, LOW);
    return;
  }

  if (millis() - lastBlinkTime >= 1000) {
    lastBlinkTime = millis();
    yellowLedState = !yellowLedState;
    digitalWrite(LED_YELLOW, yellowLedState);
  }
}

unsigned long waitStart = 0;
unsigned long waitDuration = 0;
State waitNextState = IDLE;

void startWait(unsigned long ms, State nextState) {
  waitStart = millis();
  waitDuration = ms;
  waitNextState = nextState;
}

void nonBlockingWaitHandler() {
  if (waitDuration > 0 && millis() - waitStart >= waitDuration) {
    currentState = waitNextState;
    waitDuration = 0;
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(IR_SENSOR_PIN, INPUT);

  pinMode(LED_YELLOW, OUTPUT);
  pinMode(LED_RED, OUTPUT);

  digitalWrite(LED_YELLOW, LOW);
  digitalWrite(LED_RED, LOW);

  attachInterrupt(IR_SENSOR_PIN, onIRTrigger, FALLING);

  gateServo1.setPeriodHertz(50);
  gateServo2.setPeriodHertz(50);
  gateServo1.attach(SERVO1_PIN, 500, 2400);
  gateServo2.attach(SERVO2_PIN, 500, 2400);

  setGateClosed(false);

  setup_wifi();
  client.setServer(mqtt_server, 1883);
  client.setCallback(callback);

  Serial.println("🚦 SmartRail-Gate Ready");
}

void loop() {
  ensureConnection();
  client.loop();
  nonBlockingWaitHandler();

  handleWarningLedBlink();

  switch (currentState) {

    case IDLE:
      break;

    case WARNING_RECEIVED:
      if (isTrainDetected()) {
        publishStatus("TRAIN_DETECTED");
        currentState = GATE_CLOSING;
      }
      break;

    case GATE_CLOSING:
      warningReceived = false;
      digitalWrite(LED_YELLOW, LOW);

      setGateClosed(true);
      publishStatus("GATE_CLOSED");
      startWait(1200, TRAIN_WAIT);
      currentState = WAIT_GATE_CLOSED;
      break;

    case WAIT_GATE_CLOSED:
      break;

    case TRAIN_WAIT:
      if (!isTrainDetected()) {
        delay(1000);
        currentState = GATE_OPENING;
      }
      break;

    case GATE_OPENING:
      setGateClosed(false);
      publishStatus("GATE_OPENED");
      startWait(1500, IDLE);
      currentState = WAIT_GATE_OPENED;
      break;

    case WAIT_GATE_OPENED:
      break;
  }
}
