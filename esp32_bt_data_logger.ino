/*
 * Wall-Following Robot - ESP32 Bluetooth Classic (SPP) Data Logger
 * Kompatibel langsung dengan robot_data_logger.py (COM Port Bluetooth Classic)
 *
 * Fitur:
 * - Mengirim 4 parameter (SD_front, SD_left, SD_right, SD_back) dalam cm (~9 Hz / 110 ms)
 *   ke USB Serial dan Bluetooth Classic (SerialBT) secara bersamaan.
 * - Pembacaan sensor HC-SR04 menggunakan filter median 3x bacaan (Bab 3.5 modul).
 * - Menerima perintah gerak teleop dari GUI:
 *     'F' = Move-Forward
 *     'R' = Sharp-Right-Turn
 *     'r' = Slight-Right-Turn
 *     'l' = Slight-Left-Turn
 *     'S' = Stop motor
 *
 * Catatan Hardware ESP32:
 * - Pin ECHO HC-SR04 mengeluarkan sinyal 5V, sedangkan GPIO ESP32 bekerja di 3.3V.
 *   Gunakan voltage divider (mis. 1k ohm + 2k ohm) pada setiap pin ECHO agar ESP32 aman.
 * - Pastikan Board: "ESP32 Dev Module" di Arduino IDE (BluetoothSerial sudah bawaan).
 */

#include "BluetoothSerial.h"

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth tidak aktif! Aktifkan Bluetooth di konfigurasi ESP32.
#endif

BluetoothSerial SerialBT;
const char* BT_DEVICE_NAME = "Robot_WallFollowing_ESP32";

// Pin HC-SR04 (menggunakan GPIO aman ESP32, GPIO 34 & 35 khusus input untuk ECHO)
const int TRIG_FRONT = 18;
const int ECHO_FRONT = 34;

const int TRIG_LEFT  = 19;
const int ECHO_LEFT  = 35;

const int TRIG_RIGHT = 21;
const int ECHO_RIGHT = 32;

// Sensor belakang dinonaktifkan (pin lama 26 & 33 sekarang dipakai IN1 & ENB).
// Jika memasang sensor belakang, ubah ke true dan gunakan pin bebas (mis. TRIG 22, ECHO 36).
const bool ENABLE_BACK_SENSOR = false;
const int TRIG_BACK  = -1;
const int ECHO_BACK  = -1;

// Pin Driver Motor L298N
const int ENA = 25;
const int IN1 = 26;
const int IN2 = 27;

const int ENB = 33;
const int IN3 = 14;
const int IN4 = 13;

const unsigned long SAMPLE_INTERVAL_MS = 110; // ~9 Hz sesuai modul
const int BASE_SPEED = 160;                   // PWM 0-255 (sesuaikan dengan baterai)

unsigned long lastSampleTime = 0;

void stopMotors() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, 
    LOW);
  analogWrite(ENA, 0);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, 0);
}

void setMotors(int leftSpeed, int rightSpeed) {
  if (leftSpeed >= 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, constrain(leftSpeed, 0, 255));
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, constrain(-leftSpeed, 0, 255));
  }

  if (rightSpeed >= 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, constrain(rightSpeed, 0, 255));
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, constrain(-rightSpeed, 0, 255));
  }
}

float readSingleCm(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  // Timeout 30 ms (~500 cm) agar loop ~9 Hz tetap stabil
  unsigned long duration = pulseIn(echoPin, HIGH, 30000UL);
  if (duration == 0) {
    return 500.0f;
  }
  return (duration * 0.0343f) / 2.0f;
}

float readMedianCm(int trigPin, int echoPin) {
  float a = readSingleCm(trigPin, echoPin);
  delayMicroseconds(200);
  float b = readSingleCm(trigPin, echoPin);
  delayMicroseconds(200);
  float c = readSingleCm(trigPin, echoPin);

  if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
  if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
  return c;
}

void processCommand(char cmd) {
  switch (cmd) {
    case 'F': // Move-Forward
      setMotors(BASE_SPEED, BASE_SPEED);
      break;
    case 'R': // Sharp-Right-Turn
      setMotors(BASE_SPEED, -BASE_SPEED);
      break;
    case 'r': // Slight-Right-Turn
      setMotors(BASE_SPEED, BASE_SPEED / 2);
      break;
    case 'l': // Slight-Left-Turn
      setMotors(BASE_SPEED / 2, BASE_SPEED);
      break;
    case 'S': // Stop
      stopMotors();
      break;
    default:
      break;
  }
}

void handleIncomingCommands() {
  while (Serial.available() > 0) {
    processCommand((char)Serial.read());
  }
  while (SerialBT.available() > 0) {
    processCommand((char)SerialBT.read());
  }
}

void setup() {
  Serial.begin(115200);
  SerialBT.begin(BT_DEVICE_NAME); // Mulai Bluetooth Classic SPP

  pinMode(TRIG_FRONT, OUTPUT); pinMode(ECHO_FRONT, INPUT);
  pinMode(TRIG_LEFT, OUTPUT);  pinMode(ECHO_LEFT, INPUT);
  pinMode(TRIG_RIGHT, OUTPUT); pinMode(ECHO_RIGHT, INPUT);
  if (ENABLE_BACK_SENSOR && TRIG_BACK >= 0 && ECHO_BACK >= 0) {
    pinMode(TRIG_BACK, OUTPUT);
    pinMode(ECHO_BACK, INPUT);
  }

  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);

  stopMotors();
  Serial.print("Bluetooth Classic aktif. Nama perangkat: ");
  Serial.println(BT_DEVICE_NAME);
}

void loop() {
  handleIncomingCommands();

  unsigned long now = millis();
  if (now - lastSampleTime >= SAMPLE_INTERVAL_MS) {
    lastSampleTime = now;

    float sdFront = readMedianCm(TRIG_FRONT, ECHO_FRONT);
    float sdLeft  = readMedianCm(TRIG_LEFT, ECHO_LEFT);
    float sdRight = readMedianCm(TRIG_RIGHT, ECHO_RIGHT);
    float sdBack  = (ENABLE_BACK_SENSOR && TRIG_BACK >= 0 && ECHO_BACK >= 0)
                      ? readMedianCm(TRIG_BACK, ECHO_BACK)
                      : 0.0f;

    String line = String(sdFront, 2) + "," +
                  String(sdLeft, 2)  + "," +
                  String(sdRight, 2) + "," +
                  String(sdBack, 2);

    Serial.println(line);
    if (SerialBT.hasClient()) {
      SerialBT.println(line);
    }
  }
}
