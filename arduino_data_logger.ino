/*
 * Wall-Following Robot - 4-Sensor Data Logger Sketch
 * Sesuai Modul Sistem Cerdas (Tabel 3.3: Rangkaian pin wall_following_robot.ino)
 *
 * Sensor HC-SR04 (4 Parameter):
 *   - Depan    (SD_front) : TRIG D2,  ECHO D3
 *   - Kiri     (SD_left)  : TRIG D4,  ECHO D7
 *   - Kanan    (SD_right) : TRIG D8,  ECHO D12
 *   - Belakang (SD_back)  : TRIG A0,  ECHO A1
 *
 * Driver Motor L298N:
 *   - Motor Kiri  : ENA D5 (PWM), IN1 D9,  IN2 D10
 *   - Motor Kanan : ENB D6 (PWM), IN3 D11, IN4 A2
 *
 * Format Output Serial (9600 bps, ~9 Hz / setiap 110 ms):
 *   SD_front,SD_left,SD_right,SD_back   (dalam cm, 2 angka desimal)
 *
 * Perintah Kontrol via Serial / Bluetooth (opsional untuk teleop saat pengambilan data):
 *   'F' = Move-Forward
 *   'R' = Sharp-Right-Turn
 *   'r' = Slight-Right-Turn
 *   'l' = Slight-Left-Turn
 *   'S' = Stop motor
 */

// Pin HC-SR04
const int TRIG_FRONT = 2;
const int ECHO_FRONT = 3;

const int TRIG_LEFT  = 4;
const int ECHO_LEFT  = 7;

const int TRIG_RIGHT = 8;
const int ECHO_RIGHT = 12;

const int TRIG_BACK  = A0;
const int ECHO_BACK  = A1;

// Pin L298N
const int ENA = 5;
const int IN1 = 9;
const int IN2 = 10;

const int ENB = 6;
const int IN3 = 11;
const int IN4 = A2;

const unsigned long SAMPLE_INTERVAL_MS = 110; // ~9 Hz sesuai modul
const int BASE_SPEED = 140;                   // PWM 0-255 (sesuaikan dengan baterai)

unsigned long lastSampleTime = 0;

void setup() {
  Serial.begin(9600);

  pinMode(TRIG_FRONT, OUTPUT); pinMode(ECHO_FRONT, INPUT);
  pinMode(TRIG_LEFT, OUTPUT);  pinMode(ECHO_LEFT, INPUT);
  pinMode(TRIG_RIGHT, OUTPUT); pinMode(ECHO_RIGHT, INPUT);
  pinMode(TRIG_BACK, OUTPUT);  pinMode(ECHO_BACK, INPUT);

  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);

  stopMotors();
}

float readSingleCm(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  // Timeout 30ms (~500 cm) agar tidak memblokir loop terlalu lama
  unsigned long duration = pulseIn(echoPin, HIGH, 30000UL);
  if (duration == 0) {
    return 500.0; // Nilai maksimum jika tidak ada pantulan
  }
  return (duration * 0.0343f) / 2.0f;
}

// Baca 3 kali dan ambil nilai tengah (median) untuk mengurangi derau (Bab 3.5)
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

void stopMotors() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW); analogWrite(ENA, 0);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW); analogWrite(ENB, 0);
}

void handleSerialCommand() {
  while (Serial.available() > 0) {
    char cmd = (char)Serial.read();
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
}

void loop() {
  handleSerialCommand();

  unsigned long now = millis();
  if (now - lastSampleTime >= SAMPLE_INTERVAL_MS) {
    lastSampleTime = now;

    float sdFront = readMedianCm(TRIG_FRONT, ECHO_FRONT);
    float sdLeft  = readMedianCm(TRIG_LEFT, ECHO_LEFT);
    float sdRight = readMedianCm(TRIG_RIGHT, ECHO_RIGHT);
    float sdBack  = readMedianCm(TRIG_BACK, ECHO_BACK);

    Serial.print(sdFront, 2);
    Serial.print(',');
    Serial.print(sdLeft, 2);
    Serial.print(',');
    Serial.print(sdRight, 2);
    Serial.print(',');
    Serial.println(sdBack, 2);
  }
}
