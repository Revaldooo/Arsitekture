// ESP32 firmware: baca encoder + kontrol PWM motor + protokol serial ke Mini PC.
// Protokol (115200 baud):
//   Terima: "V,<vl>,<vr>\n"  (kecepatan roda m/s dari /cmd_vel via robot_base)
//   Kirim : "E,<left_ticks>,<right_ticks>\n" @ 20 Hz
// Wiring default (ubah sesuai hardware):
//   Motor kiri : PWM=25, DIR1=26, DIR2=27, ENC_A=34, ENC_B=35
//   Motor kanan: PWM=14, DIR1=12, DIR2=13, ENC_A=32, ENC_B=33
//   Motor driver: L298N / BTS7960 / TB6612 (2 channel)

#define L_PWM 25
#define L_IN1 26
#define L_IN2 27
#define R_PWM 14
#define R_IN1 12
#define R_IN2 13
#define L_ENC_A 34
#define L_ENC_B 35
#define R_ENC_A 32
#define R_ENC_B 33

const float WHEEL_R = 0.05;      // m
const float MAX_WHEEL = 2.0;     // m/s
const int PWM_MAX = 255;

volatile long ticksL = 0, ticksR = 0;
float targetL = 0, targetR = 0;
unsigned long lastCmd = 0, lastSend = 0;
String buf = "";

void IRAM_ATTR encL() { ticksL += (digitalRead(L_ENC_B) ? 1 : -1); }
void IRAM_ATTR encR() { ticksR += (digitalRead(R_ENC_B) ? -1 : 1); }

void drive(int pwm, int in1, int in2, float v) {
  v = constrain(v, -MAX_WHEEL, MAX_WHEEL);
  int p = (int)(abs(v) / MAX_WHEEL * PWM_MAX);
  if (abs(v) < 0.02) p = 0;
  analogWrite(pwm, p);
  digitalWrite(in1, v > 0 ? HIGH : LOW);
  digitalWrite(in2, v > 0 ? LOW : HIGH);
  if (p == 0) { digitalWrite(in1, LOW); digitalWrite(in2, LOW); }
}

void setup() {
  Serial.begin(115200);
  pinMode(L_PWM, OUTPUT); pinMode(L_IN1, OUTPUT); pinMode(L_IN2, OUTPUT);
  pinMode(R_PWM, OUTPUT); pinMode(R_IN1, OUTPUT); pinMode(R_IN2, OUTPUT);
  pinMode(L_ENC_A, INPUT_PULLUP); pinMode(L_ENC_B, INPUT_PULLUP);
  pinMode(R_ENC_A, INPUT_PULLUP); pinMode(R_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(L_ENC_A), encL, RISING);
  attachInterrupt(digitalPinToInterrupt(R_ENC_A), encR, RISING);
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      // parse "V,vl,vr"
      if (buf.startsWith("V,")) {
        int c1 = buf.indexOf(',', 2);
        if (c1 > 0) {
          targetL = buf.substring(2, c1).toFloat();
          targetR = buf.substring(c1 + 1).toFloat();
          lastCmd = millis();
        }
      }
      buf = "";
    } else if (c != '\r') buf += c;
  }
  // timeout: stop bila >500ms tanpa perintah (sinkron dgn base_node)
  if (millis() - lastCmd > 500) { targetL = targetR = 0; }
  drive(L_PWM, L_IN1, L_IN2, targetL);
  drive(R_PWM, R_IN1, R_IN2, targetR);

  if (millis() - lastSend > 50) {
    lastSend = millis();
    noInterrupts();
    long l = ticksL, r = ticksR;
    interrupts();
    Serial.printf("E,%ld,%ld\n", l, r);
  }
}
