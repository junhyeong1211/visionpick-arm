// ============================================================
// 04_angle_test.ino   (폴더 이름도 04_angle_test)
// 목적: 각도(도) → 펄스(us) 변환 함수 angleToPulse() + 각도로 관절 움직이기
// 날짜: 2026-11-29 (12/02 그리퍼 g 명령 추가)
// 보정값: docs/calibration.md (2026-11-29 실측)
// 하드웨어: Arduino UNO + PCA9685(0x40, 50Hz), CH0~CH4 = J1~J5
// 시리얼: 115200, 줄 끝 New Line
//
// 각도 정의
//   J1: 0° = 정면,           + = 위에서 볼 때 반시계
//   J2: 0° = 위팔 수평(앞),  + = 위로 (수직 = 90°)
//   J3: 0° = 아래팔이 위팔과 일직선, - = 앞·아래로 숙임 (직각 = -90°)
//   J4: 0° = 그리퍼가 아래팔과 일직선, + = 위로, - = 아래로
// ============================================================
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

const int N = 5;
const int MINP[N] = { 500,  500,  500,  800, 1100};
const int MAXP[N] = {2500, 2500, 2500, 2500, 1360};

//                         J1      J2      J3      J4
const float ZERO_P[4] = {1500,   1980,   850,    1395};
const float K[4]      = {13.33, -12.11, -12.78,  12.01};  // J4는 아래쪽(θ<0) 값
const float K4_UP     = 10.94;                            // J4 위쪽(θ>=0) 값

// 기본 자세 (각도로 정의) — 위팔 수직, 아래팔 수평, 그리퍼 일직선
const float HOME_DEG[4] = {0, 90, -90, 0};   // J1~J4 (도)
const int GRIP_OPEN = 1100;
const int ORDER_UP[4] = {1, 2, 3, 0};        // 이동 순서: J2 -> J3 -> J4 -> J1
int cur[N];

// 각도(도) -> 펄스(us)
int angleToPulse(int joint, float deg) {
  float k = K[joint];
  if (joint == 3 && deg >= 0) k = K4_UP;          // J4는 위/아래 구간별 k
  float p = ZERO_P[joint] + k * deg;               // 펄스 = 0°펄스 + k × 각도
  int pi = (int)lround(p);
  return constrain(pi, MINP[joint], MAXP[joint]);  // 안전 범위 제한
}

// 펄스(us) -> 각도(도)  (현재 각도 표시용)
float pulseToAngle(int joint, int us) {
  float k = K[joint];
  if (joint == 3 && us >= ZERO_P[3]) k = K4_UP;
  return (us - ZERO_P[joint]) / k;
}

void setRaw(int c, int us) { us = constrain(us, MINP[c], MAXP[c]); pwm.writeMicroseconds(c, us); cur[c] = us; }

// 천천히 이동 (5us / 10ms)
void moveTo(int c, int target) {
  target = constrain(target, MINP[c], MAXP[c]);
  while (cur[c] != target) { setRaw(c, cur[c] + constrain(target - cur[c], -5, 5)); delay(10); }
}

void goHome() {
  for (int i = 0; i < 4; i++) { int j = ORDER_UP[i]; moveTo(j, angleToPulse(j, HOME_DEG[j])); }
  moveTo(4, GRIP_OPEN);
  Serial.println("HOME 도착");
}

void printState() {
  for (int j = 0; j < 4; j++) {
    Serial.print("J"); Serial.print(j + 1); Serial.print("=");
    Serial.print(pulseToAngle(j, cur[j]), 1); Serial.print("deg("); Serial.print(cur[j]); Serial.print(")  ");
  }
  Serial.print("J5="); Serial.println(cur[4]);
}

void selfTest() {
  struct { int j; float deg; int expect; } t[] = {
    {0, 45, 2100}, {1, 90, 890}, {2, -90, 2000}, {3, -41.2, 900}, {3, 90, 2380}
  };
  Serial.println("---- angleToPulse 자체 검사 ----");
  for (auto &c : t) {
    int p = angleToPulse(c.j, c.deg);
    Serial.print("J"); Serial.print(c.j + 1); Serial.print(" "); Serial.print(c.deg, 1);
    Serial.print("deg -> "); Serial.print(p); Serial.print("  (기대 "); Serial.print(c.expect);
    Serial.println(abs(p - c.expect) <= 1 ? ")  OK" : ")  확인 필요");
  }
}

void setup() {
  Serial.begin(115200); Serial.setTimeout(20);
  pwm.begin(); pwm.setOscillatorFrequency(27000000); pwm.setPWMFreq(50);
  for (int c = 0; c < 4; c++) { setRaw(c, angleToPulse(c, HOME_DEG[c])); delay(500); }
  setRaw(4, GRIP_OPEN);
  selfTest();
  Serial.println("준비 완료.  예) a1 45 (J1을 45도로) / g 1300 (그리퍼) / h (HOME) / p (상태)");
  printState();
}

void loop() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n'); cmd.trim();
  if (cmd.length() == 0) return;
  if (cmd.charAt(0) == 'a') {              // a<관절번호> <각도>
    int sp = cmd.indexOf(' ');
    if (sp < 0) { Serial.println("형식: a2 45"); return; }
    int j = cmd.substring(1, sp).toInt() - 1;
    float deg = cmd.substring(sp + 1).toFloat();
    if (j < 0 || j > 3) { Serial.println("관절은 1~4"); return; }
    int p = angleToPulse(j, deg);
    Serial.print("J"); Serial.print(j + 1); Serial.print(" -> "); Serial.print(deg, 1);
    Serial.print("deg = "); Serial.print(p); Serial.println("us");
    moveTo(j, p);
    printState();
  } else if (cmd.charAt(0) == 'g') {       // g <펄스>  그리퍼(J5)
    int us = cmd.substring(1).toInt();
    moveTo(4, us);                          // 1100~1360으로 자동 제한
    Serial.print("J5 -> "); Serial.println(cur[4]);
  } else if (cmd == "h") {
    goHome();
    printState();
  } else if (cmd == "p") {
    printState();
  } else {
    Serial.println("명령: a1 45 / a2 90 / a3 -90 / a4 -30 / g 1300 / h / p");
  }
}
