// ============================================================
// 07_ik_move.ino   (폴더 이름도 07_ik_move)
// 목적: 좌표(x, y, z mm)를 입력하면 IK로 각도를 계산해 펜 끝(TCP)을 그 점으로 보낸다
// 날짜: 2026-12-02
// 보정값: docs/calibration.md (11/29), J3는 -110도까지 높이로 확인 (12/02)
// IK 공식: Python ik_check.py와 같음 (12/02 검증: r150 -> 25.0 / -97.2 / -17.7)
// 하드웨어: Arduino UNO + PCA9685(0x40, 50Hz), CH0~CH4 = J1~J5
// 시리얼: 115200, 줄 끝 New Line
//
// 좌표계 (위에서 볼 때)
//   원점 = J1 회전축이 책상과 만나는 점
//   x = 정면(+), y = 왼쪽(+), z = 책상에서 위로(+)
//   펜(그리퍼)은 항상 수직 아래를 향함
//
// 명령
//   c 150 0 0   계산만 (움직이지 않음)  ← 처음엔 이것부터
//   m 150 0 0   그 점 위 30mm로 갔다가 내려가서 찍고, 다시 30mm 위로
//   t 61        TCP 길이(mm) 변경 (펜을 달면 J4 축~펜 끝 길이로)
//   g 1300      그리퍼 (1100 열림, 최대 1360)
//   h           HOME
//   p           현재 상태
// ============================================================
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

// ---------- 기하 (mm) ----------
const float L1 = 100, L2 = 80;   // 위팔, 아래팔 (축 중심 ~ 축 중심)
const float H = 95, OFF = 35;    // J2 축 높이, J1 -> J2 수평 오프셋
float tcp = 61;                  // J4 축 -> TCP (펜 달면 t 명령으로 변경)
const float HOVER = 30;          // 찍기 전 대기 높이

// ---------- 서보 보정 (11/29) ----------
const int N = 5;
const int MINP[N] = { 500,  500,  500,  800, 1100};
const int MAXP[N] = {2500, 2500, 2500, 2500, 1360};
const float ZERO_P[4] = {1500,   1980,   850,    1395};
const float K[4]      = {13.33, -12.11, -12.78,  12.01};
const float K4_UP     = 10.94;

// ---------- 각도 안전 범위 (검증한 범위 기준) ----------
const float AMIN[4] = {-60,  0, -115, -49};
const float AMAX[4] = { 60, 95,    0,  90};

const float HOME_DEG[4] = {0, 90, -90, 0};
const int GRIP_OPEN = 1100;
int cur[N];

int angleToPulse(int j, float deg) {
  float k = K[j];
  if (j == 3 && deg >= 0) k = K4_UP;
  int p = (int)lround(ZERO_P[j] + k * deg);
  return constrain(p, MINP[j], MAXP[j]);
}

float pulseToAngle(int j, int us) {
  float k = K[j];
  if (j == 3 && us >= ZERO_P[3]) k = K4_UP;
  return (us - ZERO_P[j]) / k;
}

// ---------- IK: TCP 목표(mm) -> 각도(도). 성공하면 true ----------
bool ik(float x, float y, float z, float a[4]) {
  float t1 = degrees(atan2(y, x));
  float r  = sqrt(x * x + y * y);
  float rp = r - OFF;            // J2 축 기준 손목 수평 거리
  float zp = (z + tcp) - H;      // J2 축 기준 손목 높이 차
  float d2 = rp * rp + zp * zp;

  float c = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2);   // 코사인 법칙
  if (fabs(c) > 1) return false;                 // 팔이 안 닿음

  float t3 = -degrees(acos(c));                        // 팔꿈치 아래로 꺾는 해 (음수)

  float e  = radians(fabs(t3));
  float t2 = degrees(atan2(zp, rp) + atan2(L2 * sin(e), L1 + L2 * cos(e)));

  float t4 = -90 - (t2 + t3);                    // 펜 수직
  a[0] = t1; a[1] = t2; a[2] = t3; a[3] = t4;
  return true;
}

// 범위 검사. 벗어난 관절이 있으면 그 번호(1~4), 없으면 0
int checkLimits(const float a[4]) {
  for (int j = 0; j < 4; j++) if (a[j] < AMIN[j] || a[j] > AMAX[j]) return j + 1;
  return 0;
}

void setRaw(int c, int us) { us = constrain(us, MINP[c], MAXP[c]); pwm.writeMicroseconds(c, us); cur[c] = us; }

// 관절 4개를 동시에, 같은 비율로 천천히 이동 (가장 많이 움직이는 관절 기준 5us / 10ms)
void moveAll(const int target[4]) {
  int start[4], maxd = 0;
  for (int j = 0; j < 4; j++) { start[j] = cur[j]; maxd = max(maxd, abs(target[j] - start[j])); }
  int steps = max(1, maxd / 5);
  for (int s = 1; s <= steps; s++) {
    for (int j = 0; j < 4; j++) setRaw(j, start[j] + (long)(target[j] - start[j]) * s / steps);
    delay(10);
  }
}

void moveAngles(const float a[4]) {
  int t[4];
  for (int j = 0; j < 4; j++) t[j] = angleToPulse(j, a[j]);
  moveAll(t);
}

void goHome() { moveAngles(HOME_DEG); setRaw(4, GRIP_OPEN); Serial.println("HOME 도착"); }

void printState() {
  for (int j = 0; j < 4; j++) {
    Serial.print("J"); Serial.print(j + 1); Serial.print("=");
    Serial.print(pulseToAngle(j, cur[j]), 1); Serial.print("("); Serial.print(cur[j]); Serial.print(") ");
  }
  Serial.print(" TCP="); Serial.println(tcp, 1);
}

void printSolution(const float a[4]) {
  Serial.print("  각도: ");
  for (int j = 0; j < 4; j++) { Serial.print(a[j], 1); Serial.print(j < 3 ? " / " : ""); }
  Serial.print("   펄스: ");
  for (int j = 0; j < 4; j++) { Serial.print(angleToPulse(j, a[j])); Serial.print(j < 3 ? " / " : ""); }
  Serial.println();
}

// 좌표 하나 처리. doMove=false면 계산만
void handlePoint(float x, float y, float z, bool doMove) {
  float aT[4], aH[4];
  Serial.print("목표 ("); Serial.print(x, 1); Serial.print(", "); Serial.print(y, 1);
  Serial.print(", "); Serial.print(z, 1); Serial.println(")");

  if (!ik(x, y, z, aT)) { Serial.println("  도달 불가 (팔 길이 밖)"); return; }
  printSolution(aT);
  int bad = checkLimits(aT);
  if (bad) { Serial.print("  범위 밖: J"); Serial.println(bad); return; }

  if (!ik(x, y, z + HOVER, aH) || checkLimits(aH)) { Serial.println("  대기점(30mm 위) 불가"); return; }
  if (!doMove) { Serial.println("  계산만 함 (움직이려면 m)"); return; }

  moveAngles(aH);  delay(300);   // 위에서 대기
  moveAngles(aT);  delay(800);   // 내려가서 찍기
  moveAngles(aH);                // 다시 위로
  Serial.println("  완료");
  printState();
}

void setup() {
  Serial.begin(115200); Serial.setTimeout(20);
  pwm.begin(); pwm.setOscillatorFrequency(27000000); pwm.setPWMFreq(50);
  for (int c = 0; c < 4; c++) { setRaw(c, angleToPulse(c, HOME_DEG[c])); delay(500); }
  setRaw(4, GRIP_OPEN);
  Serial.println("07_ik_move 준비.  c 150 0 0 (계산만) / m 150 0 0 (이동) / t 61 / g 1300 / h / p");
  printState();
}

void loop() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n'); cmd.trim();
  if (cmd.length() == 0) return;
  char k = cmd.charAt(0);

  if (k == 'c' || k == 'm') {
    float x, y, z;
    // Arduino의 sscanf는 float를 못 읽어서 공백으로 직접 나눔
    String s = cmd.substring(1); s.trim();
    int a = s.indexOf(' '); int b = s.indexOf(' ', a + 1);
    if (a < 0 || b < 0) { Serial.println("형식: m 150 0 0"); return; }
    x = s.substring(0, a).toFloat();
    y = s.substring(a + 1, b).toFloat();
    z = s.substring(b + 1).toFloat();
    handlePoint(x, y, z, k == 'm');
  } else if (k == 'g') {                    // g 1300  그리퍼 (1100 열림 ~ 1360)
    int us = constrain((int)cmd.substring(1).toInt(), MINP[4], MAXP[4]);
    while (cur[4] != us) { setRaw(4, cur[4] + constrain(us - cur[4], -5, 5)); delay(10); }
    Serial.print("J5 -> "); Serial.println(cur[4]);
  } else if (k == 't') {
    tcp = cmd.substring(1).toFloat();
    Serial.print("TCP = "); Serial.println(tcp, 1);
  } else if (cmd == "h") {
    goHome(); printState();
  } else if (cmd == "p") {
    printState();
  } else {
    Serial.println("명령: c 150 0 0 / m 150 0 0 / t 61 / g 1300 / h / p");
  }
}