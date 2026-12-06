// ============================================================
// 09_sort_pick.ino   (폴더 이름도 09_sort_pick)
// 목적: 색 분류 자동 모드. 집기 구역에 큐브를 놓으면
//       빨강(ID1)은 오른쪽(-y) 자리, 파랑(ID2)은 왼쪽(+y) 자리에 나눠 놓는다
//       (08_auto_pick 기반. 시즌 1 마지막 영상용)
// 날짜: 2026-12-06
// 08에서 바뀐 점
//   1) 빨강/파랑을 한 번에 찾음 (구역 안에 먼저 보이는 큐브부터)
//   2) 색마다 놓는 자리 2개. 먼 자리부터 채워서, 옮길 때 이미 놓은 큐브 위를 지나가지 않음
//   3) 이동 순서 바꿈: 보기 자세 → 집기  = 높은 자세로 J1 먼저 돌리고 내려감
//                     놓은 뒤 → 보기 자세 = 먼저 들어 올리고 J1 돌림
//   4) 집기 구역 y를 ±40 → ±30으로 줄임 (보정 범위가 ±30, 옆 자리 큐브와 간격 확보)
//   5) 그리기 명령(l, w, s, z, d) 삭제 (메모리 확보, 이 펌웨어에서는 안 씀)
// 카메라 보정: 12/04 9점 보정 (평균 오차 1.8mm) → CA, CB
// 하드웨어: Arduino UNO + PCA9685(0x40, 50Hz), CH0~CH4 = J1~J5
//           HUSKYLENS (I2C 0x32, Color Recognition, 빨강 ID1 / 파랑 ID2)
// 시리얼: 115200, 줄 끝 New Line
//
// 좌표계 (위에서 볼 때)
//   원점 = J1 회전축이 책상과 만나는 점, x = 정면(+), y = 왼쪽(+), z = 위(+)
//
// 놓는 자리 (IK와 각도 범위로 확인한 값. 실물에서 y 명령으로 먼저 점검!)
//   빨강: R1 (100, -119)  →  R2 (150, -75)
//   파랑: B1 (100,  119)  →  B2 (150,  75)
//
// 명령
//   y           놓는 자리 4곳 위를 차례로 들러 봄 (내려가지 않음)  ← 처음엔 이것부터
//   x           분류 자동 모드 시작 / 멈춤 (빨강, 파랑 모두)
//   x 1         빨강만 자동      x 2   파랑만 자동
//   r           자리 비움 표시 (큐브를 치운 뒤)
//   f [id]      찾기만 (움직이지 않음)
//   a [id]      한 번만 찾아서 분류 자리에 놓기
//   c / m x y z 계산만 / 그 점 찍기
//   k x1 y1 x2 y2   좌표로 집어서 옮기기
//   g 1100      그리퍼   j 1120  잡기 값   q 15  큐브 높이   v 25  대기 높이   t 61  TCP
//   o           보기 자세   h  HOME   p  현재 상태
//   ※ 켜는 순서: 어댑터 -> USB -> 시리얼 모니터 -> 스위치 ON -> x
// ============================================================
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "HUSKYLENS.h"
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
HUSKYLENS camera;
bool camOK = false;

// ---------- 기하 (mm) ----------
const float L1 = 100, L2 = 80;   // 위팔, 아래팔
const float H = 95, OFF = 35;    // J2 축 높이, J1 -> J2 수평 오프셋
float tcp = 61;                  // J4 축 -> TCP
float hover = 25;                // 집기/놓기 전 대기 높이
float cubeZ = 15;                // 큐브 중심 높이 (30mm 큐브 = 15)
int gripHold = 1150;             // 잡기 값 (12/04 스펀지 패드 기준)

// ---------- 서보 보정 (11/29) ----------
const int N = 5;
const int MINP[N] = { 500,  500,  500,  800, 1000};
const int MAXP[N] = {2500, 2500, 2500, 2500, 1360};
const float ZERO_P[4] = {1500,   1980,   850,    1395};
const float K[4]      = {13.33, -12.11, -12.78,  12.01};
const float K4_UP     = 10.94;

// ---------- 각도 안전 범위 ----------
const float AMIN[4] = {-60,  0, -115, -49};
const float AMAX[4] = { 60, 95,    0,  90};

const float HOME_DEG[4] = {0, 90, -90, 0};
const int GRIP_OPEN = 1000;
const float LOOK_DEG[4] = {-60, 90, -90, 0};   // 보기 자세: 팔을 오른쪽으로 비켜 카메라 시야를 비움

// ---------- 카메라 보정 (12/04, 9점) ----------
const float CA[3] = {-0.02192, -0.45631, 231.243};
const float CB[3] = {-0.98321,  0.01041, 147.259};
const float PICK_XMIN = 140, PICK_XMAX = 175, PICK_YMAX = 40;   // 집기 구역

// ---------- 분류 자리 [색][순서] (먼 자리부터 채움) ----------
const int SLOTS = 2;
const float SLOT_X[2][SLOTS] = {{100, 145}, {100, 145}};
const float SLOT_Y[2][SLOTS] = {{-119, -85}, {119, 85}};
int filled[2] = {0, 0};          // 색별로 채운 자리 수 (r로 초기화)
int placedTotal = 0;             // 이번 전원에서 옮긴 총 개수

bool autoMode = false;
int autoWant = 0;                // 0 = 둘 다, 1 = 빨강만, 2 = 파랑만
const float STABLE_MM = 3;
int cur[N];

const char* colorName(int id) { return id == 1 ? "빨강" : "파랑"; }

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

// ---------- IK ----------
bool ik(float x, float y, float z, float a[4]) {
  float t1 = degrees(atan2(y, x));
  float r  = sqrt(x * x + y * y);
  float rp = r - OFF;
  float zp = (z + tcp) - H;
  float d2 = rp * rp + zp * zp;
  float c = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2);
  if (fabs(c) > 1) return false;
  float t3 = -degrees(acos(c));
  float e  = radians(fabs(t3));
  float t2 = degrees(atan2(zp, rp) + atan2(L2 * sin(e), L1 + L2 * cos(e)));
  float t4 = -90 - (t2 + t3);
  a[0] = t1; a[1] = t2; a[2] = t3; a[3] = t4;
  return true;
}

int checkLimits(const float a[4]) {
  for (int j = 0; j < 4; j++) if (a[j] < AMIN[j] || a[j] > AMAX[j]) return j + 1;
  return 0;
}

bool reachable(float x, float y, float z, float a[4]) { return ik(x, y, z, a) && checkLimits(a) == 0; }

void setRaw(int c, int us) { us = constrain(us, MINP[c], MAXP[c]); pwm.writeMicroseconds(c, us); cur[c] = us; }

// 관절 4개를 동시에 같은 비율로 천천히 이동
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

// 높은 자세 그대로 J1만 먼저 돌린 다음 목표로 내려감 (책상 위 큐브를 쓸고 지나가지 않게)
void approach(const float aH[4]) {
  int t[4] = {angleToPulse(0, aH[0]), cur[1], cur[2], cur[3]};
  moveAll(t);
  moveAngles(aH);
}

// 먼저 보기 자세 높이로 들어 올린 다음 J1을 돌림
void lookPose() {
  int t[4] = {cur[0], angleToPulse(1, LOOK_DEG[1]), angleToPulse(2, LOOK_DEG[2]), angleToPulse(3, LOOK_DEG[3])};
  moveAll(t);
  moveAngles(LOOK_DEG);
  delay(400);                    // 흔들림이 멈출 때까지
}

void goHome() {
  int t[4] = {cur[0], angleToPulse(1, HOME_DEG[1]), angleToPulse(2, HOME_DEG[2]), angleToPulse(3, HOME_DEG[3])};
  moveAll(t);
  moveAngles(HOME_DEG); setRaw(4, GRIP_OPEN); Serial.println(F("HOME 도착"));
}

void printState() {
  for (int j = 0; j < 4; j++) {
    Serial.print(F("J")); Serial.print(j + 1); Serial.print(F("="));
    Serial.print(pulseToAngle(j, cur[j]), 1); Serial.print(F("(")); Serial.print(cur[j]); Serial.print(F(") "));
  }
  Serial.print(F(" 빨강 자리 ")); Serial.print(filled[0]); Serial.print(F("/")); Serial.print(SLOTS);
  Serial.print(F("  파랑 자리 ")); Serial.print(filled[1]); Serial.print(F("/")); Serial.print(SLOTS);
  Serial.print(F("  총 ")); Serial.print(placedTotal); Serial.println(F("개"));
}

void printSolution(const float a[4]) {
  Serial.print(F("  각도: "));
  for (int j = 0; j < 4; j++) { Serial.print(a[j], 1); Serial.print(j < 3 ? " / " : ""); }
  Serial.print(F("   펄스: "));
  for (int j = 0; j < 4; j++) { Serial.print(angleToPulse(j, a[j])); Serial.print(j < 3 ? " / " : ""); }
  Serial.println();
}

int parseNums(String s, float out[], int maxn) {
  s.trim();
  int n = 0;
  while (s.length() > 0 && n < maxn) {
    int sp = s.indexOf(' ');
    String tok = (sp < 0) ? s : s.substring(0, sp);
    out[n++] = tok.toFloat();
    if (sp < 0) break;
    s = s.substring(sp + 1); s.trim();
  }
  return n;
}

// ---------- 그리퍼 ----------
void gripTo(int us) {
  us = constrain(us, MINP[4], MAXP[4]);
  while (cur[4] != us) { setRaw(4, cur[4] + constrain(us - cur[4], -5, 5)); delay(10); }
}

void releaseGrip() {                        // SG90 스톨 우회: 신호를 잠깐 끊었다가 열기
  pwm.setPWM(4, 0, 4096);
  delay(100);
  setRaw(4, cur[4]);
  gripTo(GRIP_OPEN);
}

// A(x1,y1)의 큐브를 집어서 B(x2,y2)에 놓기. 성공하면 true
bool pickPlace(float x1, float y1, float x2, float y2) {
  float aH1[4], aT1[4], aH2[4], aT2[4];
  bool ok = reachable(x1, y1, cubeZ + hover, aH1) && reachable(x1, y1, cubeZ, aT1) &&
            reachable(x2, y2, cubeZ + hover, aH2) && reachable(x2, y2, cubeZ, aT2);
  if (!ok) { Serial.println(F("  범위 밖 → 옮기지 않음")); return false; }
  Serial.print(F("집기 (")); Serial.print(x1, 0); Serial.print(F(", ")); Serial.print(y1, 0);
  Serial.print(F(") → 놓기 (")); Serial.print(x2, 0); Serial.print(F(", ")); Serial.print(y2, 0); Serial.println(F(")"));

  gripTo(GRIP_OPEN);
  approach(aH1); delay(300);                // J1 먼저 돌리고 A 위로
  moveAngles(aT1); delay(300);              // 내려가기
  gripTo(gripHold); delay(400);             // 잡기
  moveAngles(aH1); delay(200);              // 들어 올리기
  moveAngles(aH2); delay(300);              // B 위로 (같은 쪽 먼 자리부터 채워서 놓인 큐브 위를 안 지나감)
  moveAngles(aT2); delay(300);              // 내려놓기
  releaseGrip(); delay(200);                // 놓기
  moveAngles(aH2);                          // 올라가기
  return true;
}

// 그 색을 놓을 다음 자리. 다 찼으면 false
bool nextSlot(int id, float &x, float &y) {
  int c = id - 1;
  if (filled[c] >= SLOTS) return false;
  x = SLOT_X[c][filled[c]]; y = SLOT_Y[c][filled[c]];
  return true;
}

// 집어서 그 색 자리에 놓고 자리 수를 올림
bool sortOne(int id, float x, float y) {
  float sx, sy;
  if (!nextSlot(id, sx, sy)) {
    Serial.print(F("  ")); Serial.print(colorName(id)); Serial.println(F(" 자리가 다 참 → 큐브를 치우고 r"));
    return false;
  }
  if (!pickPlace(x, y, sx, sy)) return false;
  filled[id - 1]++; placedTotal++;
  Serial.print(F("  ")); Serial.print(colorName(id)); Serial.println(F(" 자리에 놓음"));
  printState();
  return true;
}

// 좌표 하나 처리. doMove=false면 계산만
void handlePoint(float x, float y, float z, bool doMove) {
  float aT[4], aH[4];
  Serial.print(F("목표 (")); Serial.print(x, 1); Serial.print(F(", ")); Serial.print(y, 1);
  Serial.print(F(", ")); Serial.print(z, 1); Serial.println(F(")"));
  if (!ik(x, y, z, aT)) { Serial.println(F("  도달 불가 (팔 길이 밖)")); return; }
  printSolution(aT);
  int bad = checkLimits(aT);
  if (bad) { Serial.print(F("  범위 밖: J")); Serial.println(bad); return; }
  if (!ik(x, y, z + hover, aH) || checkLimits(aH)) { Serial.println(F("  대기점 불가 → v 10 처럼 낮춰보기")); return; }
  if (!doMove) { Serial.println(F("  계산만 함 (움직이려면 m)")); return; }
  approach(aH); delay(300);
  moveAngles(aT); delay(800);
  moveAngles(aH);
  Serial.println(F("  완료"));
  printState();
}

// 놓는 자리 4곳 위를 차례로 들러 보기 (내려가지 않음)
void slotTour() {
  for (int c = 0; c < 2; c++) {
    for (int s = 0; s < SLOTS; s++) {
      float a[4];
      Serial.print(colorName(c + 1)); Serial.print(F(" 자리 ")); Serial.print(s + 1);
      Serial.print(F(" (")); Serial.print(SLOT_X[c][s], 0); Serial.print(F(", ")); Serial.print(SLOT_Y[c][s], 0); Serial.print(F(")"));
      if (!reachable(SLOT_X[c][s], SLOT_Y[c][s], cubeZ + hover, a) || !reachable(SLOT_X[c][s], SLOT_Y[c][s], cubeZ, a)) {
        Serial.println(F("  범위 밖!")); continue;
      }
      reachable(SLOT_X[c][s], SLOT_Y[c][s], cubeZ + hover, a);
      approach(a); delay(1200);
      Serial.println(F("  OK"));
      lookPose();
    }
  }
  Serial.println(F("자리 점검 끝. 카메라 거치대나 선에 닿는 자리가 있으면 SLOT_X/Y를 고쳐줘"));
}

// ---------- 카메라 ----------
bool inZone(float x, float y) { return x >= PICK_XMIN && x <= PICK_XMAX && fabs(y) <= PICK_YMAX; }

void pxToRobot(float px, float py, float &x, float &y) {
  x = CA[0] * px + CA[1] * py + CA[2];
  y = CB[0] * px + CB[1] * py + CB[2];
}

bool wanted(int id, int want) {
  if (id != 1 && id != 2) return false;
  if (want != 0 && id != want) return false;
  return filled[id - 1] < SLOTS;   // 자리가 다 찬 색은 무시
}

// 구역 안 큐브 하나를 골라 최대 10번 읽어 평균. want: 0 = 빨강/파랑 아무거나
// 반환: 읽은 횟수 (0이면 없음), id에 고른 색
int readAny(int want, int &id, float &px, float &py) {
  long sx = 0, sy = 0;
  int n = 0;
  id = 0;
  for (int tries = 0; tries < 30 && n < 10; tries++) {
    if (id == 0 && tries >= 6) break;        // 아무것도 없으면 빨리 끝냄 (반응 속도)
    if (camera.request()) {
      bool got = false;
      while (camera.available()) {
        HUSKYLENSResult r = camera.read();
        if (got || r.command != COMMAND_RETURN_BLOCK) continue;
        if (id == 0 ? !wanted(r.ID, want) : r.ID != id) continue;
        float x, y;
        pxToRobot(r.xCenter, r.yCenter, x, y);
        if (!inZone(x, y)) continue;         // 놓아 둔 큐브 등 구역 밖은 무시
        if (id == 0) id = r.ID;
        sx += r.xCenter; sy += r.yCenter; n++; got = true;
      }
    }
    delay(40);
  }
  if (n > 0) { px = (float)sx / n; py = (float)sy / n; }
  return n;
}

// a 명령: 한 번 찾아서 분류
void findAndSort(int want, bool doMove) {
  if (!camOK) { Serial.println(F("  카메라 연결 안 됨")); return; }
  lookPose();
  int id; float px, py, x, y;
  int n = readAny(want, id, px, py);
  if (n == 0) { Serial.println(F("  집기 구역(x 140~170, y -30~30)에 큐브 없음")); return; }
  pxToRobot(px, py, x, y);
  Serial.print(F("  ")); Serial.print(colorName(id));
  Serial.print(F("  px=")); Serial.print(px, 1); Serial.print(F(" py=")); Serial.print(py, 1);
  Serial.print(F("  ->  x=")); Serial.print(x, 1); Serial.print(F(" y=")); Serial.print(y, 1);
  Serial.print(F(" mm  (")); Serial.print(n); Serial.println(F("회 평균)"));
  if (doMove) { sortOne(id, x, y); lookPose(); }
}

// ---------- 자동 분류 ----------
void autoStep() {
  int id, id2; float px, py, x1, y1, x2, y2;
  if (readAny(autoWant, id, px, py) < 5) return;          // 없거나 잠깐만 보임
  pxToRobot(px, py, x1, y1);
  delay(400);                                             // 손이 빠질 시간
  if (readAny(id, id2, px, py) < 5) return;               // 같은 색을 다시 읽기
  pxToRobot(px, py, x2, y2);
  if (fabs(x1 - x2) > STABLE_MM || fabs(y1 - y2) > STABLE_MM) return;   // 아직 움직이는 중
  float x = (x1 + x2) / 2, y = (y1 + y2) / 2;
  Serial.print(F("[분류] ")); Serial.print(colorName(id)); Serial.print(F(" 발견  x=")); Serial.print(x, 1);
  Serial.print(F(" y=")); Serial.print(y, 1); Serial.println(F(" mm"));
  sortOne(id, x, y);
  lookPose();
  if (filled[0] >= SLOTS && filled[1] >= SLOTS) {
    autoMode = false;
    Serial.println(F("[분류] 자리가 모두 참 → 자동 멈춤. 큐브를 치우고 r, 다시 x"));
    return;
  }
  delay(600);                                             // 다음 큐브를 놓을 시간
  Serial.println(F("[분류] 대기 중 - 큐브를 구역 안에 놓아줘"));
}

void setup() {
  Serial.begin(115200); Serial.setTimeout(20);
  pwm.begin(); pwm.setOscillatorFrequency(27000000); pwm.setPWMFreq(50);
  for (int c = 0; c < 4; c++) { setRaw(c, angleToPulse(c, HOME_DEG[c])); delay(500); }
  setRaw(4, GRIP_OPEN);
  for (int i = 0; i < 5 && !camOK; i++) { camOK = camera.begin(Wire); if (!camOK) delay(300); }
  Serial.println(camOK ? F("HUSKYLENS 연결됨") : F("HUSKYLENS 연결 실패 (팔 명령은 사용 가능)"));
  Serial.println(F("09_sort_pick 준비.  처음엔 y(자리 점검) → x(분류 시작)"));
  printState();
}

void loop() {
  if (!Serial.available()) { if (autoMode && camOK) autoStep(); return; }
  String cmd = Serial.readStringUntil('\n'); cmd.trim();
  if (cmd.length() == 0) return;
  char k = cmd.charAt(0);
  float v[4];
  int n = parseNums(cmd.substring(1), v, 4);

  if (k == 'x') {
    autoMode = !autoMode;
    autoWant = (n >= 1) ? (int)v[0] : 0;
    if (autoMode) {
      lookPose();
      Serial.print(F("[분류] 시작 ("));
      Serial.print(autoWant == 0 ? F("빨강+파랑") : (autoWant == 1 ? F("빨강만") : F("파랑만")));
      Serial.println(F(") - 큐브를 구역 안에 놓아줘"));
    } else Serial.println(F("[분류] 멈춤"));
  } else if (k == 'r') {
    filled[0] = filled[1] = 0;
    Serial.println(F("자리 비움 표시 완료")); printState();
  } else if (k == 'y') {
    slotTour();
  } else if (k == 'f' || k == 'a') {
    int want = (n >= 1) ? (int)v[0] : 0;
    findAndSort(want, k == 'a');
  } else if (k == 'c' || k == 'm') {
    if (n < 3) { Serial.println(F("형식: m 150 0 15")); return; }
    handlePoint(v[0], v[1], v[2], k == 'm');
  } else if (k == 'k') {
    if (n < 4) { Serial.println(F("형식: k 150 0 100 119")); return; }
    if (pickPlace(v[0], v[1], v[2], v[3])) { Serial.println(F("  옮기기 완료")); printState(); }
  } else if (k == 'g') {
    if (n < 1) { Serial.println(F("형식: g 1100")); return; }
    gripTo((int)v[0]); Serial.print(F("J5 -> ")); Serial.println(cur[4]);
  } else if (k == 'j') {
    gripHold = constrain((int)v[0], MINP[4], MAXP[4]);
    Serial.print(F("잡기 값 = ")); Serial.println(gripHold);
  } else if (k == 'q') {
    cubeZ = v[0]; Serial.print(F("큐브 높이 = ")); Serial.println(cubeZ, 1);
  } else if (k == 'v') {
    hover = v[0]; Serial.print(F("대기 높이 = ")); Serial.println(hover, 1);
  } else if (k == 't') {
    tcp = v[0]; Serial.print(F("TCP = ")); Serial.println(tcp, 1);
  } else if (k == 'o') {
    lookPose(); Serial.println(F("보기 자세")); printState();
  } else if (k == 'h') {
    goHome(); printState();
  } else if (k == 'p') {
    printState();
  } else {
    Serial.println(F("명령: y / x [1|2] / r / f [id] / a [id] / c,m x y z / k x1 y1 x2 y2 / g / j / q / v / t / o / h / p"));
  }
}