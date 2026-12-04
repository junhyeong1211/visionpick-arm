// ============================================================
// 08_auto_pick.ino   (폴더 이름도 08_auto_pick)
// 목적: 자동 모드. 빨강(ID1)이 집기 구역에 놓이면 스스로 집어서 (100, -119)에 놓고 보기 자세로 돌아온다
//       (07_vision_pick 기반. #5 촬영용)
// 날짜: 2026-12-04 (05에서 추가: 카메라 f, 자동 집기 a, 보기 자세 o / 그리퍼 열림 1000, 잡기 1120)
// 카메라 보정: 12/04 9점 보정 (평균 오차 1.8mm, 최대 2.9mm) → CA, CB 계수
// 보정값: docs/calibration.md (11/29), J3는 -110도까지 높이로 확인 (12/02)
// IK 공식: Python ik_check.py와 같음 (12/02 검증: r150 -> 25.0 / -97.2 / -17.7)
// 하드웨어: Arduino UNO + PCA9685(0x40, 50Hz), CH0~CH4 = J1~J5
//           HUSKYLENS (I2C 0x32, Color Recognition, 빨강 ID1 / 파랑 ID2)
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
//   g 1100      그리퍼 (1000 열림, 최대 1360)
//   v 10        대기 높이(mm) 변경 (기본 25)
//   l 150 -20 150 20        펜을 댄 채 직선 긋기 (끝에 z를 붙이면 높이 지정: l 150 -20 150 20 1)
//   s 160 0 22              별 그리기: 중심 x y, 반지름 R (꼭짓점까지)
//   s 160 0 22 180 0.5      ... 회전(도, 기본 180 = 한 꼭짓점이 로봇 쪽), 높이 z(기본 0)
//   w 138 0 178 -13 153 21 153 -21 178 13   점 5개를 입력한 순서대로 잇고 첫 점으로 닫기 (별 순서로 주면 별)
//   z 0.5       w로 그릴 때 펜 높이
//   d 40        그리기 속도: 1mm마다 대기(ms). 기본 40, 클수록 천천히
//   k 140 -60 140 60   (140,-60)의 큐브를 집어서 (140,60)에 놓기. TCP 61, v 25 권장
//   q 15        잡는 높이 (기본 15 = 30mm 큐브 중심)
//   j 1120      잡기 값 (물체에 닿는 값 + 20~30, 최대 1360)
//
//   [카메라 명령 - 07에서 추가]
//   o           보기 자세 (팔을 카메라 시야 밖으로 비킴)
//   f           빨강(ID1) 찾아서 좌표만 출력 (움직이지 않음)  ← 처음엔 이것부터
//   f 2         파랑(ID2) 찾기
//   a           빨강을 찾아서 기본 놓는 곳(155, -60)으로 옮기기
//   a 2         파랑을 찾아서 옮기기
//   a 1 150 60  빨강을 찾아서 (150, 60)에 놓기
//
//   [자동 모드 - 08에서 추가]
//   x           자동 모드 시작 / 멈춤 (켜면 보기 자세로 가서 빨강을 기다림)
//   ※ 켜는 순서: 어댑터 -> USB -> 시리얼 모니터 -> 스위치 ON -> x
//   ※ 시리얼 모니터를 다시 열면 아두이노가 리셋돼서 t, v가 기본값으로 돌아감
//   h           HOME
//   p           현재 상태
// ============================================================
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "HUSKYLENS.h"
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
HUSKYLENS camera;
bool camOK = false;

// ---------- 기하 (mm) ----------
const float L1 = 100, L2 = 80;   // 위팔, 아래팔 (축 중심 ~ 축 중심)
const float H = 95, OFF = 35;    // J2 축 높이, J1 -> J2 수평 오프셋
float tcp = 61;                  // J4 축 -> TCP (펜 달면 t 명령으로 변경)
float hover = 25;                // 찍기 전 대기 높이 (v 명령으로 변경)
float zDraw = 0;                 // w 명령으로 그릴 때 펜 높이 (z 명령으로 변경)
float cubeZ = 15;                // k 명령: 큐브 중심 높이 (30mm 큐브 = 15)
int gripHold = 1200;             // 잡기 값 (12/04 스펀지 패드 기준). 물체마다 j 명령으로 변경

// ---------- 서보 보정 (11/29) ----------
const int N = 5;
const int MINP[N] = { 500,  500,  500,  800, 1000};   // J5 열림 1000까지 (12/04)
const int MAXP[N] = {2500, 2500, 2500, 2500, 1360};
const float ZERO_P[4] = {1500,   1980,   850,    1395};
const float K[4]      = {13.33, -12.11, -12.78,  12.01};
const float K4_UP     = 10.94;

// ---------- 각도 안전 범위 (검증한 범위 기준) ----------
const float AMIN[4] = {-60,  0, -115, -49};
const float AMAX[4] = { 60, 95,    0,  90};

const float HOME_DEG[4] = {0, 90, -90, 0};
const int GRIP_OPEN = 1000;      // 12/04: 1000에서 30mm 큐브가 여유 있게 들어감
const float LOOK_DEG[4] = {-60, 90, -90, 0};   // 보기 자세: 팔을 오른쪽(-y)으로 비켜 카메라 시야를 비움

// ---------- 카메라 보정 (12/04, 9점, calib_fit.py) ----------
// 로봇 x = CA0*px + CA1*py + CA2,  로봇 y = CB0*px + CB1*py + CB2
const float CA[3] = {-0.02192, -0.45631, 231.243};
const float CB[3] = {-0.98321,  0.01041, 147.259};
// 자동 집기를 허용하는 구역 (보정한 범위 + 약간의 여유)
const float PICK_XMIN = 140, PICK_XMAX = 170, PICK_YMAX = 40;
float placeX = 100, placeY = -119;               // 놓는 곳 (J1 -50도, 카메라 시야 밖)
bool autoMode = false;                           // x 명령으로 켜고 끔
const float STABLE_MM = 3;                       // 두 번 읽은 위치 차이가 이보다 작으면 '멈춰 있음'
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

void goHome() { moveAngles(HOME_DEG); setRaw(4, GRIP_OPEN); Serial.println(F("HOME 도착")); }

void printState() {
  for (int j = 0; j < 4; j++) {
    Serial.print(F("J")); Serial.print(j + 1); Serial.print(F("="));
    Serial.print(pulseToAngle(j, cur[j]), 1); Serial.print(F("(")); Serial.print(cur[j]); Serial.print(F(") "));
  }
  Serial.print(F(" TCP=")); Serial.print(tcp, 1); Serial.print(F(" 대기=")); Serial.print(hover, 1); Serial.print(F(" 펜높이=")); Serial.println(zDraw, 1);
}

void printSolution(const float a[4]) {
  Serial.print(F("  각도: "));
  for (int j = 0; j < 4; j++) { Serial.print(a[j], 1); Serial.print(j < 3 ? " / " : ""); }
  Serial.print(F("   펄스: "));
  for (int j = 0; j < 4; j++) { Serial.print(angleToPulse(j, a[j])); Serial.print(j < 3 ? " / " : ""); }
  Serial.println();
}


// ---------- 그리기 (12/02 추가) ----------
const float SEG = 1.0;       // 선을 나누는 간격 (mm)
int drawDelay = 40;          // 작은 점 하나마다 추가 대기 (ms). d 명령으로 변경. 클수록 천천히·덜 흔들림

// 그 점에 갈 수 있고 각도 범위 안이면 true
bool reachable(float x, float y, float z, float a[4]) {
  return ik(x, y, z, a) && checkLimits(a) == 0;
}

// 직선 전체가 갈 수 있는지 미리 검사 (1mm 간격)
bool lineOK(float x0, float y0, float x1, float y1, float z) {
  float a[4];
  float L = sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
  int n = max(1, (int)ceil(L / SEG));
  for (int k = 0; k <= n; k++) {
    float t = (float)k / n;
    if (!reachable(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, z, a)) return false;
  }
  return true;
}

// 펜을 댄 채로 직선 긋기: 1mm마다 IK를 다시 풀어서 이동
void drawLine(float x0, float y0, float x1, float y1, float z) {
  float a[4];
  float L = sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
  int n = max(1, (int)ceil(L / SEG));
  for (int k = 1; k <= n; k++) {
    float t = (float)k / n;
    if (!reachable(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, z, a)) { Serial.println(F("  중간에 범위 밖 → 멈춤")); return; }
    moveAngles(a);
    delay(drawDelay);
  }
}

// 점들을 차례로 잇는 선 (pts[0] -> pts[1] -> ... -> pts[n-1])
void drawPath(float px[], float py[], int n, float z) {
  float aH[4], aT[4];
  for (int i = 0; i < n - 1; i++) {
    if (!lineOK(px[i], py[i], px[i + 1], py[i + 1], z)) {
      Serial.print(F("  ")); Serial.print(i + 1); Serial.println(F("번째 선이 범위 밖 → 그리지 않음 (R을 줄이거나 중심을 옮기기)"));
      return;
    }
  }
  if (!reachable(px[0], py[0], z + hover, aH)) { Serial.println(F("  시작점 위 대기점 불가 → v 10 처럼 낮춰보기")); return; }
  reachable(px[0], py[0], z, aT);

  moveAngles(aH); delay(300);              // 시작점 위에서 대기
  moveAngles(aT); delay(300);              // 펜 내리기
  for (int i = 0; i < n - 1; i++) drawLine(px[i], py[i], px[i + 1], py[i + 1], z);
  delay(200);
  float aE[4];
  if (reachable(px[n - 1], py[n - 1], z + hover, aE)) moveAngles(aE);   // 펜 들기
  Serial.println(F("  그리기 완료"));
  printState();
}

// 문자열에서 숫자 여러 개 읽기 (공백 구분). 읽은 개수 반환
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

// ---------- 물체 옮기기 (12/03 추가) ----------
void gripTo(int us) {                       // 그리퍼 천천히
  us = constrain(us, MINP[4], MAXP[4]);
  while (cur[4] != us) { setRaw(4, cur[4] + constrain(us - cur[4], -5, 5)); delay(10); }
}

void releaseGrip() {                        // SG90 스톨 우회: 신호를 잠깐 끊었다가 열기
  pwm.setPWM(4, 0, 4096);                   // 완전 OFF
  delay(100);
  setRaw(4, cur[4]);
  gripTo(GRIP_OPEN);
}

// A(x1,y1)의 큐브를 집어서 B(x2,y2)에 놓기
void pickPlace(float x1, float y1, float x2, float y2) {
  float aH1[4], aT1[4], aH2[4], aT2[4];
  bool ok = reachable(x1, y1, cubeZ + hover, aH1) && reachable(x1, y1, cubeZ, aT1) &&
            reachable(x2, y2, cubeZ + hover, aH2) && reachable(x2, y2, cubeZ, aT2);
  if (!ok) { Serial.println(F("  범위 밖 → 옮기지 않음 (v 25, 좌표 확인)")); return; }
  Serial.print(F("집기 (")); Serial.print(x1, 0); Serial.print(F(", ")); Serial.print(y1, 0);
  Serial.print(F(") → 놓기 (")); Serial.print(x2, 0); Serial.print(F(", ")); Serial.print(y2, 0); Serial.println(F(")"));

  gripTo(GRIP_OPEN);
  moveAngles(aH1); delay(300);              // A 위
  moveAngles(aT1); delay(300);              // 내려가기
  gripTo(gripHold); delay(400);            // 잡기
  moveAngles(aH1); delay(200);              // 들어 올리기
  moveAngles(aH2); delay(300);              // B 위로 이동
  moveAngles(aT2); delay(300);              // 내려놓기
  releaseGrip(); delay(200);                // 놓기
  moveAngles(aH2);                          // 올라가기
  Serial.println(F("  옮기기 완료"));
  printState();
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

  if (!ik(x, y, z + hover, aH) || checkLimits(aH)) { Serial.print(F("  대기점(")); Serial.print(hover, 0); Serial.println(F("mm 위) 불가 → v 10 처럼 낮춰보기")); return; }
  if (!doMove) { Serial.println(F("  계산만 함 (움직이려면 m)")); return; }

  moveAngles(aH);  delay(300);   // 위에서 대기
  moveAngles(aT);  delay(800);   // 내려가서 찍기
  moveAngles(aH);                // 다시 위로
  Serial.println(F("  완료"));
  printState();
}

// ---------- 카메라 (12/04 추가) ----------
void lookPose() { moveAngles(LOOK_DEG); delay(400); }   // 400ms: 팔 흔들림이 멈출 때까지

// id 물체 중에서 '집기 구역 안에 있는 첫 번째 물체'의 중심을 최대 10번 읽어 평균 픽셀값을 구한다
// 반환: 읽은 횟수 (0이면 못 찾음). 구역 밖 물체(내려놓은 큐브 등)는 무시하고, outSeen에 표시
bool inZone(float x, float y) { return x >= PICK_XMIN && x <= PICK_XMAX && fabs(y) <= PICK_YMAX; }
void pxToRobot(float px, float py, float &x, float &y);
int readTarget(int id, float &px, float &py, bool &outSeen) {
  long sx = 0, sy = 0;
  int n = 0;
  outSeen = false;
  for (int tries = 0; tries < 30 && n < 10; tries++) {
    if (camera.request()) {
      bool got = false;
      while (camera.available()) {
        HUSKYLENSResult r = camera.read();
        if (got || r.command != COMMAND_RETURN_BLOCK || r.ID != id) continue;
        float x, y;
        pxToRobot(r.xCenter, r.yCenter, x, y);
        if (inZone(x, y)) { sx += r.xCenter; sy += r.yCenter; n++; got = true; }
        else outSeen = true;
      }
    }
    delay(40);
  }
  if (n > 0) { px = (float)sx / n; py = (float)sy / n; }
  return n;
}

// 픽셀 -> 로봇 좌표(mm). 9점 보정으로 구한 아핀 변환
void pxToRobot(float px, float py, float &x, float &y) {
  x = CA[0] * px + CA[1] * py + CA[2];
  y = CB[0] * px + CB[1] * py + CB[2];
}

// 찾기: 보기 자세 -> 읽기 -> 변환. 성공하면 true
bool findTarget(int id, float &x, float &y) {
  if (!camOK) { Serial.println(F("  카메라 연결 안 됨")); return false; }
  lookPose();
  float px, py;
  bool outSeen;
  int n = readTarget(id, px, py, outSeen);
  if (n == 0) {
    Serial.print(F("  ID")); Serial.print(id);
    Serial.println(outSeen ? F(" 은 보이지만 집기 구역 밖 (x 140~170, y -40~40)") : F(" 안 보임"));
    return false;
  }
  pxToRobot(px, py, x, y);
  Serial.print(F("  ID")); Serial.print(id);
  Serial.print(F("  px=")); Serial.print(px, 1); Serial.print(F(" py=")); Serial.print(py, 1);
  Serial.print(F("  ->  x=")); Serial.print(x, 1); Serial.print(F(" y=")); Serial.print(y, 1);
  Serial.print(F(" mm  (")); Serial.print(n); Serial.println(F("회 평균)"));
  return true;
}

// ---------- 자동 모드 (08) ----------
// 보기 자세에서 빨강을 두 번 읽어 위치가 같으면(손이 빠지고 큐브가 멈춤) 집어서 옮긴다
void autoStep() {
  float px, py, x1, y1, x2, y2;
  bool outSeen;
  if (readTarget(1, px, py, outSeen) < 5) return;        // 안 보이거나 잠깐만 보임
  pxToRobot(px, py, x1, y1);
  delay(500);                                             // 손이 빠질 시간
  if (readTarget(1, px, py, outSeen) < 5) return;
  pxToRobot(px, py, x2, y2);
  if (fabs(x1 - x2) > STABLE_MM || fabs(y1 - y2) > STABLE_MM) return;   // 아직 움직이는 중
  float x = (x1 + x2) / 2, y = (y1 + y2) / 2;
  Serial.print(F("[자동] 빨강 발견  x=")); Serial.print(x, 1);
  Serial.print(F(" y=")); Serial.print(y, 1); Serial.println(F(" mm"));
  pickPlace(x, y, placeX, placeY);
  lookPose();
  delay(800);                                             // 다음 큐브를 놓을 시간
  Serial.println(F("[자동] 대기 중 - 빨강 큐브를 구역 안에 놓아줘"));
}

void setup() {
  Serial.begin(115200); Serial.setTimeout(20);
  pwm.begin(); pwm.setOscillatorFrequency(27000000); pwm.setPWMFreq(50);
  for (int c = 0; c < 4; c++) { setRaw(c, angleToPulse(c, HOME_DEG[c])); delay(500); }
  setRaw(4, GRIP_OPEN);
  for (int i = 0; i < 5 && !camOK; i++) { camOK = camera.begin(Wire); if (!camOK) delay(300); }
  Serial.println(camOK ? F("HUSKYLENS 연결됨") : F("HUSKYLENS 연결 실패 (팔 명령은 사용 가능)"));
  Serial.println(F("08_auto_pick 준비.  스위치 ON 후 x = 자동 시작/멈춤 / o / f / a / c / m / k / g / j / h / p"));
  printState();
}

void loop() {
  if (!Serial.available()) { if (autoMode && camOK) autoStep(); return; }
  String cmd = Serial.readStringUntil('\n'); cmd.trim();
  if (cmd.length() == 0) return;
  char k = cmd.charAt(0);

  float v[12];
  if (k == 'c' || k == 'm') {
    if (parseNums(cmd.substring(1), v, 3) < 3) { Serial.println(F("형식: m 150 0 0")); return; }
    handlePoint(v[0], v[1], v[2], k == 'm');
  } else if (k == 'l') {                    // l x1 y1 x2 y2 [z]
    int n = parseNums(cmd.substring(1), v, 5);
    if (n < 4) { Serial.println(F("형식: l 150 -20 150 20")); return; }
    float px[2] = {v[0], v[2]}, py[2] = {v[1], v[3]};
    Serial.println(F("직선 그리기"));
    drawPath(px, py, 2, n >= 5 ? v[4] : 0);
  } else if (k == 'w') {                    // w x1 y1 x2 y2 ... (점 최대 5개, 마지막에 첫 점으로 닫음)
    int n = parseNums(cmd.substring(1), v, 10);
    if (n < 4 || n % 2) { Serial.println(F("형식: w 138 0 178 -13 153 21 153 -21 178 13")); return; }
    int np = n / 2;
    float px[6], py[6];
    for (int i = 0; i < np; i++) { px[i] = v[2 * i]; py[i] = v[2 * i + 1]; }
    px[np] = px[0]; py[np] = py[0];         // 처음 점으로 돌아와 닫기
    Serial.print(F("점 ")); Serial.print(np); Serial.println(F("개 잇기"));
    for (int i = 0; i < np; i++) {
      Serial.print(F("  P")); Serial.print(i + 1); Serial.print(F(" (")); Serial.print(px[i], 1);
      Serial.print(F(", ")); Serial.print(py[i], 1); Serial.println(F(")"));
    }
    drawPath(px, py, np + 1, zDraw);
  } else if (k == 'k') {                    // k x1 y1 x2 y2  큐브 옮기기
    if (parseNums(cmd.substring(1), v, 4) < 4) { Serial.println(F("형식: k 140 -60 140 60")); return; }
    pickPlace(v[0], v[1], v[2], v[3]);
  } else if (k == 'j') {                    // j 1300  잡기 값 (물체에 닿는 값 + 30)
    gripHold = constrain((int)cmd.substring(1).toInt(), MINP[4], MAXP[4]);
    Serial.print(F("잡기 값 = ")); Serial.println(gripHold);
  } else if (k == 'q') {                    // q 15  큐브 중심 높이
    cubeZ = cmd.substring(1).toFloat();
    Serial.print(F("큐브 높이 = ")); Serial.println(cubeZ, 1);
  } else if (k == 'd') {                    // d 40  그리기 속도 (작은 점마다 대기 ms)
    drawDelay = cmd.substring(1).toInt();
    Serial.print(F("그리기 대기(ms) = ")); Serial.println(drawDelay);
  } else if (k == 'z') {                    // z 0.5  w로 그릴 때 펜 높이
    zDraw = cmd.substring(1).toFloat();
    Serial.print(F("그리기 높이 = ")); Serial.println(zDraw, 1);
  } else if (k == 's') {                    // s cx cy R [회전] [z]
    int n = parseNums(cmd.substring(1), v, 5);
    if (n < 3) { Serial.println(F("형식: s 160 0 22")); return; }
    float rot = (n >= 4) ? v[3] : 180;
    float z = (n >= 5) ? v[4] : 0;
    float px[6], py[6];
    for (int i = 0; i < 6; i++) {           // 별: 꼭짓점을 144도씩 건너뛰며 잇기
      float ang = radians(rot + 144.0 * i);
      px[i] = v[0] + v[2] * cos(ang);
      py[i] = v[1] + v[2] * sin(ang);
    }
    Serial.print(F("별 그리기 R=")); Serial.println(v[2], 1);
    drawPath(px, py, 6, z);
  } else if (k == 'g') {                    // g 1300  그리퍼 (1100 열림 ~ 1360)
    int us = constrain((int)cmd.substring(1).toInt(), MINP[4], MAXP[4]);
    while (cur[4] != us) { setRaw(4, cur[4] + constrain(us - cur[4], -5, 5)); delay(10); }
    Serial.print(F("J5 -> ")); Serial.println(cur[4]);
  } else if (k == 'v') {                    // v 10  대기 높이(mm)
    hover = cmd.substring(1).toFloat();
    Serial.print(F("대기 높이 = ")); Serial.println(hover, 1);
  } else if (k == 't') {
    tcp = cmd.substring(1).toFloat();
    Serial.print(F("TCP = ")); Serial.println(tcp, 1);
  } else if (k == 'x') {                    // x  자동 모드 켜기/끄기
    autoMode = !autoMode;
    if (autoMode) { lookPose(); Serial.println(F("[자동] 시작 - 빨강 큐브를 구역 안에 놓아줘")); }
    else Serial.println(F("[자동] 멈춤"));
  } else if (k == 'o') {                    // o  보기 자세
    lookPose(); Serial.println(F("보기 자세")); printState();
  } else if (k == 'f' || k == 'a') {        // f [id]  /  a [id] [x2 y2]
    int n = parseNums(cmd.substring(1), v, 3);
    int id = (n >= 1) ? (int)v[0] : 1;
    float x2 = (n >= 3) ? v[1] : placeX, y2 = (n >= 3) ? v[2] : placeY;
    float x, y;
    Serial.print(k == 'f' ? F("찾기 ID") : F("자동 집기 ID")); Serial.println(id);
    if (findTarget(id, x, y) && k == 'a') {
      pickPlace(x, y, x2, y2);
      lookPose();                           // 다음 찾기를 위해 시야를 비워 둠
    }
  } else if (cmd == "h") {
    goHome(); printState();
  } else if (cmd == "p") {
    printState();
  } else {
    Serial.println(F("명령: c/m 150 0 0 / l 150 -20 150 20 / s 160 0 22 / w x1 y1 ... / z 0.5 / t 90 / v 10 / g 1300 / h / p"));
  }
}