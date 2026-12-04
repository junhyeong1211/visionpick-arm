// ============================================================
// 06_camera_check.ino   (폴더 이름도 06_camera_check)
// 목적: HUSKYLENS 인식값 확인 + 9점 보정용 픽셀 좌표 평균 내기
// 하드웨어: Arduino UNO + HUSKYLENS (I2C, 0x32), 시리얼 115200, 줄 끝 New Line
//
// 명령 (시리얼 모니터에 입력)
//   1   목표를 ID1(빨강)으로
//   2   목표를 ID2(파랑)로
//   a   목표 물체 중심을 10번 읽어서 평균 (9점 보정 기록용)
//   s   실시간 출력 멈춤 / 다시 시작
// ============================================================
#include <Wire.h>
#include "HUSKYLENS.h"

HUSKYLENS camera;

int  targetID  = 1;      // 1 = 빨강, 2 = 파랑
bool streaming = true;   // 실시간 출력 on/off

void setup() {
  Serial.begin(115200);
  Wire.begin();

  while (!camera.begin(Wire)) {
    Serial.println(F("연결 실패: SDA/SCL, 5V/GND, Protocol Type=I2C 확인"));
    delay(1000);
  }
  Serial.println(F("HUSKYLENS 연결됨.  1/2 = 목표 ID,  a = 10회 평균,  s = 출력 멈춤"));
}

// 목표 ID 물체의 중심을 10번 읽어서 평균을 낸다 (흔들림 줄이기)
void averageTarget() {
  long sx = 0, sy = 0;
  int n = 0;
  for (int tries = 0; tries < 30 && n < 10; tries++) {
    if (camera.request()) {
      while (camera.available()) {
        HUSKYLENSResult r = camera.read();
        if (r.command == COMMAND_RETURN_BLOCK && r.ID == targetID) {
          sx += r.xCenter;
          sy += r.yCenter;
          n++;
        }
      }
    }
    delay(50);
  }
  if (n == 0) {
    Serial.print(F("평균 실패: ID")); Serial.print(targetID); Serial.println(F(" 안 보임"));
    return;
  }
  Serial.print(F(">> 평균 ID")); Serial.print(targetID);
  Serial.print(F("  px=")); Serial.print((float)sx / n, 1);
  Serial.print(F("  py=")); Serial.print((float)sy / n, 1);
  Serial.print(F("  (")); Serial.print(n); Serial.println(F("회)"));
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '1' || c == '2') {
      targetID = c - '0';
      Serial.print(F("목표 = ID")); Serial.println(targetID);
    } else if (c == 'a') {
      averageTarget();
    } else if (c == 's') {
      streaming = !streaming;
      Serial.println(streaming ? F("출력 다시 시작") : F("출력 멈춤"));
    }
    // 줄바꿈 문자 등 나머지는 무시
  }
}

void loop() {
  handleSerial();
  if (!streaming) return;

  if (!camera.request()) {
    Serial.println(F("요청 실패 (통신 확인)"));
    delay(500);
    return;
  }

  if (!camera.isLearned()) {
    Serial.println(F("등록된 물체 없음 → 카메라에서 다시 학습"));
    delay(500);
    return;
  }

  int  seen  = 0;      // 화면에 보이는 물체 수 (모든 ID)
  bool found = false;  // 목표 ID를 찾았는지

  while (camera.available()) {
    HUSKYLENSResult r = camera.read();
    if (r.command != COMMAND_RETURN_BLOCK) continue;
    seen++;
    if (r.ID == targetID) {
      found = true;
      Serial.print(F("ID")); Serial.print(r.ID);
      Serial.print(F("  x=")); Serial.print(r.xCenter);
      Serial.print(F("  y=")); Serial.print(r.yCenter);
      Serial.print(F("  w=")); Serial.print(r.width);
      Serial.print(F("  h=")); Serial.println(r.height);
    }
  }

  if (!found) {
    Serial.print(F("ID")); Serial.print(targetID);
    Serial.print(F(" 안 보임 (화면 속 물체 ")); Serial.print(seen); Serial.println(F("개)"));
  }

  delay(300);
}