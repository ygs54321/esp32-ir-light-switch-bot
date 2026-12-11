/*
 * ESP32 IR 리모컨 조명 스위치 장치 (v2: 비차단 상태 기반)
 *
 * 벽 스위치 옆에 서보모터를 붙여, 리모컨으로 스위치를 눌러 조명을 켜고 끈다.
 *
 * 동작
 *   대상 스위치: 오른쪽을 누르면 켜지고 왼쪽을 누르면 꺼지는 시소(로커)형 벽 스위치
 *
 *   1번 버튼  : 켜기  - 대기 위치(90도) → 켜기 위치(40도)로 이동해 스위치 오른쪽을 누름 → 잠시 유지 → 대기 위치로 복귀
 *   2번 버튼  : 끄기  - 대기 위치(90도) → 끄기 위치(140도)로 이동해 스위치 왼쪽을 누름 → 잠시 유지 → 대기 위치로 복귀
 *   정지 버튼 : 동작 중 언제든 그 자리에서 즉시 정지 (비상정지)
 *               정지 상태에서 1번이나 2번을 누르면 대기 위치로 천천히 복귀
 *
 * v1에서 바뀐 점
 *   - delay()를 없애고 millis()로 시간을 재서, 서보가 움직이는 동안에도 입력을 계속 받는다.
 *   - 동작을 상태(IDLE, PRESSING, HOLDING, RETURNING, STOPPED)로 나눠 순서를 관리한다.
 *   - 서보를 한 번에 튀게 하지 않고 1도씩 이동시켜 속도를 조절한다.
 *   - 동작 중 들어온 켜기/끄기 명령은 무시해 동작이 꼬이지 않게 한다.
 *   - 상태 변화를 시리얼로 기록해 문제를 추적하기 쉽게 한다.
 */

#include <IRremote.hpp>
#include <ESP32Servo.h>

// ---------------- 핀 설정 ----------------
#define IR_RECEIVE_PIN 4
#define SERVO_PIN      5

// ---------------- 리모컨 버튼 코드 ----------------
// 리모컨마다 값이 다르다. 업로드 후 시리얼 모니터(115200)에 찍히는
// "[입력] command = 0x.." 값을 보고 각 버튼에 맞게 바꿔 쓴다.
const uint8_t CMD_ON   = 0x0C;   // 1번 버튼: 켜기 (v1에서 확인한 값)
const uint8_t CMD_OFF  = 0x18;   // 2번 버튼: 끄기 - 리모컨에 맞게 수정
const uint8_t CMD_STOP = 0x16;   // 정지 버튼     - 리모컨에 맞게 수정

// ---------------- 각도·시간 설정 ----------------
// 서보 혼이 90도에서 스위치 가운데를 가리키도록 설치하고, 켜기/끄기 각도는 90도 기준 좌우 50도로 대칭으로 둔다.
// 켜기 각도(40도)는 v1에서 1번 버튼으로 불이 켜지는 것을 확인한 방향이다.
// 서보를 반대 방향으로 달았다면 ON_ANGLE과 OFF_ANGLE 값을 서로 바꾸고,
// 스위치가 덜 눌리면 각도 차이를 키우고(예: 35/145), 너무 세게 눌리면 줄인다(예: 45/135).
const int HOME_ANGLE = 90;    // 대기 위치 (스위치를 누르지 않는 중립)
const int ON_ANGLE   = 40;    // 켜기: 스위치 오른쪽을 누르는 각도
const int OFF_ANGLE  = 140;   // 끄기: 스위치 왼쪽을 누르는 각도
const unsigned long STEP_INTERVAL_MS = 10;   // 1도 움직이는 간격 (작을수록 빠름)
const unsigned long HOLD_TIME_MS     = 500;  // 스위치를 누른 채 머무는 시간

// ---------------- 상태 정의 ----------------
enum State {
  IDLE,       // 대기 위치에서 명령 대기
  PRESSING,   // 스위치 쪽으로 이동 중
  HOLDING,    // 스위치를 누른 채 유지
  RETURNING,  // 대기 위치로 복귀 중
  STOPPED     // 비상정지
};

Servo myServo;
State state = IDLE;
int currentAngle = HOME_ANGLE;
int pressAngle = ON_ANGLE;          // 이번 동작에서 누를 위치 (켜기 또는 끄기)
const char* actionName = "";        // 로그용: "켜기" 또는 "끄기"
unsigned long lastStepTime = 0;
unsigned long holdStartTime = 0;

const char* stateName(State s) {
  switch (s) {
    case IDLE:      return "IDLE";
    case PRESSING:  return "PRESSING";
    case HOLDING:   return "HOLDING";
    case RETURNING: return "RETURNING";
    case STOPPED:   return "STOPPED";
  }
  return "UNKNOWN";
}

void changeState(State next) {
  Serial.print("[상태] ");
  Serial.print(stateName(state));
  Serial.print(" -> ");
  Serial.print(stateName(next));
  Serial.print(" (현재 각도 ");
  Serial.print(currentAngle);
  Serial.println("도)");
  state = next;
}

// 목표 각도를 향해 1도 이동. 도착했으면 true를 돌려준다.
bool stepToward(int target) {
  if (currentAngle == target) return true;

  unsigned long now = millis();
  if (now - lastStepTime < STEP_INTERVAL_MS) return false;
  lastStepTime = now;

  currentAngle += (target > currentAngle) ? 1 : -1;
  myServo.write(currentAngle);
  return currentAngle == target;
}

// 켜기/끄기 동작 시작
void startPress(int angle, const char* name) {
  pressAngle = angle;
  actionName = name;
  Serial.print("[명령] ");
  Serial.print(actionName);
  Serial.println(" 시작");
  changeState(PRESSING);
}

// ---------------- 입력 처리 ----------------
void handleIR() {
  if (!IrReceiver.decode()) return;

  uint8_t cmd = IrReceiver.decodedIRData.command;
  bool isRepeat = IrReceiver.decodedIRData.flags & IRDATA_FLAGS_IS_REPEAT;
  IrReceiver.resume();   // 다음 신호를 바로 받을 수 있게 먼저 재개

  if (isRepeat) return;  // 버튼을 누르고 있을 때 오는 반복 신호는 무시

  Serial.print("[입력] command = 0x");
  Serial.println(cmd, HEX);

  if (cmd == CMD_STOP) {
    if (state != IDLE && state != STOPPED) {
      changeState(STOPPED);
      Serial.println("비상정지! 1번이나 2번을 누르면 대기 위치로 복귀합니다.");
    }
    return;
  }

  if (cmd != CMD_ON && cmd != CMD_OFF) return;  // 다른 버튼은 무시

  if (state == IDLE) {
    if (cmd == CMD_ON) startPress(ON_ANGLE, "켜기");
    else               startPress(OFF_ANGLE, "끄기");
  } else if (state == STOPPED) {
    changeState(RETURNING);   // 정지 후에는 우선 안전하게 대기 위치로 복귀
  } else {
    Serial.println("동작 중이라 명령을 무시합니다.");
  }
}

// ---------------- 동작 처리 ----------------
void updateMotion() {
  switch (state) {
    case IDLE:
    case STOPPED:
      break;  // 움직이지 않음

    case PRESSING:
      if (stepToward(pressAngle)) {
        holdStartTime = millis();
        changeState(HOLDING);
      }
      break;

    case HOLDING:
      if (millis() - holdStartTime >= HOLD_TIME_MS) {
        changeState(RETURNING);
      }
      break;

    case RETURNING:
      if (stepToward(HOME_ANGLE)) {
        changeState(IDLE);
        Serial.println("동작 완료.");
      }
      break;
  }
}

void setup() {
  Serial.begin(115200);

  IrReceiver.begin(IR_RECEIVE_PIN, DISABLE_LED_FEEDBACK);

  myServo.attach(SERVO_PIN);
  myServo.write(HOME_ANGLE);
  currentAngle = HOME_ANGLE;

  Serial.println("준비 완료! 1번: 켜기 / 2번: 끄기 / 정지 버튼: 비상정지");
}

void loop() {
  handleIR();      // 입력은 매 루프마다 확인 (서보가 움직이는 중에도)
  updateMotion();  // 현재 상태에 맞게 서보를 한 단계씩 진행
}
