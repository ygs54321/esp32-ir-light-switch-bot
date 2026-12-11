#include <IRremote.hpp>
#include <ESP32Servo.h>

#define IR_RECEIVE_PIN 4
#define SERVO_PIN 5

Servo myServo;

void setup() {
  Serial.begin(115200);

  // IR 수신기
  IrReceiver.begin(IR_RECEIVE_PIN, DISABLE_LED_FEEDBACK);

  // 서보 연결
  myServo.attach(SERVO_PIN);

  // 시작 위치
  myServo.write(90);

  Serial.println("준비 완료!");
}

void loop() {

  if (IrReceiver.decode()) {

    // 1번 버튼 = Command 0x0C
    if (IrReceiver.decodedIRData.command == 0x0C &&
        IrReceiver.decodedIRData.flags == 0) {

      Serial.println("1번 버튼 감지!");

      // 서보 테스트
      myServo.write(40);
      delay(500);

      myServo.write(90);
      delay(500);
    }

    IrReceiver.resume();
  }
}
