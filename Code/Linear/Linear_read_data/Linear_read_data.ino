// Follower_IR_logger.ino

#include "linesensor.h"

LineSensor_c lineSensors;

void setup() {
  Serial.begin(9600);
  delay(500);  // 等串口就绪

  // 和你原 follower 一样的初始化方式
  lineSensors.init();   // 设置线传感器引脚和 EMIT，内部会自己管充电放电:contentReference[oaicite:4]{index=4}

  Serial.println("*** FOLLOWER: Line sensor IR logger ***");
}

void loop() {
  // 让 lineSensors 自己按内部节奏更新（通常每 50ms 更新一次）
  lineSensors.updateSensors();

  // 控制打印频率，避免刷屏，这里每 100ms 打印一次
  static unsigned long lastPrint = 0;
  unsigned long now = millis();
  if (now - lastPrint >= 100) {
    lastPrint = now;

    // 依次打印五个线传感器的 IR 值（放电时间）
    // 顺序通常是：左、左中、中、右中、右（具体看你的 linesensor.h 定义）
    Serial.print(lineSensors.sensor_read[0]); Serial.print(",");  // 传感器 0
    Serial.print(lineSensors.sensor_read[1]); Serial.print(",");  // 传感器 1
    Serial.print(lineSensors.sensor_read[2]); Serial.print(",");  // 传感器 2
    Serial.print(lineSensors.sensor_read[3]); Serial.print(",");  // 传感器 3
    Serial.println(lineSensors.sensor_read[4]);                   // 传感器 4
  }
}
