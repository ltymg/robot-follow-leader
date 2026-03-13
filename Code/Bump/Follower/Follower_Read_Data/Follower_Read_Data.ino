// IR_test.ino
#include <Arduino.h>
#include "bumpsensor.h"   // 使用碰撞传感器，里面已经实现了充电/放电测量:contentReference[oaicite:1]{index=1}

// 创建一个全局的碰撞传感器对象
BumpSensor_c bump;

void setup() {
  Serial.begin(115200);     // 串口波特率，方便在 Serial Monitor 里看数据
  bump.init();              // 初始化碰撞传感器（设置引脚方向等）:contentReference[oaicite:2]{index=2}

  // 可选：给一点提示
  Serial.println("Start IR test (left,right)");
}

void loop() {
  // 每次循环先更新一次传感器（内部会按 50ms 的周期决定是否真正测量）:contentReference[oaicite:3]{index=3}
  bump.updateSensors();

  // 控制打印频率，避免刷屏
  static unsigned long lastPrint = 0;
  unsigned long now = millis();

  if (now - lastPrint >= 5000) {   // 每 100ms 打印一次当前的 IR value
    lastPrint = now;

    int ir_left  = bump.sensor_read[0];   // 左 IR 放电时间
    int ir_right = bump.sensor_read[1];   // 右 IR 放电时间

    bool active_left  = bump.sensor_active[0];  // 是否超过阈值 THRESHOLD（是否“检测到”）:contentReference[oaicite:4]{index=4}
    bool active_right = bump.sensor_active[1];

    // 输出格式可以根据你后面要用 Excel/Matlab 画图来调整
    Serial.print("L=");
    Serial.print(ir_left);
    Serial.print(",R=");
    Serial.print(ir_right);
    Serial.print(",AL=");
    Serial.print(active_left);
    Serial.print(",AR=");
    Serial.println(active_right);
  }
}
