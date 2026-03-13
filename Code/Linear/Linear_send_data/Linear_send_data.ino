// Leader_IR_beacon.ino
#include "motors.h"
#include "bumpsensor.h"

Motors_c motors;
BumpSensor_c bumpsensors;

void setup() {
  Serial.begin(9600);
  delay(3000);  // 方便 USB 串口连上

  // 初始化电机和碰撞传感器
  motors.init();
  bumpsensors.init();

  // ⭐ 打开前方 IR 发射器，当作“灯塔”
  // 这一句就是你 liner_leader.txt 里用的那句
  bumpsensors.emitter();   // 开启 IR 发射:contentReference[oaicite:2]{index=2}

  Serial.println("*** LEADER: IR beacon ON, slow forward ***");

  // 如果你只是想当静止的灯塔，可以先注释掉这句
  motors.setMotorPower(-0.06, -0.06);  // 慢速直行（负号=向前，跟你原代码一致）
}

void loop() {
  // 如果只想匀速直线就什么都不用做
  // 需要停下来的话，也可以根据时间调用 motors.stopRobot();
}
