#include "motors.h"
#include "linesensor.h"
#include "encoders.h"
#include "kinematics.h"
#include "pid.h"
#include "bumpsensor.h"

#define STATE_INIT      0
#define STATE_ACCEL     1
#define STATE_DECCEL    2
#define STATE_CONSTANT  3
#define STATE_ROT30     4
#define STATE_ROT45     5
#define STATE_CORNER    6
#define STATE_SPIRAL    7
#define STATE_UTURN     8
#define STATE_PARK      9   // 现在不会再跳到 PARK

#define LED_PIN 13
boolean led_state;

BumpSensor_c bumpsensors;
LineSensor_c lineSensors;
Kinematics_c kinematics;

PID_c speed_pid_left;
PID_c speed_pid_right;

Motors_c motors;

long last_left;    
long last_right;   
unsigned long dt;  
volatile double left_vel;
volatile double right_vel;
unsigned long loop_time;
unsigned long for_test_ts;
unsigned long move_ts;
unsigned long turn_test_ts;

float demand;          
float ave_left_speed;  
float ave_right_speed;

int n;
int m;
int state;
bool rot_done;
bool hasRun_stop;
int f;  // 旋转阶段计数

// ===================== setup =====================
void setup() {

  bumpsensors.init();
  lineSensors.init();
  motors.init();
  kinematics.init();
  
  // Leader 打开红外发射器，当“灯塔”
  bumpsensors.emitter();

  // PID 不变
  speed_pid_left.init(120.0, 0.28, -20.0);
  speed_pid_right.init(120.0, 0.3, -20.0);

  demand = -0.09;   // 现在也改慢一点的话可以用，但你代码里其实没用到这个变量
  n = 0;
  m = 0;
  f = 1;

  motors.setMotorPower(0, 0);

  ave_left_speed  = 0.0;
  ave_right_speed = 0.0;

  hasRun_stop = false;

  Serial.begin(9600);
  delay(3000);
  Serial.println("***RESET LEADER (SLOWER, LOOP FOREVER)***");

  loop_time    = millis();
  for_test_ts  = millis();
  move_ts      = millis();
  turn_test_ts = millis();

  speed_pid_left.reset();
  speed_pid_right.reset();

  // ⭐ 初始状态
  state = STATE_INIT;
}

// ===================== loop =====================
void loop() {
  kinematics.update();
  updateState();

  Serial.print("State : '");
  Serial.print(state);
  Serial.println("'");

  long for_ts;
  for_ts = millis() - for_test_ts;

  if (for_ts >= 1500) {
    n = 1;
    if (for_ts <= 2000) {
      n = 2;
      for_test_ts = millis();
    }
  }
}

// ===================== 状态机 =====================
void updateState() {
  if (state == STATE_INIT)         moveIt();
  else if (state == STATE_ACCEL)   accel(0.18);      // 原 0.3 -> 0.18
  else if (state == STATE_DECCEL)  deccel(0.09);     // 原 0.15 -> 0.09
  else if (state == STATE_ROT30)   move30();
  else if (state == STATE_ROT45)   move45();
  else if (state == STATE_CORNER)  move90();
  else if (state == STATE_CONSTANT) moveIt2();
  else if (state == STATE_UTURN)   uturn();
  else if (state == STATE_PARK)    park();
}

// ===================== U-TURN（改成回到 INIT，不再停车） =====================
void uturn() {
  long del_ts;
  // 原 -0.10, -0.18 -> 更慢：-0.06, -0.11
  goFoward(-0.06, -0.11);
  del_ts = millis() - move_ts;
  if (del_ts >= 5600) {
    state = STATE_INIT;
    move_ts = millis();
  }
}

// ===================== 90 度转角前的直线 =====================
void move90() {
  long del_ts;
  // 同样缩小速度：原 -0.10, -0.18 -> -0.06, -0.11
  goFoward(-0.06, -0.11);
  del_ts = millis() - move_ts;
  if (del_ts >= 2800) {
    state = STATE_CONSTANT;
    move_ts = millis();
  }
}

void move45() {

  if (f == 1) {
    rotate(-45);
    if (rot_done) {
      motors.stopRobot();
      f = 2;
    }
  }

  if (f == 2) {
    long del_ts;
    // 原 -0.15,-0.15 -> -0.09,-0.09
    goFoward(-0.09, -0.09);
    del_ts = millis() - move_ts;
    if (del_ts >= 1500) {
      f = 3;
      move_ts = millis();
    }
  }

  if (f == 3) {
    rotate(45);
    if (rot_done) {
      motors.stopRobot();
      f = 4;
    }
  }

  if (f == 4) {
    long del_ts;
    goFoward(-0.09, -0.09);
    del_ts = millis() - move_ts;
    if (del_ts >= 2500) {
      f = 1;
      state = STATE_CORNER;
      move_ts = millis();
    }
  }
}

void move30() {

  if (f == 1) {
    rotate(30);
    if (rot_done) {
      motors.stopRobot();
      f = 2;
    }
  }

  if (f == 2) {
    long del_ts;
    // 原 -0.15,-0.15 -> -0.09,-0.09
    goFoward(-0.09, -0.09);
    del_ts = millis() - move_ts;
    if (del_ts >= 1500) {
      f = 3;
      move_ts = millis();
    }
  }

  if (f == 3) {
    rotate(-30);
    if (rot_done) {
      motors.stopRobot();
      f = 4;
    }
  }

  if (f == 4) {
    long del_ts;
    goFoward(-0.09, -0.09);
    del_ts = millis() - move_ts;
    if (del_ts >= 2000) {
      f = 1;
      state = STATE_ROT45;
      move_ts = millis();
    }
  }
}

// ===================== 旋转 =====================
void rotate(float angle) {
  float theta_start;
  float theta_end;
  float d_theta;
  rot_done = false;

  angle = angle * (kinematics.pi / 180);

  if (!hasRun_stop) {
    motors.stopRobot();
    theta_start = kinematics.thetai;
    hasRun_stop = true;
  } else {
    theta_end = kinematics.thetai;
  }

  d_theta = abs(theta_end - theta_start);

  if (angle > 0) {
    if (d_theta < abs(angle)) {
      // 原来 25, -25 -> 更慢 18, -18
      motors.setMotorPower(18, -18);
    } else {
      motors.stopRobot();
      rot_done = true;
    }
  } else {
    if (d_theta < abs(angle)) {
      motors.setMotorPower(-18, 18);
    } else {
      motors.stopRobot();
      rot_done = true;
    }
  }

  if (rot_done) {
    hasRun_stop = false;
  }
}

// ===================== 线性减速段 =====================
void deccel(float vel) {
  long del_ts;
  goFoward(-vel, -vel);  // 现在 vel=0.09
  del_ts = millis() - move_ts;
  if (del_ts >= 2500) {
    state = STATE_ROT30;
    move_ts = millis();
  }
}

// ===================== 线性加速段 =====================
void accel(float vel) {
  long del_ts;
  goFoward(-vel, -vel);  // 现在 vel=0.18
  del_ts = millis() - move_ts;
  if (del_ts >= 2500) {
    state = STATE_DECCEL;
    move_ts = millis();
  }
}

// ===================== 初始直线段 =====================
void moveIt() {
  long del_ts;
  // 原 -0.1,-0.1 -> 再慢一点 -0.06,-0.06
  goFoward(-0.06, -0.06);
  del_ts = millis() - move_ts;
  if (del_ts >= 1500) {
    state = STATE_ACCEL;
    move_ts = millis();
  }
}

// ===================== 停车状态（现在基本不会被用到） =====================
void park() {
  long del_ts;
  del_ts = millis() - move_ts;
  if (del_ts >= 2500) {
    motors.stopRobot();
    bumpsensors.emitteroff();
  } else {
    goFoward(-0.06, -0.06);
  }
}

// ===================== 中间直线段 =====================
void moveIt2() {
  long del_ts;
  goFoward(-0.06, -0.06);
  del_ts = millis() - move_ts;
  if (del_ts >= 2500) {
    state = STATE_UTURN;
    move_ts = millis();
  }
}

// ===================== 底层速度控制 =====================
void goFoward(float demandL, float demandR) {

  dt = millis() - loop_time;
  if (dt > 20) {

    long d_count_left;
    long d_count_right;
    float left_speed;
    float right_speed;

    loop_time = millis();

    d_count_left  = count_eLeft - last_left;
    d_count_right = count_eRight - last_right;
    last_left  = count_eLeft;
    last_right = count_eRight;

    left_speed  = (float)d_count_left / (float)dt;
    right_speed = (float)d_count_right / (float)dt;

    ave_left_speed  = (ave_left_speed * 0.7) + (left_speed * 0.3);
    ave_right_speed = (ave_right_speed * 0.7) + (right_speed * 0.3);

    float pwmL = speed_pid_left.update(demandL, ave_left_speed);
    float pwmR = speed_pid_right.update(demandR, ave_right_speed);

    motors.setMotorPower(pwmL, pwmR);
  }
}
