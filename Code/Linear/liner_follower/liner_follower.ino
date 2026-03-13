// ============ FOLLOWER 车（使用 lineSensor 检测 Leader 的红外灯塔） ============

#include "motors.h"
#include "linesensor.h"
#include "encoders.h"
#include "kinematics.h"
#include "pid.h"
#include "bumpsensor.h"
#include <USBCore.h>

u8 USB_SendSpace(u8 ep);
#define SERIAL_ACTIVE (USB_SendSpace(CDC_TX) >= 50)

#define STATE_RUNNING_EXPERIMENT 0

LineSensor_c lineSensors;
Kinematics_c kinematics;
Motors_c motors;

PID_c speed_pid_left;
PID_c speed_pid_right;

int state;

long last_left;
long last_right;
unsigned long dt;
unsigned long loop_time;

float ave_left_speed;
float ave_right_speed;

// ========= IR 有效窗口（加“锁定/保持”） ==========
// 进入锁定时用的窗口（更窄一点，确保确实看到灯塔）
const float IR_ENTER_MIN = 500.0f;
const float IR_ENTER_MAX = 2000.0f;
// 已经锁定后，允许的浮动范围（更宽，防止一点抖动就掉线）
const float IR_KEEP_MIN  = 350.0f;
const float IR_KEEP_MAX  = 2300.0f;

// 是否已经“锁定”到 Leader 的红外灯塔
bool ir_locked = false;

// 速度参数（根据慢速 leader 调整）
const float BASE_SPEED   = 0.20f;  // 正常直行速度（略小于 0.22，更稳一点）
const float TURN_FAST    = 0.26f;  // 转弯时外侧轮速度（明显快）
const float TURN_SLOW    = 0.04f;  // 转弯时内侧轮速度（非常慢，基本在“绕圈”）
const float MAX_SPEED    = 0.40f;

// 转向判定门限：|L-R| 小于这个就认为在中间，不转
const int   TURN_DEADBAND = 140;   // 更早开始转向

// ========= 方向微调（修正左轮总是略快的问题） =========
const float TRIM_LEFT  = -0.02f;   // 左轮命令永远减一点
const float TRIM_RIGHT =  0.00f;   // 右轮不变


// ===================== setup =====================
void setup() {

  lineSensors.init();
  motors.init();
  kinematics.init();

  // 速度 PID（和 leader 一样）
  speed_pid_left.init(120.0, 0.28, -20.0);
  speed_pid_right.init(120.0, 0.3, -20.0);

  ave_left_speed  = 0.0f;
  ave_right_speed = 0.0f;

  state = STATE_RUNNING_EXPERIMENT;
  ir_locked = false;   // 刚开始还没锁定灯塔

  Serial.begin(9600);
  delay(500);
  Serial.println("*** RESET FOLLOWER (IR lock + stronger turns + trim) ***");

  loop_time = millis();

  speed_pid_left.reset();
  speed_pid_right.reset();
}


// ===================== MAIN LOOP =====================
void loop() {

  if (state == STATE_RUNNING_EXPERIMENT) {

    // 1. 读取 IR 传感器
    lineSensors.updateSensors();
    int leftIR  = lineSensors.sensor_read[0];
    int rightIR = lineSensors.sensor_read[1];

    float average = (leftIR + rightIR) / 2.0f;

    // 调试输出
    Serial.print("L=");
    Serial.print(leftIR);
    Serial.print("  R=");
    Serial.print(rightIR);
    Serial.print("  Avg=");
    Serial.print(average);
    Serial.print("  locked=");
    Serial.println(ir_locked ? 1 : 0);

    float demandL = 0.0f;
    float demandR = 0.0f;

    // ========= 2. IR 锁定 / 保持逻辑 =========
    if (!ir_locked) {
      // 还没锁定：只有 Avg 在进入区间内，才开始动
      if (average >= IR_ENTER_MIN && average <= IR_ENTER_MAX) {
        ir_locked = true;  // 锁定灯塔
      } else {
        // 没看到/不在范围内：保持停止
        goForward(0.0f, 0.0f);
        return;
      }
    } else {
      // 已经锁定：如果偏离太多才丢锁
      if (average < IR_KEEP_MIN || average > IR_KEEP_MAX) {
        ir_locked = false;
        goForward(0.0f, 0.0f);
        return;
      }
    }

    // 走到这里说明：已经锁定，且 Avg 还在 KEEP 范围内，可以正常行动

    // ========= 3. 根据左右差异决定：直行 / 左转 / 右转 =========

    // 先默认：直行
    demandL = BASE_SPEED;
    demandR = BASE_SPEED;

    // diff > 0：左边更亮（右边数小）； diff < 0：右边更亮（左边数小）
    int diff = leftIR - rightIR;

    if (diff > TURN_DEADBAND) {
      // ✅ 右边数字明显更小（leader 在右边）
      //    → 向右转：左轮快，右轮慢（大幅度）
      demandL = TURN_FAST;
      demandR = TURN_SLOW;

    } else if (diff < -TURN_DEADBAND) {
      // ✅ 左边数字明显更小（leader 在左边）
      //    → 向左转：右轮快，左轮慢（大幅度）
      demandL = TURN_SLOW;
      demandR = TURN_FAST;
    }
    // |diff| <= TURN_DEADBAND 时保持直行

    // ========= 4. 加入左右轮微调（trim） =========
    demandL += TRIM_LEFT;
    demandR += TRIM_RIGHT;

    // 再做一次限幅，防止 trim 后越界
    if (demandL > MAX_SPEED) demandL = MAX_SPEED;
    if (demandR > MAX_SPEED) demandR = MAX_SPEED;
    if (demandL < 0.0f)      demandL = 0.0f;
    if (demandR < 0.0f)      demandR = 0.0f;

    // 5. 调用底层速度控制
    goForward(demandL, demandR);
  }
}


// ===================== 底层速度控制 =====================
void goForward(float demandL, float demandR) {

  dt = millis() - loop_time;
  if (dt > 20) {

    loop_time = millis();

    long d_count_left  = count_eLeft  - last_left;
    long d_count_right = count_eRight - last_right;

    last_left  = count_eLeft;
    last_right = count_eRight;

    float left_speed  = (float)d_count_left / (float)dt;
    float right_speed = (float)d_count_right / (float)dt;

    ave_left_speed  = ave_left_speed  * 0.7f + left_speed  * 0.3f;
    ave_right_speed = ave_right_speed * 0.7f + right_speed * 0.3f;

    float pwmL = speed_pid_left.update(demandL, ave_left_speed);
    float pwmR = speed_pid_right.update(demandR, ave_right_speed);

    motors.setMotorPower(pwmL, pwmR);
  }
}
