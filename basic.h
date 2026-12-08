#ifndef BASIC_H
#define BASIC_H
#include "main.h"
#include "lemlib/timer.hpp"
#include "robot-config.h"
#include <string>
#include <iostream>
#include <sstream>
#include <iomanip>
#include <queue> // 用于存储环的队列

float sign(float value)
{
    return (value > 0) - (value < 0);
}

void moveLeft(float speed)
{
    left_motors.move(speed);
}

void moveRight(float speed)
{
    right_motors.move(speed);
}

void intake(int speed)
{
    Intake.set_brake_mode(MOTOR_BRAKE_COAST);
    if (speed == 0)
    {
        Intake.brake();
    }
    else
        Intake.move(speed);
}
void hook(int speed)
{
    Hook.set_brake_mode(MOTOR_BRAKE_BRAKE);
    if (speed == 0)
    {
        Hook.brake();
    }
    else
        Hook.move(speed);
}
void lift(int speed)
{
    LiftL.set_brake_mode(MOTOR_BRAKE_HOLD);
    LiftR.set_brake_mode(MOTOR_BRAKE_HOLD);
    if (speed == 0)
    {
        LiftL.brake();
        LiftR.brake();
    }
    else
    {
        LiftL.move(speed);
        LiftR.move(speed);
    }
}

float getLiftEncoder() { return (LiftL.get_position() + LiftR.get_position()) / 12; }
float hookOffset = 0; // 自定义偏移变量（替代 set_position）

float getHookEncoder()
{
    return Hook.get_position(); // 原始编码器值
}

float getCorrectedHookEncoder()
{
    return getHookEncoder() + hookOffset; // 归一化修正值
}

void setCorrectedHookPosition(float desired)
{
    hookOffset = desired - getHookEncoder();
}
// Hook Control
enum class HookMode
{
    SCORE,   // 计分模式
    IDLE,    // 不动模式
    FORWARD, // 正转模式
    SAVE,    // 存环模式
    REVERSE, // 倒转模式
    WALL,
    ADAPTIVE // 自适应模式
};

// 当前 Hook 模式
HookMode hookmode = HookMode::IDLE;
bool intakeAssistMode = false;
// 简化调用函数的宏
#define FORWARD HookMode::FORWARD
#define REVERSE HookMode::REVERSE
#define IDLE HookMode::IDLE
#define SCORE HookMode::SCORE
#define SAVE HookMode::SAVE
#define WALL HookMode::WALL
#define ADAPTIVE HookMode::ADAPTIVE
void stopHookToNearestSafePosition()
{
    const float safePos1 = 0;
    const float safePos2 = 1121;
    const float encoderCycle = 2136;

    const int maxSpeed = 90;
    const float minSpeed = 25;
    const float stopTolerance = 15; // 可调：越小越准，越大越稳
    const float slowdownRange = 100;

    // 获取当前原始位置并wrap
    float currentRaw = getHookEncoder();
    float wrapped = fmod(currentRaw, encoderCycle);
    if (wrapped < 0)
        wrapped += encoderCycle;

    // 找最近的目标角度（safe1 or safe2）
    float d1 = fmin(fabs(wrapped - safePos1), encoderCycle - fabs(wrapped - safePos1));
    float d2 = fmin(fabs(wrapped - safePos2), encoderCycle - fabs(wrapped - safePos2));
    float targetWrapped = (d1 < d2) ? safePos1 : safePos2;

    // 计算目标绝对值（最近一圈）
    float targetAbs = currentRaw - wrapped + targetWrapped;
    if (targetAbs - currentRaw > encoderCycle / 2)
        targetAbs -= encoderCycle;
    if (currentRaw - targetAbs > encoderCycle / 2)
        targetAbs += encoderCycle;

    while (true)
    {
        float current = getHookEncoder();
        float diff = targetAbs - current;

        if (fabs(diff) <= stopTolerance)
            break;
        if (L2 || hookmode != IDLE)
            break;
        float speedRatio = fmin(1.0, fabs(diff) / slowdownRange);
        float speed = fmax(speedRatio * maxSpeed, minSpeed);

        Hook.move_voltage(sign(diff) * speed * 12000 / 127);
        pros::delay(10);
    }

    Hook.brake();

    // 防止位置越停越偏：强制设为0或safe2
    // float finalPos = fmod(getHookEncoder(), encoderCycle);
    // if (finalPos < 0)
    //     finalPos += encoderCycle;

    // Hook.tare_position(); // 当前作为参考点
    // if (fabs(finalPos - safePos2) < fabs(finalPos - safePos1))
    // {
    //     Hook.set_position(safePos2);
    // }
}

void moveClockwise(float speed)
{
    moveLeft(speed);
    moveRight(-speed);
}

void moveForward(float speed)
{
    moveLeft(speed);
    moveRight(speed);
}
float getLeftEncoder()
{
    return left_motors.get_position(0); // 获取第一个马达的编码器值
}

// 获取右侧马达组中的第一个马达编码器值
float getRightEncoder()
{
    return right_motors.get_position(0); // 获取第一个马达的编码器值
}

// 获取左侧和右侧平均值
float getForwardEncoder()
{
    return (getLeftEncoder() + getRightEncoder()) / 2.0;
}
void resetLeftEncoder() { left_motors.tare_position(0); }
void resetRightEncoder() { right_motors.tare_position(0); }
void resetChassisEncoder()
{
    resetLeftEncoder();
    resetRightEncoder();
}
const float wheel_diameter_inch = 2.0;
const int encoder_ticks_per_revolution = 360;
const float wheel_circumference = M_PI * wheel_diameter_inch;

float getVerticalEncoder()
{
    return (vertical_encoder.get_position() / 100.0 / encoder_ticks_per_revolution) * wheel_circumference;
}
void GyroEncoderForward(float speed, float targetInch, float gyroTarget, int timeout)
{
    if (chassis.isInMotion())
    {
        chassis.cancelAllMotions();
    }
    const float kp_gyro = fabs(speed) > 70 ? 1.5 : 1.0; // 陀螺仪比例系数
    const float gyroLimit = fabs(speed) < 60 ? 25 : 15; // 陀螺仪修正上限

    float startTime = pros::millis();

    // 获取初始位置
    float currentPos = getVerticalEncoder();
    float error = targetInch - currentPos;

    while (fabs(error) > 0.5 && pros::millis() - startTime < timeout)
    {
        currentPos = getVerticalEncoder();
        error = targetInch - currentPos;

        // 缓慢起步控制
        float rampSpeed = speed;
        if (fabs(error) > 2.0)
        { // 距离较远全速
            rampSpeed = speed;
        }
        else if (fabs(error) > 1.0)
        { // 接近目标逐渐减速
            rampSpeed = speed * 0.5;
        }
        else
        {
            rampSpeed = speed * 0.3;
        }

        rampSpeed = rampSpeed * (error > 0 ? 1 : -1); // 调整方向

        // 陀螺仪修正
        float gyroError = gyroTarget - chassis.getPose().theta;
        gyroError = clamp(gyroError * kp_gyro, -gyroLimit, gyroLimit);

        // 输出到电机
        moveLeft(rampSpeed + gyroError);
        moveRight(rampSpeed - gyroError);

        pros::delay(10);
    }

    moveForward(0); // 停止运动
}

void GyroTimerForward(float speed, float duration, float gyroTarget)
{
    const float kp_gyro = fabs(speed) > 70 ? 1.5 : 1.0; // 陀螺仪比例系数
    const float gyroLimit = fabs(speed) < 60 ? 25 : 15; // 陀螺仪修正上限
    if (chassis.isInMotion())
    {
        chassis.cancelAllMotions();
    }
    float startTime = pros::millis();

    // 获取初始位置

    while (pros::millis() - startTime < duration)
    {

        // 陀螺仪修正
        float gyroError = gyroTarget - chassis.getPose().theta;
        gyroError = clamp(gyroError * kp_gyro, -gyroLimit, gyroLimit);

        // 输出到电机
        moveLeft(speed + gyroError);
        moveRight(speed - gyroError);

        pros::delay(10);
    }

    moveForward(0); // 停止运动
}

void TimerForward(float forwardValue, int duration)
{
    // 确保没有底盘运动
    if (chassis.isInMotion())
    {
        chassis.cancelAllMotions();
    }

    // 运行arcade控制
    int startTime = pros::millis();
    while (pros::millis() - startTime < duration)
    {
        chassis.arcade(forwardValue, 0, 1, 0); // 直行控制
        pros::delay(10);
    }

    // 停止底盘
    chassis.arcade(0, 0);
}
float clamp(float value, float minValue, float maxValue)
{
    return std::min(std::max(value, minValue), maxValue);
}

void PIDEncoderForward(float target, float timetol_ms, float initialSpeed = 0, float initialDistance = 0)
{
    const float kp = 15;
    const float ki = 0.1;
    const float kd = 0.5;

    const float errorTolerance = 0.1;
    const float dTolerance = 0.05;
    const float iMax = 20;
    const float iRange = 10;
    const float jumpTime_sec = 0.05;

    float error, prevError = 0, integral = 0, derivative, output;
    bool arrived = false;

    float startPos = getVerticalEncoder();
    float targetPos = startPos + target;

    float stableStartTime = pros::millis();
    float globalStartTime = pros::millis();
    const float deltaTime = 0.005;

    int direction = sign(target);
    if (sign(initialSpeed) != direction)
        initialSpeed = fabs(initialSpeed) * direction;

    // 起步阶段（定速移动一定距离 or 提前跳出）
    if (fabs(initialSpeed) > 0 && fabs(initialDistance) > 0)
    {
        while ((fabs(getVerticalEncoder() - startPos) < fabs(initialDistance)) &&
               (pros::millis() - globalStartTime < timetol_ms))
        {
            chassis.arcade(initialSpeed, 0, 1, 0);
            pros::delay(5);
        }
    }

    // 停止定速起步动作，开始PID控制
    if (chassis.isInMotion())
    {
        chassis.cancelAllMotions();
    }

    while (!arrived && (pros::millis() - globalStartTime < timetol_ms))
    {
        float currentPos = getVerticalEncoder();
        error = targetPos - currentPos;

        float P = kp * error;

        if (fabs(P) < iRange)
        {
            integral += error * deltaTime;
            integral = clamp(integral, -iMax, iMax);
        }
        else
        {
            integral = 0;
        }

        float I = ki * integral;
        derivative = (error - prevError) / deltaTime;
        float D = kd * derivative;
        prevError = error;

        output = clamp(P + I + D, -127, 127);
        chassis.arcade(output, 0, 1, 0);

        if (fabs(error) <= errorTolerance && fabs(derivative) <= dTolerance)
        {
            if ((pros::millis() - stableStartTime) >= jumpTime_sec * 1000)
                arrived = true;
        }
        else
        {
            stableStartTime = pros::millis();
        }

        pros::delay(5);
    }

    chassis.arcade(0, 0);
}
void setLiftTarget(float target)
{
    float current = getLiftEncoder();
    float error = target - current;

    // PID 参数
    const float kp = 1.9;
    const float ki = 0.0;
    const float kd = 1.3;
    const float errorTolerance = 1.0;
    const int maxDuration = 1500; // 最多执行时间（ms）

    static float integrator = 0;
    static float prevError = 0;
    static uint32_t startTime = pros::millis();

    uint32_t now = pros::millis();
    float derivative = error - prevError;
    prevError = error;

    if (fabs(error) < 10)
        integrator += error * ki * 1.5;
    else
        integrator += error * ki;

    integrator = clamp(integrator, -50, 50);

    float output = kp * error + integrator + kd * derivative;

    // 判断是否到达 或 超时
    if (fabs(error) <= errorTolerance || now - startTime > maxDuration)
    {
        lift(0);
        integrator = 0;
        prevError = 0;
        startTime = pros::millis(); // 重置为下次调用用
        return;
    }

    lift(clamp(output, -127, 127));
}

void lift_control()
{
    while (true)
    {
        if (autoMode)
        {
            if (lifttarget == liftmin)
            {
                // 最低点使用快速下降
                if (getLiftEncoder() > (liftmin + 5))
                    lift(-127);
                else
                    lift(0);
            }
            else if (lifttarget == firstR1Height || lifttarget == AllianceStake)
            {
                // 这些高度使用定速上升
                if (getLiftEncoder() < lifttarget)
                    lift(127);
                else
                    lift(0);
            }
            else
            {
                // 其余所有高度，包括 liftmid, lifthightarget 或自定义高度，全部用 PID 精准控制
                liftState = AUTO;
                setLiftTarget(lifttarget);
            }
        }
        else
        {
            // 手动阶段逻辑
            // 不按 R1 和 R2：自动抬或 lift 不动
            if (!R1 && !R2)
            {
                if (liftState == AUTO)
                {
                    setLiftTarget(lifttarget); // 自动调节到目标位置
                }
                else
                {
                    if (getLiftEncoder() < (liftmin + 15))
                    {
                        lift(-5);
                    }
                    else
                        lift(0);
                }
                r1Pressed = false; // 重置 R1 状态
            }
            // R1: 手动向上抬
            else if (R1)
            {
                liftState = MANUAL;
                AirIntake.retract();
                if (downPressed)
                {
                    if (!r1Pressed)
                    {
                        // 检测是否首次按下 R1
                        toggleState = !toggleState;
                        if (toggleState)
                        {
                            customLiftMax = firstR1Height; // 第一次按下，调整自定义最高点
                        }
                        else
                        {
                            customLiftMax = liftmax; // 再次按下，恢复默认最高点
                        }
                        r1Pressed = true; // 标记 R1 已按下
                    }
                }
                else
                {
                    customLiftMax = liftmax; // 无特殊状态时，默认使用最大高度
                }
                if (getLiftEncoder() < customLiftMax)
                {
                    lift(127);
                }
                else
                {
                    lift(0); // 停止
                }
            }
            // R2: 手动向下抬
            else if (R2)
            {
                liftState = MANUAL;
                r1Pressed = false;
                downPressed = false;
                if (getLiftEncoder() > (liftmin + 10))
                {
                    lift(-127);
                }
                else
                    lift(-5);
            }

            // DOWN 键：抬到高杆的高度
            if (DOWN)
            {
                liftState = AUTO;
                downPressed = true;
                r1Pressed = false;
                lifttarget = lifthightarget;
                toggleState = false;
                setLiftTarget(lifttarget); // 使用 PID 控制到目标
            }
            if (BRIGHT)
            {
                liftState = AUTO;
                downPressed = false;
                toggleState = false;
                r1Pressed = false;
                lifttarget = 209;
                setLiftTarget(lifttarget);
            }
            else if (L2)
            {

                if (getLiftEncoder() < (liftmin + 30))
                {
                    liftState = AUTO;
                    downPressed = false;
                    toggleState = false;
                    r1Pressed = false;
                    lifttarget = liftmin;
                    setLiftTarget(lifttarget); // 使用 PID 控制到目标
                }
            }
        }

        pros::delay(10); // 延迟以节约资源
    }
}

void detectColor()
{
    Optical.set_integration_time(3); // 设置传感器积分时间
    Optical.set_led_pwm(100);        // 打开传感器 LED
    while (true)
    {
        int proximity = Optical.get_proximity();
        double hue = Optical.get_hue();
        // 初始化变量
        detectedColor = "Unknown";
        needsSorting = false;
        // 检查是否检测到物体
        if (DisHook < 80)
        {
            // 判断颜色
            if (hue > 200 && hue < 280)
            {
                detectedColor = "Blue"; // 蓝色
            }
            else if (hue < 20 || hue > 280)
            {
                detectedColor = "Red"; // 红色
            }

            // 根据选择的颜色判断是否需要分色
            if (selected_color == "Red" && detectedColor == "Blue")
            {
                controller.rumble("-");
                needsSorting = true;
            }
            else if (selected_color == "Blue" && detectedColor == "Red")
            {   
                controller.rumble("-");
                needsSorting = true;
            }
        }
        // 如果未检测到物体或颜色不匹配，则不需要分色
        pros::delay(3);
    }
}

// 使用函数：设置 Hook 模式
static unsigned long stuckStartTime = 0; // 记录卡住开始时间
static bool isReversing = false;         // 标记是否处于倒转状态
static bool hasReachedSpeed = false;     // 标记是否达到过启动速度

int currentVelocity = Hook.get_actual_velocity();
void setHookMode(HookMode mode)
{
    if (hookmode != mode) // 如果模式不同才切换，避免重复执行相同模式
    {
        if (hookmode == SCORE && mode != SCORE)
        {
            // 离开 SCORE 模式时重置 hasReachedSpeed
            hasReachedSpeed = false;
        }
        hookmode = mode; // 切换模式
    }
}
int sensorHoldTime = 200;    // 颜色传感器检测时间阈值（单位：ms）
int ringEjectRotation = 120; // 甩环时履带旋转的角度
int stopAdvance = 20;
unsigned long sensorStartTime = 0; // 颜色传感器的检测开始时间
void hook_control()
{
    // 增加状态变量
    static bool isSorting = false;
    static bool hasBeenBelowThreshold = false;
    while (true)
    {
        currentVelocity = Hook.get_actual_velocity(); // 当前钩子速度
        if (autoMode)
        {
            if (hookmode == IDLE)
            {
                hasReachedSpeed = false;
                if (!hookyuli)
                {
                    stopHookToNearestSafePosition();
                }
                else
                {
                    hook(10 * hookyuli); // 默认状态：缓慢移动
                }
            }
            else if (hookmode == SCORE)
            {
                hookedRing = false;
                hookyuli = false;
                r1FirstPressed = true;
                if (intakeAssistMode)
                {
                    if (DisHook < 70)
                    {
                        intakeAssistMode = true;
                    }
                    else
                        intakeAssistMode = false;
                }
                if (needsSorting && !isSortingActive && selected_program != "Skills")
                {
                    isSortingActive = true; // 进入分环逻辑
                    sortingStopTime = 0;    // 清除停止计时
                }
                if (isSortingActive)
                {
                    if (DisHook <= 70)
                    {
                        hook(110);           // 慢速钩子
                        sortingStopTime = 0; // 重置停止计时
                    }
                    else if (DisHook > 70)
                    {
                        hook(-127); // 停止钩子
                        if (sortingStopTime == 0)
                        {
                            sortingStopTime = pros::millis(); // 记录停止时间
                        }
                        else if (pros::millis() - sortingStopTime > 250)
                        {
                            // 超过 100ms，恢复正常逻辑
                            isSortingActive = false;
                            needsSorting = false; // 标记分环完成
                            hasReachedSpeed = false;
                        }
                    }
                }
                else
                {
                    // 检测钩子的启动速度
                    if (!hasReachedSpeed && currentVelocity >= 50)
                    {
                        hasReachedSpeed = true; // 达到启动速度
                    }

                    // 如果未达到启动条件，跳过卡钩检测并正常运行
                    if (!hasReachedSpeed)
                    {
                        hook(127); // 正常吸取
                    }
                    else if (currentVelocity < 10) // 钩子速度异常低，检测是否卡住
                    {
                        if (stuckStartTime == 0)
                        {
                            stuckStartTime = pros::millis(); // 记录卡钩开始时间
                        }
                        else if (pros::millis() - stuckStartTime > 600) // 卡住超过 250ms
                        {
                            isReversing = true; // 标记进入卡钩倒转逻辑
                            hook(-127);         // 倒转钩子
                            pros::delay(150);   // 倒转持续 150ms
                            isReversing = false;
                            stuckStartTime = 0;      // 重置卡钩计时器
                            hasReachedSpeed = false; // 重置启动状态
                        }
                    }
                    else if (currentVelocity >= 10) // 钩子速度正常
                    {
                        stuckStartTime = 0; // 清空卡钩计时器
                        hook(127);
                    }
                }
            }
            else if (hookmode == REVERSE)
            {
                hasReachedSpeed = false;
                hookedRing = false;
                hookyuli = false;
                hook(-127); // 钩子反转
            }
            else if (hookmode == FORWARD)
            {
                hookyuli = false;
                r1FirstPressed = true;
                hookedRing = false;
                intakeAssistMode = false;
                hook(127);
            }
            else if (hookmode == SAVE)
            {
                r1FirstPressed = true;
                if (lifttarget == lifthightarget)
                {
                    if (abs(getLiftEncoder() - lifttarget) <= 10)
                    {
                        if (!hookedRing) // 仅在未钩到环的情况下执行
                        {
                            if (DisHook < 70) // 条件触发：检测到环
                            {
                                hookedRing = true; // 标记钩子已钩到环
                                hasReachedSpeed = false;
                                hookyuli = true;
                            }
                            else
                            {
                                if (!hasReachedSpeed && currentVelocity >= 50)
                                {
                                    hasReachedSpeed = true; // 达到启动速度
                                }

                                if (!hasReachedSpeed)
                                {
                                    hook(127); // 正常吸取
                                }
                                else if (currentVelocity < 10) // 钩子速度异常低，检测是否卡住
                                {
                                    if (stuckStartTime == 0)
                                    {
                                        stuckStartTime = pros::millis(); // 记录卡钩开始时间
                                    }
                                    else if (pros::millis() - stuckStartTime > 200) // 卡住超过 150ms
                                    {
                                        hook(-127);              // 倒转钩子
                                        pros::delay(150);        // 倒转持续 150ms
                                        stuckStartTime = 0;      // 重置卡钩计时器
                                        hasReachedSpeed = false; // 重置启动状态
                                    }
                                }
                                else if (currentVelocity >= 10) // 钩子速度正常
                                {
                                    stuckStartTime = 0; // 清空卡钩计时器
                                    hook(127);          // 正常吸取
                                }
                            }
                        }
                        else
                        {
                            hook(127); // 如果 hookedRing 为 true，不再运行钩子
                        }
                    }
                    else
                        hook(0);
                }
                else
                {
                    intakemode = 2;
                    if (!hookedRing) // 仅在未钩到环的情况下执行
                    {
                        if (DisHook < 70) // 条件触发：检测到环
                        {
                            hookedRing = true; // 标记钩子已钩到环
                            hasReachedSpeed = false;
                        }
                        else
                        {
                            if (!hasReachedSpeed && currentVelocity >= 50)
                            {
                                hasReachedSpeed = true; // 达到启动速度
                            }

                            if (!hasReachedSpeed)
                            {
                                hook(127); // 正常吸取
                            }
                            else if (currentVelocity < 10) // 钩子速度异常低，检测是否卡住
                            {
                                if (stuckStartTime == 0)
                                {
                                    stuckStartTime = pros::millis(); // 记录卡钩开始时间
                                }
                                else if (pros::millis() - stuckStartTime > 200) // 卡住超过 150ms
                                {
                                    hook(-127);              // 倒转钩子
                                    pros::delay(150);        // 倒转持续 150ms
                                    stuckStartTime = 0;      // 重置卡钩计时器
                                    hasReachedSpeed = false; // 重置启动状态
                                }
                            }
                            else if (currentVelocity >= 10) // 钩子速度正常
                            {
                                stuckStartTime = 0; // 清空卡钩计时器
                                hook(127);          // 正常吸取
                            }
                        }
                    }
                    else
                    {
                        hook(0); // 如果 hookedRing 为 true，不再运行钩子
                    }
                }
            }
            else if (hookmode == WALL)
            {
                intakeAssistMode = false;
                if (r1FirstPressed)
                {
                    hook(-15);
                    pros::delay(150); // 倒转 200ms
                    hookyuli = false;
                    hookedRing = false;
                    r1FirstPressed = false;
                    hasReachedSpeed = false;
                }
                else
                {
                    hookyuli = false;
                    hookedRing = false;
                    hasReachedSpeed = false;
                }
            }
            else if (hookmode == ADAPTIVE)
            {
                double hue = Optical.get_hue();

                if (selected_color == "Red" && hue > 200 && hue < 280 && Optical.get_proximity() > 100)
                {
                    hookmode = REVERSE;
                    intakemode = 0;
                }
                else if (selected_color == "Blue" && (hue < 20 || hue > 280) && Optical.get_proximity() > 100)
                {
                    hookmode = REVERSE;
                    intakemode = 0;
                }
                else
                {
                    hook(127);
                }
            }
        }
        else
        {
            // 默认状态：钩子不动
            if (!L2 && !L1 && !DOWN && !BB && !R1 && !R2 && !BRIGHT)
            {
                hasReachedSpeed = false;
                if (!hookyuli)
                {
                    stopHookToNearestSafePosition();
                }
                else
                {
                    hook(10 * hookyuli); // 默认状态：缓慢移动
                }
            }
            else if (L1 && L2) // 同时按下 L1 和 L2
            {
                hasReachedSpeed = false;
                hookedRing = false;
                hookyuli = false;
                hook(-127); // 钩子逆时针旋转
            }
            else if (L2 && !L1 && !R2) // 按下 L2：分环或正常逻辑
            {
                hookedRing = false;
                hookyuli = false;
                if (intakeAssistMode)
                {
                    if (DisHook <= 70)
                    {
                        intakeAssistMode = true;
                    }
                    else
                        intakeAssistMode = false;
                }
                if (needsSorting && !isSortingActive && selected_program != "Skills")
                {
                    isSortingActive = true; // 进入分环逻辑
                    sortingStopTime = 0;    // 清除停止计时
                }
                if (isSortingActive)
                {
                    // 分环逻辑：根据 DisHook 调整钩子行为
                    if (DisHook <= 70)
                    {
                        hook(110);           // 慢速钩子
                        sortingStopTime = 0; // 重置停止计时
                    }
                    else if (DisHook > 70)
                    {
                        hook(-127); // 停止钩子
                        if (sortingStopTime == 0)
                        {
                            sortingStopTime = pros::millis(); // 记录停止时间
                        }
                        else if (pros::millis() - sortingStopTime > 250)
                        {
                            // 超过 100ms，恢复正常逻辑
                            isSortingActive = false;
                            needsSorting = false; // 标记分环完成
                            hasReachedSpeed = false;
                        }
                    }
                }
                else
                {
                    hook(127);
                }
            }
            else if (DOWN) // 按下 DOWN 键：钩子特殊动作（可扩展）
            {
                r1FirstPressed = true;
                hookyuli = true;
                // if (abs(getLiftEncoder() - lifttarget) <= 10)
                // {
                //     if (!hasReachedSpeed && currentVelocity >= 30)
                //     {
                //         hasReachedSpeed = true; // 达到启动速度
                //     }
                //     if (!hasReachedSpeed)
                //     {
                //         hook(127); // 正常吸取
                //     }
                //     else if (currentVelocity < 10) // 钩子速度异常低，检测是否卡住
                //     {
                //         if (stuckStartTime == 0)
                //         {
                //             stuckStartTime = pros::millis(); // 记录卡钩开始时间
                //         }
                //         else if (pros::millis() - stuckStartTime > 400) // 卡住超过 150ms
                //         {
                //             hook(0);
                //         }
                //     }
                //     else if (currentVelocity >= 10) // 钩子速度正常
                //     {
                //         stuckStartTime = 0; // 清空卡钩计时器
                //         hook(127);          // 正常吸取
                //     }
                //     // }
                // }
                // else
                //     hook(0);
                hook(127 * (abs(getLiftEncoder() - lifttarget) <= 10));
            }
            else if (L2 && R2)
            {
                hookedRing = false;
                hookyuli = false;
                if (DisHook < 70 && !isSortingActive)
                {
                    isSortingActive = true; // 进入分环逻辑
                    sortingStopTime = 0;    // 清除停止计时
                }
                if (isSortingActive)
                {
                    // 分环逻辑：根据 DisHook 调整钩子行为
                    if (DisHook < 70)
                    {
                        hook(110);           // 慢速钩子
                        sortingStopTime = 0; // 重置停止计时
                    }
                    else if (DisHook > 70)
                    {
                        hook(-127); // 停止钩子
                        if (sortingStopTime == 0)
                        {
                            sortingStopTime = pros::millis(); // 记录停止时间
                        }
                        else if (pros::millis() - sortingStopTime > 250)
                        {
                            // 超过 100ms，恢复正常逻辑
                            isSortingActive = false;
                            needsSorting = false; // 标记分环完成
                            hasReachedSpeed = false;
                        }
                    }
                }
                // else
                // {
                //     // 检测钩子的启动速度
                //     if (!hasReachedSpeed && currentVelocity >= 50)
                //     {
                //         hasReachedSpeed = true; // 达到启动速度
                //     }

                //     // 如果未达到启动条件，跳过卡钩检测并正常运行
                //     if (!hasReachedSpeed)
                //     {
                //         hook(127); // 正常吸取
                //     }
                //     else if (currentVelocity < 10) // 钩子速度异常低，检测是否卡住
                //     {
                //         if (stuckStartTime == 0)
                //         {
                //             stuckStartTime = pros::millis(); // 记录卡钩开始时间
                //         }
                //         else if (pros::millis() - stuckStartTime > 200) // 卡住超过 250ms
                //         {
                //             isReversing = true; // 标记进入卡钩倒转逻辑
                //             hook(-127);         // 倒转钩子
                //             pros::delay(150);   // 倒转持续 150ms
                //             isReversing = false;
                //             stuckStartTime = 0;      // 重置卡钩计时器
                //             hasReachedSpeed = false; // 重置启动状态
                //         }
                //     }
                //     else if (currentVelocity >= 10) // 钩子速度正常
                //     {
                //         stuckStartTime = 0; // 清空卡钩计时器
                //         hook(127);          // 正常吸取
                //     }
                // }
            }
            else if (R1)
            {
                intakeAssistMode = false;
                if (r1FirstPressed)
                {
                    hook(-15);
                    pros::delay(150); // 倒转 200ms
                    hookyuli = false;
                    hookedRing = false;
                    r1FirstPressed = false;
                    hasReachedSpeed = false;
                }
                else
                {
                    hookyuli = false;
                    hookedRing = false;
                    hasReachedSpeed = false;
                }
            }
            else if (R2)
            {
                hookyuli = false;
                hook(0);
            }
        }
        pros::delay(3); // 延迟节约资源
    }
}

// Intake Control

int intakespeed = -127;
void intake_control()
{
    while (true)
    {
        if (autoMode)
        {
            // 自动时段逻辑
            if (intakemode == 0)
            {

                intake(15 * intakeAssistMode); // 默认小吸力
            }
            else if (intakemode == 1)
            {
                if ((needsSorting && DisHook < 60) || intakeAssistMode)
                {
                    intake(0);
                }
                else
                {
                    intake(127);
                }
            }
            else if (intakemode == -1)
            {
                intakeAssistMode = false;
                intake(intakespeed);
            }
            else if (intakemode == 2)
            {
                if (!hookedRing)
                {
                    intake(127);
                }
                else if (hookedRing)
                {
                    if (DisIntake > 100)
                    {
                        intake(127);
                    }
                    else
                    {
                        intakeAssistMode = true;
                        intake(0);
                    }
                }
            }
        }
        else
        {
            // 手动时段逻辑
            if (!L1 && !L2 && !DOWN && !R1 && !BRIGHT)
            {
                intake(15 * intakeAssistMode); // 默认小余力
            }
            else if (L1)
            {
                intakeAssistMode = false; // 吐出
                intakedRing = false;
                intake(-127);
            }
            else if (L2)
            {
                intakedRing = false;
                if ((needsSorting && DisHook < 70) || intakeAssistMode)
                {
                    intake(0);
                }
                else
                {
                    intake(127);
                }
            }

            else if (DOWN)
            {
                // if (DisIntake < 100)
                // {
                //     hookedRing = false;
                // }
                intake(127);
            }
        }
        pros::delay(3); // 延迟节约资源
    }
}

void find_tracking_center(int turnVoltage, uint32_t time)
{
    // 初始化坐标
    chassis.setPose(0, 0, 0);
    uint32_t start_time = pros::millis();

    // 开始旋转
    left_motors.move_voltage(-turnVoltage);
    right_motors.move_voltage(+turnVoltage);
    // 输出头部提示
    std::cout << "Tracking center data:\n";
    std::cout << "Time(ms) | X-Position | Y-Position\n";
    std::cout << "-----------------------------------\n";

    // 数据采集循环
    while (pros::millis() - start_time < time)
    {
        float x = chassis.getPose().x;
        float y = chassis.getPose().y;

        // 输出数据，保留5位小数，时间戳相对于开始时间
        std::cout << std::setw(8) << pros::millis() - start_time << " ms | "
                  << std::fixed << std::setprecision(5)
                  << std::setw(11) << x << " | "
                  << std::setw(11) << y << "\n";

        pros::delay(20); // 延迟以稳定采样
    }

    // 停止机器人
    chassis.cancelAllMotions();
}
// 将编码器单位转换为英寸
float unitsToInches(int encoderUnits)
{
    return static_cast<float>(encoderUnits) / UNITS_PER_INCH;
}

void print_controller()
{
    if (currentPage == 0)
    {
        pros::delay(50);
        controller.print(0, 0, "L:%.0fV:%.0f", getLiftEncoder(), getVerticalEncoder());
        pros::delay(50); // 延迟 50ms，确保内容刷新
        controller.print(1, 0, "O:%dD:%dH:%.0f", Optical.get_proximity(), DisHook, Optical.get_hue());
        pros::delay(50); // 延迟 50ms
        // 打印第三行内容
        controller.print(2, 0, "%.0f %.0f %.0f ", chassis.getPose().x, chassis.getPose().y, chassis.getPose().theta);
    }
    else if (currentPage == 1)
    {
        pros::delay(50);
        controller.print(0, 0, "B: %.0f C: %s ", pros::battery::get_capacity(), selected_color.c_str());
        pros::delay(50); // 延迟 50ms，确保内容刷新
        controller.print(1, 0, "Program: E:%d", elim);
        // 打印第三行内容
        pros::delay(50); // 延迟 50ms，确保内容刷新
        controller.print(2, 0, "%s", selected_program.c_str());
    }
}
float recordx = 0;
float recordy = 0;
float recordg = 0;
void print_lcd()
{
    pros::delay(50); //  delay to save resources
    // 第二行：颜色和程序
    pros::lcd::print(0, "Color: %s Program: %s", selected_color.c_str(), selected_program.c_str());
    pros::delay(50);
    pros::lcd::print(1, "X: %.1f Y: %.1f G: % .1f ", chassis.getPose().x, chassis.getPose().y, chassis.getPose().theta);
    pros::delay(50);
    pros::lcd::print(6, "L: %.0f", getHookEncoder());
    pros::delay(50);
}

void print()
{
    while (true)
    {
        if (!(printTimer % 25))
        {
            pros::delay(50);
            controller.clear();
            print_controller();
            // check_status();
            print_lcd();
            pros::lcd::print(2, "LF:%.1f LM:%.1f LB:%.1f LiftL:%.1f",
                             left_motors.get_temperature(0), // 左前马达
                             left_motors.get_temperature(1), // 左中马达
                             left_motors.get_temperature(2),
                             LiftL.get_temperature()); // 左后马达

            // 打印底盘右侧马达温度
            pros::delay(50);
            pros::lcd::print(3, "RF:%.1f RM:%.1f RB:%.1f Lift:%.1f",
                             right_motors.get_temperature(0), // 右前马达
                             right_motors.get_temperature(1), // 右中马达
                             right_motors.get_temperature(2),
                             LiftR.get_temperature()); // 右后马达

            // 打印升降、吸取和钩子马达温度
            pros::lcd::print(4, "Hook:%.1f Intake:%.1f", Hook.get_temperature(), Intake.get_temperature());
            pros::delay(50);
            pros::lcd::print(5, "Hook:&.1f", getHookEncoder());
            pros::delay(50);
        }
        printTimer++;
        pros::delay(10);
    }
}

#endif