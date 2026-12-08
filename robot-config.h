#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#include "lemlib/api.hpp"
#include "api.h"

#include <map>
using namespace std;
bool autoMode = false;
bool elim = false;
int intakemode = 0;

// 定义lift变量

float liftmid = 135;        // 中间高度
float liftmax = 315;       // 抬升的最高点
float liftmin = 0;         // 抬升的最低点
float lifthightarget = 43; // 吸高杆环的位置
int lift_State = 1;
float firstR1Height = 215;  // 第一次按下 R1 时的高度值
float lifttarget = liftmin; // 抬升目标值
float liftdifference = 4;
int liftTargetTolerance = 10;
int printTimer = 0;
int l1PressTime = 0;
bool autoLift = false;
bool toggleState = false; // 切换状态
bool downPressed = false; // 是否按下 DOWN 键
bool r1Pressed = false;   // 是否按下 R1 键（首次按下检测）
bool r1FirstPressed = true;
bool bbFirstPressed = true;
bool bsave = false;
bool bsort = false;
bool firstpto = false;
bool hookedRing = false; // 标记是否钩过一个环
bool intakedRing = false;
bool needsSorting = false;
bool liftMovingUp = true; // 当前是否在向上移动
bool isSortingActive = false;
bool l1PressedLast = false; // 标志位，记录上一次是否按下 L1
bool hookyuli = false;
static unsigned long sortingStopTime = 0;
float customLiftMax = liftmax; // 自定义最高点

float AllianceStake = 242;
// 读到不要的颜色并且
int matchcolor = 1;
int currentPage = 0;
int proximitylimit = 130; // 定义接近阈值
enum LiftState
{
    MANUAL,
    AUTO
};

LiftState liftState = MANUAL;
void No_Wall_Negetive();
void No_Wall_Negetive_Elim();
void First_Wall_Postive();
void First_Wall_Postive_Elim();
void First_Wall_Negetive();
void First_Wall_Negetive_Elim();
void Solo_WinpPoint();
// 自动程序映射及名称简化
std::vector<std::pair<std::string, void (*)()>> auto_programs = {
    {"NoWalNeg", No_Wall_Negetive}, // No_Wall_Negetive 自动程序
    {"NoWalNegElim", No_Wall_Negetive_Elim},
    {"FWalPos", First_Wall_Postive},
    {"FWalPosElim", First_Wall_Postive_Elim},
    {"FWalNeg", First_Wall_Negetive},
    {"FWalNegElim", First_Wall_Negetive_Elim},
    {"soloWP", Solo_WinpPoint},
};


int color_multiplier = 1; // 默认为红方（正常转向）
// 颜色选项
std::vector<std::string> colors = {"Red", "Blue"}; // 红色和蓝色

// 当前选程和颜色
std::string selected_program = "NoWallNegetive"; // 默认程序为 Wall_Negetive
std::string selected_color = "Red";      // 默认颜色为 Red
std::string oppiste_color = "BLUE";      // 默认颜色为 Red
std::string detectedColor = "None";      // 当前检测到的颜色

auto program_it = auto_programs.begin();
int color_index = 0;
int program_index = 0;
// 按键状态变量
bool LEFTpressed = false;
bool UPpressed = false;
bool BAPressed = false;
bool BXPressed = false;
bool BBPressed = false;
bool BYPressed = false;
bool RIGHTPressed = false;
bool R1Pressed = false;
bool R2Pressed = false;
bool DOWNPressed = false;
bool L1Pressed = false;
bool L2Pressed = false;
bool Ch2Pressed = false;
// 定义每英寸的编码器单位数
const int UNITS_PER_INCH = 5466;
pros::Controller controller(pros::E_CONTROLLER_MASTER);
pros::MotorGroup left_motors({-3, 1, -2}, pros::MotorGearset::blue);
// left motors use 600 RPM cartridges
pros::MotorGroup right_motors({13, -11, 12}, pros::MotorGearset::blue);
// right motors use 600 RPM cartridges
pros::Motor LiftL(-6, pros::MotorGearset::green);
pros::Motor LiftR(5, pros::MotorGearset::green);
pros::Motor Intake(-14, pros::MotorGearset::green);
pros::Motor Hook(20, pros::MotorGearset::green);

// create an imu on port 10
pros::Imu imu(15);
// horizontal tracking wheel encoder
pros::Rotation horizontal_encoder(-16);
// vertical tracking wheel encoder
pros::Rotation vertical_encoder(8);
//pros::Rotation lift_encoder(8);
//pros::Rotation hook_encoder(8);
//pros::Distance DMogo(8);
pros::Distance DIntake(21);
pros::Distance DHook(21);
pros::Optical Optical(7);
pros::ADIPneumatics StakeClaw('F', LOW);
pros::ADIPneumatics PTO('G', LOW);
pros::ADIPneumatics Wing('D', LOW);
pros::ADIPneumatics AirIntake('E', LOW);
pros::ADIPneumatics HighHang('H', LOW);

#define R1 controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)
#define R2 controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)
#define L1 controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)
#define L2 controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)
#define BX controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)
#define BA controller.get_digital(pros::E_CONTROLLER_DIGITAL_A)
#define BY controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y)
#define BB controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)
#define UP controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)
#define DOWN controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)
#define BLEFT controller.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT)
#define BRIGHT controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT)
#define DisMogo DMogo.get_distance()
#define DisIntake DIntake.get_distance()
#define DisHook DHook.get_distance()

// lateral motion controller
lemlib::ControllerSettings linearController(
    8.5,  // proportional gain (kP) - 提升初始响应速度
    0.25, // integral gain (kI) - 防止积分过冲
    60,   // derivative gain (kD) - 增强稳定性
    3,    // anti windup - 保持
    0.5,  // small error range, in inches - 保持
    400,  // small error range timeout, in milliseconds - 减少
    3,    // large error range, in inches - 保持
    1500, // large error range timeout, in milliseconds - 保持
    110   // maximum acceleration (slew) - 增加
);

// angular motion controller
lemlib::ControllerSettings angularController(
    1.8,  // proportional gain (kP) - 稍微降低，减少过冲   //第一版： 3.0; 0.25; 38   //第二版：1.8; 0.2; 12   //1.85; 0.19; 16.6  //1.85 0.2 11.5 7  //1.83 0.19 11.7 7.1  //1.825 0.19 11.7 7.1
    0.2,  // integral gain (kI) - 增加稳态误差修正能力
    14.5, // derivative gain (kD) - 增加，抑制振荡
    6.2,  // anti windup - 保持当前 //5
    1,    // small error range, in inches - 保持当前   //0.2
    200,  // small error range timeout, in milliseconds   //200
    2.0,  // large error range, in inches - 保持当前   //2.0
    500,  // large error range timeout, in milliseconds    //1000
    0     // maximum acceleration (slew) - 禁用加速度限制
);

// drivetrain settings
lemlib::Drivetrain drivetrain(&left_motors,               // left motor group
                              &right_motors,              // right motor group
                              12.44,                      // 12.6 inch track width
                              lemlib::Omniwheel::NEW_325, // using new 325" omnis
                              450,                        // drivetrain rpm is 360
                              2                           // horizontal drift is 2 (for now)
);

// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttleCurve(20,   // joystick deadband out of 127
                                     10,   // minimum output where drivetrain will move out of 127
                                     1.019 // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steerCurve(20,   // joystick deadband out of 127
                                  10,   // minimum output where drivetrain will move out of 127
                                  1.019 // expo curve gain
);
lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_encoder, lemlib::Omniwheel::NEW_2, -2.7); //-2.32
// vertical tracking wheel
lemlib::TrackingWheel vertical_tracking_wheel(&vertical_encoder, lemlib::Omniwheel::NEW_2, -1.27); //-2.83
lemlib::OdomSensors sensors(&vertical_tracking_wheel,                                            // vertical tracking wheel 1, set to null
                            nullptr,                                                             // vertical tracking wheel 2, set to nullptr as we are using IMEs
                            &horizontal_tracking_wheel,                                          // horizontal tracking wheel 1
                            nullptr,                                                             // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu                                                                 // inertial sensor
);

lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);
/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
#endif // ROBOT_CONFIG_HPP