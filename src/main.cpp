#include "autonomous.h"

void initialize()
{
  pros::lcd::initialize(); // initialize brain screen
  lift(-10);
  pros::delay(200);
  lift(0);
  LiftL.tare_position();
  LiftR.tare_position();
  chassis.calibrate(); // calibrate sensors
  chassis.setPose(0, 0, 0, true);
  pros::Task lift_task(lift_control);
  pros::Task hook_task(hook_control);
  pros::Task intake_task(intake_control);
  pros::Task color_task(detectColor);
  pros::Task print_task(print);
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled()
{
  // HighHang.retract();
  
  PTO.retract();
}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
ASSET(skills_txt);

void autonomous()
{
  autoMode = true;
  currentPage = 0;
  int starttime = pros::millis();
  // 从自动程序列表中查找并运行选择的程序
  for (const auto &program : auto_programs)
  {
    if (program.first == selected_program)
    {
      program.second(); // 运行对应的函数
      break;
    }
  }
  //PIDEncoderForward(5,500,25,3);
  //    int time = pros::millis();
  //    float target_position = 90; // 示例目标值
  //    chassis.turnToHeading(target_position, 100000);
  //    while (true)
  //    {
  //      float current_position = chassis.getPose().theta;
  //      float error = target_position - current_position;
  //      // 输出时间、当前位置、目标值和误差
  //      std::cout << "Time: " << pros::millis() - time << " ms, "
  //                << "Error: " << error << std::endl;
  //      pros::delay(8);
  //    }
  cout << pros::millis() - starttime << endl;
}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */

void opcontrol()
{
  bool isDrivingAutoForward = false;
  int autoForwardStartTime = 0;
  autoMode = false;
  AirIntake.retract();
  lifttarget = liftmin;
  chassis.setBrakeMode(MOTOR_BRAKE_COAST);
  // loop forever
  while (true)
  {
    // get left y and right x positions
    int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
    if (UP && !UPpressed)
    {
      if (currentPage == 0)
        AirIntake.toggle();
      currentPage = 0;
    }
    if (BB && !BBPressed)
    {
      chassis.setBrakeMode(MOTOR_BRAKE_HOLD);
      chassis.arcade(0, 0, 0.7);
      PTO.extend();
      pros::delay(200);
      PTO.retract();
      firstpto = true;
    }
    if (BX && !BXPressed)
    {
      PTO.toggle();
    }
    if (BY && !BYPressed)
    {
      StakeClaw.toggle();
    }
    if (firstpto)
    {
      if (BA && !BAPressed)
      {
        HighHang.toggle();
        if (!HighHang.is_extended() && PTO.is_extended())
        {
          isDrivingAutoForward = true;
          autoForwardStartTime = pros::millis();
          moveForward(100); // 放绳子的速度
        }
      }

      if (isDrivingAutoForward)
      {
        if (pros::millis() - autoForwardStartTime > 600) // 放绳子的时间
        {
          moveForward(0);
          isDrivingAutoForward = false;
        }
      }
      else
      {
        chassis.arcade(leftY, 0.9 * rightX, 0.7); // 绳子自动放完结束后恢复摇杆控制
      }
    }
    else
    {
      if (BA && !BAPressed)
      {
        currentPage = 1;
        color_index = (color_index + 1) % colors.size();
        selected_color = colors[color_index];
        color_multiplier = (selected_color == "Red") ? 1 : -1;
      }
      chassis.arcade(leftY, 0.9 * rightX, 0.7); // 全程摇杆控制
    }
    if (BLEFT && !LEFTpressed)
    {
      currentPage = 1;
      program_index = (program_index + 1) % auto_programs.size();
      selected_program = auto_programs[program_index].first;
    }
    BAPressed = BA;
    BBPressed = BB;
    BYPressed = BY;
    LEFTpressed = BLEFT;
    UPpressed = UP;
    BXPressed = BX;
    RIGHTPressed = BRIGHT;
    // delay to save resources
    pros::delay(3);
  }
}