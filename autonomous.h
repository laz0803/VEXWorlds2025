#ifndef AUTONOMOUS_H
#define AUTONOMOUS_H
#include "basic.h"
// 自动程序函数声明

void No_Wall_Negetive() //also the latter part of first wall negative
{   
    chassis.setBrakeMode(MOTOR_BRAKE_BRAKE);
    chassis.moveToPoint(6.5 * color_multiplier, -25, 800, {.forwards = false, .maxSpeed = 100, .minSpeed = 60});
    lifttarget = liftmin;
    chassis.waitUntilDone();
    StakeClaw.extend();
    TimerForward(-30, 150);//first goal 
    // chassis.moveToPoint(10 * color_multiplier, -38, 350, {.forwards = false});
    chassis.turnToPoint(24 * color_multiplier, -48, 500);
    chassis.waitUntilDone();
    setHookMode(SCORE);
    lifttarget = 200;
    intakemode = 1;
    chassis.moveToPoint(24 * color_multiplier, -47.5, 850, {.minSpeed = 5});//first ring
    chassis.waitUntilDone();
    pros::delay(100);
    chassis.moveToPoint(15 * color_multiplier, -32.2, 900, {.forwards = false, .maxSpeed = 127, .minSpeed = 5});//////back out
    chassis.waitUntilDone();
    chassis.turnToPoint(27 * color_multiplier, -33, 650, {.maxSpeed = 127});
    chassis.moveToPoint(27 * color_multiplier, -33, 500, {.maxSpeed = 127, .minSpeed = 127});// second ring
    chassis.waitUntilDone();
    chassis.moveToPoint(33 * color_multiplier, -47, 1000, {.maxSpeed = 127, .minSpeed = 10});//third ring
    chassis.waitUntilDone();
    pros::delay(100);
    //TimerForward(-127, 300); 
    // chassis.moveToPoint(20 * color_multiplier, -38, 500, {.forwards = false, .maxSpeed = 127});
    //chassis.turnToPoint(33 * color_multiplier, 5, 800);
    chassis.waitUntilDone();
    setHookMode(SCORE);
    lifttarget = 90;
    chassis.moveToPoint(42 * color_multiplier, -0.5, 1200, {.forwards = false, .maxSpeed = 127, .minSpeed = 0});
    chassis.turnToHeading(38 * color_multiplier, 700);
    chassis.waitUntilDone();
    lifttarget = 210;
    TimerForward(45, 150); // 700//fourth ring
    pros::delay(100);
    TimerForward(127, 200);
    pros::delay(50);
    TimerForward(127, 200);
    pros::delay(50);    
    TimerForward(127, 200);
    pros::delay(100);                                                                                                            // 700
    chassis.moveToPoint(chassis.getPose().x - (3 * color_multiplier), chassis.getPose().y - 3, 400, {.forwards = false, .maxSpeed = 20}); // 39 12 36 8
    chassis.waitUntilDone();
    AirIntake.extend(); 
    pros::delay(100); // 300
    chassis.setBrakeMode(MOTOR_BRAKE_COAST);
    TimerForward(60, 400);//fifth ring
    AirIntake.retract();
    lifttarget = 90;
    pros::delay(200);
    chassis.waitUntilDone();
    chassis.setBrakeMode(MOTOR_BRAKE_BRAKE);
    //lifttarget = liftmin;
    chassis.moveToPoint(3 * color_multiplier, -7.5, 600, {.forwards = false, .maxSpeed = 127});
    chassis.waitUntilDone();
    //setHookMode(SAVE);
    chassis.turnToHeading(-90 * color_multiplier, 650, {.maxSpeed = 127});
    chassis.waitUntilDone();
    AirIntake.extend();
    setHookMode(SCORE);

    if (!elim)
    {
        chassis.moveToPoint(-10 * color_multiplier, -7.5, 600, {.maxSpeed = 127, .minSpeed = 40});
        chassis.waitUntilDone();
        chassis.moveToPoint(-14 * color_multiplier, -7.5, 600, {.maxSpeed = 30, .minSpeed = 30});
        chassis.waitUntilDone();
        AirIntake.retract();
        pros::delay(200);//sixth ring
        chassis.setBrakeMode(MOTOR_BRAKE_COAST);
        chassis.moveToPoint(-5 * color_multiplier, -7.5, 600, {.forwards = false, .maxSpeed = 127});
        chassis.waitUntilDone();
        chassis.turnToHeading(-168 * color_multiplier, 700);
        chassis.waitUntilDone();
        lifttarget = 185;
        TimerForward(90, 300);
    }
    else
    {
        chassis.moveToPoint(-10 * color_multiplier, -7.5, 600, {.maxSpeed = 127, .minSpeed = 40});
        chassis.waitUntilDone();
        chassis.moveToPoint(-14 * color_multiplier, -7.5, 600, {.maxSpeed = 30, .minSpeed = 30});
        chassis.waitUntilDone();
        AirIntake.retract();
        pros::delay(200);//sixth ring

        chassis.setBrakeMode(MOTOR_BRAKE_COAST);
        //chassis.turnToPoint(-75 * color_multiplier, 0 , 700, {.forwards = false, .maxSpeed = 127, .minSpeed = 10});
        //chassis.waitUntilDone();
        pros::delay(100);
        chassis.setBrakeMode(MOTOR_BRAKE_COAST);
       // StakeClaw.retract();
       chassis.turnToHeading(0 * color_multiplier, -10);
        TimerForward(-127, 1000);
    }
}

void No_Wall_Negetive_Elim(){
    elim = true;
    No_Wall_Negetive();
}

void First_Wall_Negetive()
{
    chassis.setBrakeMode(MOTOR_BRAKE_BRAKE);
    AirIntake.retract();
    lifttarget = AllianceStake;
    TimerForward(30,300);
    chassis.moveToPoint(4 * color_multiplier, 0, 300, {.forwards = false, .minSpeed = 20, .earlyExitRange = 2});
    No_Wall_Negetive();
}

void First_Wall_Negetive_Elim(){
    elim = true;
    First_Wall_Negetive();
}

void First_Wall_Postive() // 1+4
{
    // 3.2,7.6
    chassis.setBrakeMode(MOTOR_BRAKE_BRAKE);

    lifttarget = AllianceStake;
    TimerForward(30,300);
    chassis.moveToPoint(-2.3 * color_multiplier, 4.0, 350, {.forwards = false});
    AirIntake.extend();
    chassis.waitUntilDone();
    intakemode = 1;
    chassis.turnToPoint(14 * color_multiplier, -3, 500);
    chassis.waitUntilDone();
    // lifttarget = liftmin;
    chassis.moveToPoint(14 * color_multiplier, -3, 500);
    chassis.waitUntilDone();
    pros::delay(150);
    AirIntake.retract();
    pros::delay(150);
    lifttarget = 90;
    chassis.turnToPoint(-2.3 * color_multiplier, -21.2, 800,
                        {.forwards = false, .maxSpeed = 110, .minSpeed = 50});
    chassis.moveToPoint(-1.5 * color_multiplier, -23, 800,
                        {.forwards = false, .maxSpeed = 110, .minSpeed = 50});

    chassis.moveToPoint(-6.2 * color_multiplier, -32, 400,
                        {.forwards = false, .maxSpeed = 40, .minSpeed = 30});
    chassis.waitUntilDone();
    StakeClaw.extend();
    pros::delay(150);
    intakemode = 1;
    /////
    chassis.turnToPoint(-38 * color_multiplier, -32, 500);
    chassis.waitUntilDone();
    setHookMode(SCORE);
    chassis.moveToPoint(-42 * color_multiplier, -32, 600);
    chassis.turnToPoint(-42 * color_multiplier, 1, 700);
    chassis.moveToPoint(-42 * color_multiplier, 1, 1200);
    chassis.waitUntil(5);
    intakemode = -1;
    chassis.turnToHeading(-38 * color_multiplier, 500, {.minSpeed = 00});
    chassis.waitUntilDone();
    intakemode = 1;
    TimerForward(50, 200);
    pros::delay(100);
    TimerForward(127, 500);
    chassis.waitUntilDone();
    PIDEncoderForward(-10, 300);
    pros::delay(150);
    TimerForward(65, 800);
    PIDEncoderForward(-10, 300);
    pros::delay(200);
    TimerForward(65, 500);
    PIDEncoderForward(-10, 300);
    pros::delay(200);
    TimerForward(65, 500);
    PIDEncoderForward(-15, 400);
    setHookMode(IDLE);  
    chassis.turnToHeading(135 * color_multiplier, 700);
    chassis.waitUntilDone();
    StakeClaw.retract();
    if (!elim)
    {   
        chassis.setBrakeMode(MOTOR_BRAKE_COAST);
        chassis.turnToHeading(115 * color_multiplier, 700);
        chassis.waitUntilDone();
        PIDEncoderForward(32, 600);
        chassis.waitUntilDone();
        lifttarget = 220;
    }
    else
    {   
        TimerForward(-127, 600);
        lifttarget = 0;
        chassis.setBrakeMode(MOTOR_BRAKE_BRAKE);
        TimerForward(127, 400);
        chassis.turnToPoint(-30 * color_multiplier, -45, 1200, {.forwards = false, .maxSpeed = 127});
        chassis.moveToPoint(-30 * color_multiplier, -45, 1200, {.forwards = false, .maxSpeed = 90});
        chassis.waitUntilDone();
    }
}

void First_Wall_Postive_Elim(){
    elim = true;
    First_Wall_Postive();
}

void Solo_WinpPoint()
{ // 3.2,7.6
    chassis.setBrakeMode(MOTOR_BRAKE_BRAKE);
    lifttarget = AllianceStake;
    TimerForward(30,300);
    chassis.moveToPoint(4 * color_multiplier, 0, 300, {.forwards = false, .minSpeed = 20, .earlyExitRange = 2});
    chassis.moveToPoint(6.8 * color_multiplier, -26.8, 1000, {.forwards = false, .maxSpeed = 127, .minSpeed = 25});
    lifttarget = liftmin;
    chassis.waitUntilDone();
    TimerForward(-45, 150);
    StakeClaw.extend();//first goal
    pros::delay(150);
    intakemode = 1;
    setHookMode(SCORE);
    chassis.turnToPoint(33 * color_multiplier, -32, 500, {.minSpeed = 15});
    chassis.moveToPoint(33 * color_multiplier, -32, 700, {.minSpeed = 60});//first ring
    //chassis.turnToHeading(169 * color_multiplier, 500, {.minSpeed = 45, .earlyExitRange = 2});
    chassis.moveToPoint(37 * color_multiplier, -45.5, 700, {.minSpeed = 60});//second ring
    chassis.waitUntilDone();
    pros::delay(150);
    // chassis.moveToPoint(39 * color_multiplier, -7, 1200, {.forwards = false, .maxSpeed = 127, .minSpeed = 40});
    // chassis.turnToHeading(50 * color_multiplier, 600,{.maxSpeed = 100, .minSpeed = 0});
    // chassis.waitUntilDone();
    // PIDEncoderForward(10, 450);//third ring
    // TimerForward(127, 350);
    // chassis.waitUntilDone();
    // chassis.turnToHeading(50 * color_multiplier, 300, {.minSpeed = 35});
    // chassis.waitUntilDone();
    // TimerForward(127, 350);
    // chassis.waitUntilDone();
    chassis.moveToPoint(29.5 * color_multiplier, -7.5, 1200, {.forwards = false,.maxSpeed = 127, .minSpeed = 50});//600
    //setHookMode(SAVE);
    chassis.turnToHeading(-90 * color_multiplier, 600, {.minSpeed = 25});
    chassis.moveToPoint(-14 * color_multiplier, -7.5, 1000, {.minSpeed = 0});
    AirIntake.extend();
    setHookMode(SCORE);
    chassis.waitUntil(8.8);
    setHookMode(SAVE);
    chassis.waitUntilDone();
    AirIntake.retract();
    chassis.moveToPoint(-37 * color_multiplier, -7.5, 850, {.maxSpeed = 127,.minSpeed = 20});//fourth ring
    chassis.waitUntil(10);
    StakeClaw.retract();
    chassis.waitUntilDone();
    chassis.turnToHeading(0 * color_multiplier, 600, {.minSpeed = 25});
    chassis.moveToPoint(-41 * color_multiplier, -26.8, 1000, {.forwards = false, .maxSpeed = 127, .minSpeed = 5});
    chassis.waitUntilDone();
    TimerForward(-45, 300);
    StakeClaw.extend();//second goal
    pros::delay(150);
    setHookMode(SCORE);
    chassis.turnToHeading(-91 * color_multiplier, 600, {.minSpeed = 30});
    chassis.moveToPoint(-60 * color_multiplier, -32, 850, {.maxSpeed = 127,.minSpeed = 60});//fifth ring
    chassis.waitUntilDone();
    setHookMode(SCORE);
    pros::delay(200);
    chassis.moveToPoint(-48 * color_multiplier, -32, 500, {.forwards = false, .minSpeed = 127});
    chassis.waitUntilDone();
    pros::delay(350);
    chassis.moveToPoint(-31 * color_multiplier, -45, 700, {.forwards = false, .maxSpeed = 127, .minSpeed = 5});
    chassis.setBrakeMode(MOTOR_BRAKE_COAST);
    lifttarget = 65;
    // chassis.turnToHeading(-45 * color_multiplier, 600);
    chassis.waitUntil(6);
    setHookMode(IDLE);
    chassis.waitUntilDone();
    lifttarget = 58;
}

#endif