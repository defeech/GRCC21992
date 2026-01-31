/*   MIT License
 *   Copyright (c) [2025] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.Locale;

/*
This opmode shows how to use the goBILDA® Pinpoint Odometry Computer.
The goBILDA Odometry Computer is a device designed to solve the Pose Exponential calculation
commonly associated with Dead Wheel Odometry systems. It reads two encoders, and an integrated
system of senors to determine the robot's current heading, X position, and Y position.

it uses an ESP32-S3 as a main cpu, with an STM LSM6DSV16X IMU.
It is validated with goBILDA "Dead Wheel" Odometry pods, but should be compatible with any
quadrature rotary encoder. The ESP32 PCNT peripheral is speced to decode quadrature encoder signals
at a maximum of 40mhz per channel. Though the maximum in-application tested number is 130khz.

The device expects two perpendicularly mounted Dead Wheel pods. The encoder pulses are translated
into mm and their readings are transformed by an "offset", this offset describes how far away
the pods are from the "tracking point", usually the center of rotation of the robot.

Dead Wheel pods should both increase in count when moved forwards and to the left.
The gyro will report an increase in heading when rotated counterclockwise.

The Pose Exponential algorithm used is described on pg 181 of this book:
https://github.com/calcmogul/controls-engineering-in-frc

For support, contact tech@gobilda.com

-Ethan Doaks
 */
@TeleOp(name="odometryDriveCheckWheels", group="Linear OpMode")
//@Disabled

public class odometryDriveCheckWheels extends LinearOpMode {

    private ColorSensor colorSensor2;

    NormalizedColorSensor colorSensor;
    //TestBenchColor bench = new TestBenchColor();
    double ticks = 2786.2;
    double newTarget;

    GoBildaPinpointDriver odo; // Declare OpMode member for the Odometry Computer
    private DcMotor RF = null;
    private DcMotor RB = null;
    private DcMotor LF = null;
    private DcMotor LB = null;
    private DcMotor SM = null;

    private DcMotorEx PP = null;

    private DcMotor CM = null;
    private Servo PDF = null;

    private Servo ser = null;
    double x = 0, y = 0, r = 0,s = 0;
    double oldTime = 0;
    private boolean sp = false;
    private boolean sb = false;
    private boolean sn = false;


    private ElapsedTime runtime = new ElapsedTime();
    private ElapsedTime specificTimer = new ElapsedTime();

   /* PIDFCoefficients pidf = new PIDFCoefficients(10, 3, 0, 12);
    motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf); */

    private double headingOffset = 0;
    private boolean lastResetState = false;

    @Override
    public void runOpMode() {

        //TestBenchColor colorSensor = new TestBenchColor();
        //colorSensor.init(hardwareMap);

        // Initialize the hardware variables. Note that the strings used here must correspond
        // to the names assigned during the robot configuration step on the DS or RC devices.


        odo = hardwareMap.get(GoBildaPinpointDriver.class,"odo");

        RF = hardwareMap.get(DcMotor.class, "rf");
        RB = hardwareMap.get(DcMotor.class, "rb");
        LF = hardwareMap.get(DcMotor.class, "lf");
        LB = hardwareMap.get(DcMotor.class, "lb");
        SM = hardwareMap.get(DcMotor.class, "sm");
        CM = hardwareMap.get(DcMotor.class, "cm");

        colorSensor2 = hardwareMap.get(ColorSensor.class, "colorSensor2");

        //PDF = hardwareMap.get(Servo.class, "pdf");

        // CM.setDirection(DcMotorSimple.Direction.REVERSE);
        RF.setDirection(DcMotorSimple.Direction.REVERSE);
        RB.setDirection(DcMotorSimple.Direction.REVERSE);
        LF.setDirection(DcMotorSimple.Direction.FORWARD);
        LB.setDirection(DcMotorSimple.Direction.FORWARD);
        //PDF.setDirection(DcMoptorSimple.Direction.FORWARD);
        SM.setDirection(DcMotorSimple.Direction.REVERSE);

        RF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        RB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        LF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        LB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        SM.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        SM.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        //SM.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        /*
        Set the odometry pod positions relative to the point that the odometry computer tracks around.
        The X pod offset refers to how far sideways from the tracking point the
        X (forward) odometry pod is. Left of the center is a positive number,
        right of center is a negative number. the Y pod offset refers to how far forwards from
        the tracking point the Y (strafe) odometry pod is. forward of center is a positive number,
        backwards is a negative number.
         */
        odo.setOffsets(-84.0, -168.0, DistanceUnit.MM); //these are tuned for 3110-0002-0001 Product Insight #1

        /*
        Set the kind of pods used by your robot. If you're using goBILDA odometry pods, select either
        the goBILDA_SWINGARM_POD, or the goBILDA_4_BAR_POD.
        If you're using another kind of odometry pod, uncomment setEncoderResolution and input the
        number of ticks per unit of your odometry pod.
         */
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        //odo.setEncoderResolution(13.26291192, DistanceUnit.MM);


        /*
        Set the direction that each of the two odometry pods count. The X (forward) pod should
        increase when you move the robot forward. And the Y (strafe) pod should increase when
        you move the robot to the left.
         */
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);


        /*
        Before running the robot, recalibrate the IMU. This needs to happen when the robot is stationary
        The IMU will automatically calibrate when first powered on, but recalibrating before running
        the robot is a good idea to ensure that the calibration is "good".
        resetPosAndIMU will reset the position to 0,0,0 and also recalibrate the IMU.
        This is recommended before you run your autonomous, as a bad initial calibration can cause
        an incorrect starting value for x, y, and heading.
         */
        //odo.recalibrateIMU();
        odo.resetPosAndIMU();

        telemetry.addData("Status", "Initialized");
        telemetry.addData("X offset", odo.getXOffset(DistanceUnit.MM));
        telemetry.addData("Y offset", odo.getYOffset(DistanceUnit.MM));
        telemetry.addData("Device Version Number:", odo.getDeviceVersion());
        telemetry.addData("Heading Scalar", odo.getYawScalar());
        telemetry.update();

        // Wait for the game to start (driver presses START)
        waitForStart();

        runtime.reset();

        colorSensor2.enableLed(true);


        // run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {

            double drive = gamepad1.left_stick_y;
            double strafe = -gamepad1.left_stick_x;
            double turn = gamepad1.left_trigger - gamepad1.right_trigger;

            boolean currentResetState = gamepad1.y;
            if (currentResetState && !lastResetState) {
                headingOffset = getCurrentHeading();
            }
            lastResetState = currentResetState;

            drive = applyInputCurve(drive);
            strafe = applyInputCurve(strafe);
            turn = applyInputCurve(turn);

            FCDrive(drive, strafe, turn);

            /*x = -gamepad1.left_stick_x;
            y = gamepad1.left_stick_y;
            r = gamepad1.right_trigger - gamepad1.left_trigger;

            double theta = Math.atan2(x, y);
            double power = Math.hypot(y, x);

            double sin = Math.sin(theta - Math.PI/4);
            double cos = Math.cos(theta - Math.PI/4);
            double max = Math.max(Math.abs(sin), Math.abs(cos));

            double leftFront = power * cos/max + r;
            double rightFront = power * sin/max + r;
            double leftBack = power * sin/max - r;
            double rightBack = power * cos/max - r;

            if((power + Math.abs(r)) > 1) {
                leftFront /= power + r;
                rightFront /= power + r;
                leftBack /= power + r;
                rightBack /= power + r;
            }

            move(leftFront, rightFront, leftBack, rightBack);*/

            int red = colorSensor2.red();
            int green = colorSensor2.green();
            int blue = colorSensor2.blue();


            /*switch (color) {
                case RED:
                    break;
                case BLUE:
                    PDF.setPower(1);
                    break;
                case GREEN:
                    PDF.setPower(-1);
                    break;
            }*/
            /*if(color == TestBenchColor.DetectedColor.GREEN){
                PDF.setPosition(0.6);
            }
            if(color == TestBenchColor.DetectedColor.BLUE){
                PDF.setPosition(0.3);
            }
            if(color == TestBenchColor.DetectedColor.RED && color == TestBenchColor.DetectedColor.UNKNOWN){
                double cool = PDF.getPosition();
                PDF.setPosition(cool);
            }*/


            //SM.setMode(DcMotor.RunMode.RESET_ENCODERS);


            /*
            Request an update from the Pinpoint odometry computer. This checks almost all outputs
            from the device in a single I2C read.
             */
            odo.update();

            if(gamepad1.right_bumper){
                SM.setPower(0);
                sp = !sp;
            }

            if (gamepad1.left_bumper){
                if (sp) {
                    SM.setPower(0.5);
                }
                if(!sp){
                    SM.setPower(0.67);
                    //CM.setPower(1);
                }
                sp = !sp;
                sleep(400);
            }
            /*
            if (gamepad1.cross){
                if (sn) {
                    PDF.setPosition(0.17);
                }
                if (!sn){
                    PDF.setPosition(1);
                }
                sn = !sn;
                sleep(300);
            }*/

            if (gamepad1.a){
                if (sn) {
                    CM.setPower(0);
                }
                if (!sn){
                    CM.setPower(1);
                }
                sn = !sn;
                sleep(300);
            }

            if(gamepad1.dpad_down){
                SM.setPower(-1);
            }
            if(gamepad1.dpad_up){
                SM.setPower(1);
            }


            /*
            Optionally, you can update only the heading of the device. This takes less time to read, but will not
            pull any other data. Only the heading (which you can pull with getHeading() or in getPosition().
             */
            //odo.update(GoBildaPinpointDriver.ReadData.ONLY_UPDATE_HEADING);


            /*if (gamepad1.a){
                odo.resetPosAndIMU(); //resets the position to 0 and recalibrates the IMU
            }

            if (gamepad1.b) {
                odo.recalibrateIMU(); //recalibrates the IMU without resetting position
            } */


            /*
            This code prints the loop frequency of the REV Control Hub. This frequency is effected
            by I²C reads/writes. So it's good to keep an eye on. This code calculates the amount
            of time each cycle takes and finds the frequency (number of updates per second) from
            that cycle time.
             */
            double newTime = getRuntime();
            double loopTime = newTime-oldTime;
            double frequency = 1/loopTime;
            oldTime = newTime;


            /*
            gets the current Position (x & y in mm, and heading in degrees) of the robot, and prints it.
             */
            Pose2D pos = odo.getPosition();
            String data = String.format(Locale.US, "{X: %.3f, Y: %.3f, H: %.3f}", pos.getX(DistanceUnit.MM), pos.getY(DistanceUnit.MM), pos.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Position", data);

            /*
            gets the current Velocity (x & y in mm/sec and heading in degrees/sec) and prints it.
             */
            String velocity = String.format(Locale.US,"{XVel: %.3f, YVel: %.3f, HVel: %.3f}", odo.getVelX(DistanceUnit.MM), odo.getVelY(DistanceUnit.MM), odo.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
            telemetry.addData("Velocity", velocity);


            /*
            Gets the Pinpoint device status. Pinpoint can reflect a few states. But we'll primarily see
            READY: the device is working as normal
            CALIBRATING: the device is calibrating and outputs are put on hold
            NOT_READY: the device is resetting from scratch. This should only happen after a power-cycle
            FAULT_NO_PODS_DETECTED - the device does not detect any pods plugged in
            FAULT_X_POD_NOT_DETECTED - The device does not detect an X pod plugged in
            FAULT_Y_POD_NOT_DETECTED - The device does not detect a Y pod plugged in
            FAULT_BAD_READ - The firmware detected a bad I²C read, if a bad read is detected, the device status is updated and the previous position is reported
            */

            telemetry.addData("red: ", red);
            telemetry.addData("green: ", green);
            telemetry.addData("blue: ", blue);

            telemetry.addData("Status", odo.getDeviceStatus());

            telemetry.addData("Pinpoint Frequency", odo.getFrequency()); //prints/gets the current refresh rate of the Pinpoint

            telemetry.addData("X eNCODER:", odo.getEncoderX());
            telemetry.addData("Y eNCODER", odo.getEncoderY());

            telemetry.addData("REV Hub Frequency: ", frequency); //prints the control system refresh rat

            telemetry.addData("runtime: ", (int)runtime.seconds());

            telemetry.update();

        }
    }

    private void FCDrive(double drive, double strafe, double turn) {
        double robotHeading = getCurrentHeading() - headingOffset;

        double rotatedX = strafe * Math.cos(-robotHeading) - drive * Math.sin(-robotHeading);
        double rotatedY = strafe * Math.sin(-robotHeading) + drive * Math.cos(-robotHeading);

        MotorPowers(rotatedY, rotatedX, turn);
    }

    private void MotorPowers(double drive, double strafe, double turn) {
        // Правильная формула для Mecanum колес
        double leftFront = drive + strafe + turn;
        double rightFront = drive - strafe - turn;
        double leftBack = drive - strafe + turn;
        double rightBack = drive + strafe - turn;

        // ИЛИ альтернативная формула (зависит от расположения колес):
        // double leftFront = drive + strafe + turn;
        // double rightFront = drive - strafe - turn;
        // double leftBack = drive - strafe + turn;
        // double rightBack = drive + strafe - turn;

        double maxPower = Math.max(
                Math.max(Math.abs(leftFront), Math.abs(rightFront)),
                Math.max(Math.abs(leftBack), Math.abs(rightBack))
        );

        if (maxPower > 1.0) {
            leftFront /= maxPower;
            rightFront /= maxPower;
            leftBack /= maxPower;
            rightBack /= maxPower;
        }

        LF.setPower(leftFront);
        RF.setPower(rightFront);
        LB.setPower(leftBack);
        RB.setPower(rightBack);
    }

    private double getCurrentHeading() {
        Pose2D pos = odo.getPosition();
        return pos.getHeading(AngleUnit.RADIANS);
    }

    private double applyInputCurve(double input) {
        double deadzone = 0.1;

        if (Math.abs(input) < deadzone) {
            return 0;
        }

        return Math.copySign(input * input, input);
    }
    private double rpsToRPM(double rps) {
        return rps * 60;
    }
    public void move(double lf, double rf, double lb, double rb) {
        LF.setPower(lf);
        RF.setPower(rf);
        LB.setPower(lb);
        RB.setPower(rb);
    }
}