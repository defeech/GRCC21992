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

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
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

@TeleOp(name="MecanumOpMode", group="Linear OpMode")
//@Disabled

public class McanumOpMode extends LinearOpMode {
    
    GoBildaPinpointDriver odo;

    private DcMotor RF = null;
    private DcMotor RB = null;
    private DcMotor LF = null;
    private DcMotor LB = null;
    private DcMotorEx Shooter = null;
    private DcMotorEx Intake = null;

    private static final double AIM_SERVO_TRAVEL_DEGREES = 270.0;
    // At Pinpoint heading 0, the robot faces field +Y (90 degrees from +X).
    private static final double AIM_HEADING_OFFSET_DEGREES = 90.0;
    private static final double TURRET_PIVOT_BEHIND_CENTER_CM = 6.5;
    private Servo AimServo = null;
    float a = 0;

    double oldTime = 0;
    private ElapsedTime runtime = new ElapsedTime();

    DistanceUnit distanceUnit = DistanceUnit.CM;
    AngleUnit angleUnit = AngleUnit.DEGREES;
    Pose2D pos = new Pose2D(distanceUnit, 0, 0, angleUnit, 0);
    private Pose2D antiAttackTarget = null;

    private double xTargetCM = 0;
    private double yTargetCM = 0;
    private Pose2D startPos = new Pose2D(distanceUnit, 0, 0, angleUnit, 0);

    private boolean isShooting = true;
    private boolean isTaking = true;
    private boolean isTakingR = true;

    //max = 2520 ticks/sec
    // max rpm = 5400

    //PIDF for shooter
    double P = 12;
    double I = 0;
    double D = 0;
    double F = 13;

    double TTicksPerSecond = (2520 / 60) * 28;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        odo = hardwareMap.get(GoBildaPinpointDriver.class,"odo");

        RF = hardwareMap.get(DcMotor.class, "rf");
        RB = hardwareMap.get(DcMotor.class, "rb");
        LF = hardwareMap.get(DcMotor.class, "lf");
        LB = hardwareMap.get(DcMotor.class, "lb");
        Shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        Intake = hardwareMap.get(DcMotorEx.class, "intake");

        AimServo = hardwareMap.get(Servo.class, "aimservo");

        RF.setDirection(DcMotorSimple.Direction.REVERSE);
        LF.setDirection(DcMotorSimple.Direction.REVERSE);

        Shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        Shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        RF.setZeroPowerBehavior(BRAKE);
        RB.setZeroPowerBehavior(BRAKE);
        LF.setZeroPowerBehavior(BRAKE);
        LB.setZeroPowerBehavior(BRAKE);
        Shooter.setZeroPowerBehavior(BRAKE);

        Shooter.setVelocityPIDFCoefficients(P, I, D, F);

        // Observed Pinpoint frame at zero heading: +X is chassis right, +Y is chassis forward.
        // X pod (yellow) is 20 cm toward -Y; Y pod (red) is 7 cm toward -X.
        odo.setOffsets(-20.0, -7.0, DistanceUnit.CM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        odo.resetPosAndIMU();
        odo.setPosition(startPos);

        AimServo.setDirection(Servo.Direction.REVERSE);

        boolean offsetsRead = false;
        float appliedXOffsetCm = 0;
        float appliedYOffsetCm = 0;
        while (opModeInInit()) {
            odo.update();
            pos = odo.getPosition();
            addPoseTelemetry();
            telemetry.addData("Odometry Status", odo.getDeviceStatus());
            if (!offsetsRead && odo.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
                appliedXOffsetCm = odo.getXOffset(DistanceUnit.CM);
                appliedYOffsetCm = odo.getYOffset(DistanceUnit.CM);
                offsetsRead = true;
            }
            if (offsetsRead) {
                telemetry.addData("Pinpoint X offset readback (cm)", appliedXOffsetCm);
                telemetry.addData("Pinpoint Y offset readback (cm)", appliedYOffsetCm);
            }
            telemetry.addData("Pinpoint X encoder (ticks)", odo.getEncoderX());
            telemetry.addData("Pinpoint Y encoder (ticks)", odo.getEncoderY());
            telemetry.addData("Aim Status", "Waiting for START");
            telemetry.update();
            sleep(50);
        }

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {
            odo.update();
            pos = odo.getPosition();

            Moving();

            Usable();

            ShooterAim(xTargetCM, yTargetCM);

            updateTelemetry();
        }
    }

    private void Moving() {
        double drive = -gamepad1.left_stick_x;
        double strafe = gamepad1.left_stick_y;
        double turn = gamepad1.left_trigger - gamepad1.right_trigger;

        boolean mInput = true;/*Math.abs(drive) > 0.03
                || Math.abs(strafe) > 0.03
                || Math.abs(turn) > 0.03;*/

        if (mInput) {
            //antiAttackTarget = new Pose2D(distanceUnit, pos.getX(distanceUnit), pos.getY(distanceUnit), angleUnit, pos.getHeading(angleUnit));
            MotorsPower(drive, strafe, turn);
        }
        else {
            if (antiAttackTarget == null) {
                antiAttackTarget = new Pose2D(distanceUnit, pos.getX(distanceUnit), pos.getY(distanceUnit), angleUnit, pos.getHeading(angleUnit));
            }
            double[] correction = Correction(antiAttackTarget);
            MotorsPower(correction[0], correction[1], correction[2]);
        }
    }

    private double[] Correction(Pose2D antiAttackTarget) {
        double dx = antiAttackTarget.getX(distanceUnit) - pos.getX(distanceUnit);
        double dy = antiAttackTarget.getY(distanceUnit) - pos.getY(distanceUnit);
        double dHeading = antiAttackTarget.getHeading(angleUnit) - pos.getHeading(angleUnit);

        while (dHeading > 180){dHeading -= 360;}
        while (dHeading < -180){dHeading += 360;}

        double headingRad = Math.toRadians(pos.getHeading(angleUnit));

        double cDrive = dx * Math.sin(headingRad) - dy * Math.cos(headingRad);
        double cStrafe = -dx * Math.cos(headingRad) - dy * Math.sin(headingRad);

        double drive = limit(cDrive * 0.05, -0.5, 0.5);
        double strafe = limit(cStrafe * 0.05, -0.5, 0.5);
        
        double turn;
        
        if (Math.abs(dHeading) < 2) {
            turn = 0;
        } 
        else {
            turn = limit(dHeading * 0.02, -0.3, 0.3);
        }
        
        if (Math.abs(dHeading) > 5) {
            drive = 0;
            strafe = 0;
        }

        return new double[]{drive, strafe, turn};
    }

    private double limit(double value, double min, double max) {
        return Math.max(min, Math.min(max,value));
    }

    private void ShooterAim(double xTarget, double yTarget) {
        double x = pos.getX(distanceUnit);
        double y = pos.getY(distanceUnit);
        double robotHeading = pos.getHeading(angleUnit);

        // Старый расчёт от центра шасси:
        // double dx = xTarget - x;
        // double dy = yTarget - y;

        // Ось турели находится позади центра шасси.
        double forwardRad = Math.toRadians(robotHeading + AIM_HEADING_OFFSET_DEGREES);
        double turretX = x - TURRET_PIVOT_BEHIND_CENTER_CM * Math.cos(forwardRad);
        double turretY = y - TURRET_PIVOT_BEHIND_CENTER_CM * Math.sin(forwardRad);
        double dx = xTarget - turretX;
        double dy = yTarget - turretY;
        double dist = Math.hypot(dx, dy);

        telemetry.addData("Aim dx (cm)", dx);
        telemetry.addData("Aim dy (cm)", dy);
        telemetry.addData("Aim distance (cm)", dist);

        // if (dist < 10) { // Раньше dist измерялось от центра шасси.
        if (Math.hypot(xTarget - x, yTarget - y) < 10 || dist < 10) {
            telemetry.addData("Aim Status", "Within 10 cm: no new servo command");
            return;
        }

        double targetFieldAngle = Math.toDegrees(Math.atan2(dy, dx));

        double sAngle = targetFieldAngle - (robotHeading + AIM_HEADING_OFFSET_DEGREES);

        while (sAngle > 180) {sAngle -= 360;}
        while (sAngle < -180) {sAngle += 360;}

        double servoAngle = sAngle * (65.f / 68.f);

        // Bench test: increasing the servo command turns the turret left (+sAngle).
        double servoPos = 0.5 + servoAngle / AIM_SERVO_TRAVEL_DEGREES;
        double servoCommand = limit(servoPos, 0.0, 1.0);

        AimServo.setPosition(servoCommand);

        telemetry.addData("Aim Status", servoPos == servoCommand ? "Tracking" : "Servo command limited");
        telemetry.addData("Target field angle (deg)", targetFieldAngle);
        telemetry.addData("sAngle (deg)", sAngle);
        telemetry.addData("Requested servo angle (deg)", servoAngle);
        telemetry.addData("Servo position before limit", servoPos);
        telemetry.addData("Servo command (0-1)", servoCommand);
    }

    private void MotorsPower(double drive, double strafe, double turn) {
        double leftFrontPower = -drive + strafe - turn;
        double rightFrontPower = drive - strafe - turn;
        double leftBackPower = -drive - strafe + turn;
        double rightBackPower = drive + strafe + turn;

        double maxPower = Math.max(
                Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower)),
                Math.max(Math.abs(leftBackPower), Math.abs(rightBackPower))
        );

        if (maxPower > 1.0) {
            leftFrontPower /= maxPower;
            rightFrontPower /= maxPower;
            leftBackPower /= maxPower;
            rightBackPower /= maxPower;
        }

        LF.setPower(leftFrontPower);
        RF.setPower(rightFrontPower);
        LB.setPower(leftBackPower);
        RB.setPower(rightBackPower);
    }

    private void Usable() {

        if(gamepad2.right_bumper) {
            Shooter.setPower(0.92);
            //Shooter.setVelocity(MotorVelocity(10, Shooter.getMotorType().getTicksPerRev()));
        }
        else if(gamepad2.left_bumper){
            Shooter.setPower(0);
        }

        if(gamepad2.triangle){
            Intake.setPower(1);
        }
        else if(gamepad2.square){
            Intake.setPower(0);
        }

        if(gamepad2.circle){
            if (!isTakingR) {
                sleep(100);
                Intake.setPower(-1);
            }
            else{
                Intake.setPower(0);
            }
            isTakingR = !isTakingR;
        }

        if(gamepad2.dpad_left){
            a-= 0.01;
            if(a < 0){
                a+= 0.01;
            }
        }
        else if(gamepad2.dpad_right){
            a+= 0.01;
            if(a > 1) {
                a-= 0.01;
            }
        }
        //AimServo.setPosition(a);
    }

    private double MotorVelocity(double rpm, double mTicks){
        return rpm * mTicks / 60;
    }

    private void addPoseTelemetry() {
        telemetry.addData("X Position (cm)", pos.getX(distanceUnit));
        telemetry.addData("Y Position (cm)", pos.getY(distanceUnit));
        telemetry.addData("Robot Heading (deg)", pos.getHeading(angleUnit));
    }

    private void updateTelemetry() {
        double newTime = getRuntime();
        double loopTime = newTime - oldTime;
        double frequency = 1 / loopTime;
        oldTime = newTime;

        telemetry.addLine("Позиция: ");
        addPoseTelemetry();

        telemetry.addLine("Моторы: ");
        telemetry.addData("LF Power", "%.2f", LF.getPower());
        telemetry.addData("RF Power", "%.2f", RF.getPower());
        telemetry.addData("LB Power", "%.2f", LB.getPower());
        telemetry.addData("RB Power", "%.2f", RB.getPower());
        telemetry.addData("a: ", a);
        telemetry.addData("Ticks GoBilda: ", Shooter.getMotorType().getAchieveableMaxTicksPerSecond());
        telemetry.addData("Shooter Velosity: ", Shooter.getVelocity());

        telemetry.addLine("Статусы: ");
        telemetry.addData("Odometry Status", odo.getDeviceStatus());
        telemetry.addData("Pinpoint Frequency", "%.1f Hz", odo.getFrequency());
        telemetry.addData("Control Hub Frequency", "%.1f Hz", frequency);
        telemetry.addData("Runtime", "%.1f sec", runtime.seconds());

        telemetry.update();
    }
}
