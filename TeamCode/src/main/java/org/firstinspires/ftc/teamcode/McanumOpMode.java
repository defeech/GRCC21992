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

@TeleOp(name="MecanumOpMode", group="Linear OpMode")
//@Disabled

public class McanumOpMode extends LinearOpMode {
    
    GoBildaPinpointDriver odo;

    private DcMotor RF = null;
    private DcMotor RB = null;
    private DcMotor LF = null;
    private DcMotor LB = null;
    //private DcMotorEx Shooter = null;
    //private DcMotorEx Intake = null;

    private Servo AimServo = null;

    double oldTime = 0;
    private ElapsedTime runtime = new ElapsedTime();

    DistanceUnit distanceUnit = DistanceUnit.CM;
    AngleUnit angleUnit = AngleUnit.DEGREES;
    Pose2D pos = new Pose2D(distanceUnit, 0, 0, angleUnit, 0);
    
    private static final double StickDeadzone = 0.03;
    private static final double AntiAttackP = 0.05;
    private static final double AntiAttackTurnP = 0.02;
    private static final double MaxCorrection = 0.5;
    private static final double MaxTurnCorrection = 0.3;
    private static final double HeadingDeadzone = 2.0;
    private static final double LowPriority = 5.0;
    private Pose2D antiAttackTarget = null;

    // Turret aiming settings
    private static final double TURRET_GEAR_RATIO = 1.0;   // servo rotations per one turret rotation
    private static final double TURRET_DIRECTION = 1.0;    // -1.0 if servo rotates opposite to turret
    private static final double SERVO_CENTER = 0.5;        // servo position when turret faces forward
    private static final double TARGET_EPSILON_CM = 1.0;   // ignore aiming if closer than this
    
    private double lastDx = 0;
    private double lastDy = 0;
    private double lastDHeading = 0;
    private double lastCDrive = 0;
    private double lastCStrafe = 0;
    private double lastCTurn = 0;

    private double xTargetCM = 200;
    private double yTargetCM = 200;

    private boolean isShooting = true;
    private boolean isTaking = true;
    private boolean isTakingR = true;

    @Override
    public void runOpMode() {
        odo = hardwareMap.get(GoBildaPinpointDriver.class,"odo");

        RF = hardwareMap.get(DcMotor.class, "rf");
        RB = hardwareMap.get(DcMotor.class, "rb");
        LF = hardwareMap.get(DcMotor.class, "lf");
        LB = hardwareMap.get(DcMotor.class, "lb");
        //Shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        //Intake = hardwareMap.get(DcMotorEx.class, "intake");

        AimServo = hardwareMap.get(Servo.class, "aimservo");

        RF.setDirection(DcMotorSimple.Direction.REVERSE);
        LF.setDirection(DcMotorSimple.Direction.REVERSE);

        //Shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        //Intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        //Shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        //Intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        RF.setZeroPowerBehavior(BRAKE);
        RB.setZeroPowerBehavior(BRAKE);
        LF.setZeroPowerBehavior(BRAKE);
        LB.setZeroPowerBehavior(BRAKE);
        //Shooter.setZeroPowerBehavior(BRAKE);

        odo.setOffsets(-84.0, -168.0, DistanceUnit.CM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        odo.resetPosAndIMU();

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {
            odo.update();
            pos = odo.getPosition();

            Moving();

            Usable();

            updateTelemetry();

            ShooterAim(xTargetCM, yTargetCM);
        }
    }

    private void Moving() {
        double drive = gamepad1.left_stick_x;
        double strafe = -gamepad1.left_stick_y;
        double turn = gamepad1.left_trigger - gamepad1.right_trigger;

        boolean mInput = Math.abs(drive) > StickDeadzone
                || Math.abs(strafe) > StickDeadzone
                || Math.abs(turn) > StickDeadzone;

        if (mInput) {
            antiAttackTarget = new Pose2D(distanceUnit, pos.getX(distanceUnit), pos.getY(distanceUnit), angleUnit, pos.getHeading(angleUnit));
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

        double drive = clamp(cDrive * AntiAttackP, -MaxCorrection, MaxCorrection);
        double strafe = clamp(cStrafe * AntiAttackP, -MaxCorrection, MaxCorrection);
        
        double turn;
        
        if (Math.abs(dHeading) < HeadingDeadzone) {
            turn = 0;
        } 
        else {
            turn = clamp(dHeading * AntiAttackTurnP, -MaxTurnCorrection, MaxTurnCorrection);
        }
        
        if (Math.abs(dHeading) > LowPriority) {
            drive = 0;
            strafe = 0;
        }

        lastDx = dx;
        lastDy = dy;
        lastDHeading = dHeading;
        lastCDrive = cDrive;
        lastCStrafe = cStrafe;
        lastCTurn = turn;

        return new double[]{drive, strafe, turn};
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max,value));
    }

    private void ShooterAim(double xTarget, double yTarget) {
        double x = pos.getX(distanceUnit);
        double y = pos.getY(distanceUnit);
        double robotHeading = pos.getHeading(angleUnit);

        double dx = xTarget - x;
        double dy = yTarget - y;
        double dist = Math.hypot(dx, dy);

        if (dist < TARGET_EPSILON_CM) {
            return;
        }

        // Angle to target in field frame (0 = +X axis, CCW positive)
        double targetFieldAngle = Math.toDegrees(Math.atan2(dy, dx));

        // Angle to target relative to robot forward direction
        double relativeAngle = targetFieldAngle - robotHeading;

        // Normalize to [-180, 180]
        while (relativeAngle > 180) relativeAngle -= 360;
        while (relativeAngle < -180) relativeAngle += 360;

        // Convert turret angle to servo angle through the gear train
        double servoAngle = relativeAngle * TURRET_GEAR_RATIO * TURRET_DIRECTION;

        // Map servo angle to position; 180 deg servo -> position range 0..1
        double servoPos = SERVO_CENTER + servoAngle / 180.0;

        AimServo.setPosition(clamp(servoPos, 0.0, 1.0));
    }

    private void MotorsPower(double drive, double strafe, double turn) {
        double leftFrontPower = drive + strafe - turn;
        double rightFrontPower = drive - strafe - turn;
        double leftBackPower = drive - strafe + turn;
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

        if(gamepad1.a) {
            if (!isShooting) {
                //Shooter.setPower(1);
                //Shooter.setVelocity(MotorVelocity(10000, Shooter.getMotorType().getTicksPerRev()));
            }
            else{
                //Shooter.setPower(0);
                //Shooter.setVelocity(0);
            }
            isShooting = !isShooting;
            sleep(100);
        }

        if(gamepad1.b){
            if (!isTaking) {
                //Intake.setVelocity(MotorVelocity(3000, Shooter.getMotorType().getTicksPerRev()));
            }
            else{
                //Intake.setVelocity(0);
            }
            isTaking = !isTaking;
            sleep(100);
        }

        if(gamepad1.x){
            if (!isTakingR) {
                //Intake.setVelocity(MotorVelocity(-3000, Shooter.getMotorType().getTicksPerRev()));
            }
            else{
                //Intake.setVelocity(0);
            }
            isTakingR = !isTakingR;
            sleep(100);
        }
    }

    private double MotorVelocity(double rpm, double mTicks){
        return rpm * mTicks / 60;
    }

    private void updateTelemetry() {
        double newTime = getRuntime();
        double loopTime = newTime - oldTime;
        double frequency = 1 / loopTime;
        oldTime = newTime;

        telemetry.addLine("Позиция: ");
        telemetry.addData("X Position", "%.1f mm", pos.getX(distanceUnit));
        telemetry.addData("Y Position", "%.1f mm", pos.getY(distanceUnit));
        telemetry.addData("Robot Heading", "%.1f°", pos.getHeading(angleUnit));

        telemetry.addLine("Моторы: ");
        telemetry.addData("LF Power", "%.2f", LF.getPower());
        telemetry.addData("RF Power", "%.2f", RF.getPower());
        telemetry.addData("LB Power", "%.2f", LB.getPower());
        telemetry.addData("RB Power", "%.2f", RB.getPower());

        telemetry.addLine("Коррекция: ");
        telemetry.addData("dx", "%.1f", lastDx);
        telemetry.addData("dy", "%.1f", lastDy);
        telemetry.addData("dHeading", "%.1f", lastDHeading);
        telemetry.addData("cDrive", "%.2f", lastCDrive);
        telemetry.addData("cStrafe", "%.2f", lastCStrafe);
        telemetry.addData("cTurn", "%.2f", lastCTurn);

        telemetry.addLine("Статусы: ");
        telemetry.addData("Odometry Status", odo.getDeviceStatus());
        telemetry.addData("Pinpoint Frequency", "%.1f Hz", odo.getFrequency());
        telemetry.addData("Control Hub Frequency", "%.1f Hz", frequency);
        telemetry.addData("Runtime", "%.1f sec", runtime.seconds());

        telemetry.update();
    }
}