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
    double ticks = 2786.2;

    GoBildaPinpointDriver odo;
    private DcMotor RF = null;
    private DcMotor RB = null;
    private DcMotor LF = null;
    private DcMotor LB = null;
    private DcMotorEx Shooter = null;

    double oldTime = 0;

    private ElapsedTime runtime = new ElapsedTime();

    DistanceUnit distanceUnit = DistanceUnit.CM;
    AngleUnit angleUnit = AngleUnit.DEGREES;
    Pose2D pos = new Pose2D(distanceUnit, 0, 0, angleUnit, 0);

    @Override
    public void runOpMode() {
        odo = hardwareMap.get(GoBildaPinpointDriver.class,"odo");

        RF = hardwareMap.get(DcMotor.class, "rf");
        RB = hardwareMap.get(DcMotor.class, "rb");
        LF = hardwareMap.get(DcMotor.class, "lf");
        LB = hardwareMap.get(DcMotor.class, "lb");
        Shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        RF.setDirection(DcMotorSimple.Direction.REVERSE);
        LF.setDirection(DcMotorSimple.Direction.REVERSE);

        RF.setZeroPowerBehavior(BRAKE);
        RB.setZeroPowerBehavior(BRAKE);
        LF.setZeroPowerBehavior(BRAKE);
        LB.setZeroPowerBehavior(BRAKE);
        Shooter.setZeroPowerBehavior(BRAKE);

        odo.setOffsets(-84.0, -168.0, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        odo.resetPosAndIMU();

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {
            odo.update();

            Moving();

            //Shooting();

            updateTelemetry();
        }
    }

    private void Moving() {
        double drive = -gamepad1.left_stick_x;
        double strafe = -gamepad1.left_stick_y;
        double turn = gamepad1.left_trigger - gamepad1.right_trigger;

        MotorsPower(drive, strafe, turn);
    }

    private void MotorsPower(double drive, double strafe, double turn) {
        double leftFrontPower = drive + strafe - turn;
        double rightFrontPower = drive - strafe - turn;
        double leftBackPower = drive - strafe - turn;
        double rightBackPower = drive + strafe - turn;

        double truePosX = pos.getX(distanceUnit);
        double truePosY = pos.getY(distanceUnit);
        boolean flag = true;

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

        /*if(leftFrontPower == 0 && leftBackPower == 0 && rightFrontPower == 0 && rightBackPower == 0){
            flag = true;
        }
        else{flag = false;}

        if(flag == true){
            odo.update();

            while(truePosX > pos.getX(distanceUnit) + 2 || truePosX < pos.getX(distanceUnit) - 2){
                if(pos.getX(distanceUnit) - truePosX > 0){
                    leftFrontPower = -1;
                    rightFrontPower = -1;
                    leftBackPower = -1;
                    rightBackPower = -1;
                }
                else{
                    leftFrontPower = 1;
                    rightFrontPower = 1;
                    leftBackPower = 1;
                    rightBackPower = 1;
                }
            }
        }*/

        LF.setPower(leftFrontPower);
        RF.setPower(rightFrontPower);
        LB.setPower(leftBackPower);
        RB.setPower(rightBackPower);
    }

    /*private void Shooting() {
        if(gamepad1.a){
            Shooter.setVelocity(3500);
        }
        Shooter.setVelocity(0);
    }*/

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

        telemetry.addLine("Статусы: ");
        telemetry.addData("Odometry Status", odo.getDeviceStatus());
        telemetry.addData("Pinpoint Frequency", "%.1f Hz", odo.getFrequency());
        telemetry.addData("Control Hub Frequency", "%.1f Hz", frequency);
        telemetry.addData("Runtime", "%.1f sec", runtime.seconds());

        telemetry.update();
    }
}