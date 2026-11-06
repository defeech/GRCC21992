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

package org.firstinspires.ftc.teamcode.OldCodeDecode;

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
import org.firstinspires.ftc.teamcode.GoBildaPinpointDriver;

@TeleOp(name="OdometryDrive2PS", group="Linear OpMode")
//@Disabled

public class odometryDrive2PS extends LinearOpMode {

    //kkk niga = new kkk();
    private ColorSensor colorSensor2;

    NormalizedColorSensor colorSensor;
    double ticks = 2786.2;
    double newTarget;

    GoBildaPinpointDriver odo;
    private DcMotor RF = null;
    private DcMotor RB = null;
    private DcMotor LF = null;
    private DcMotor LB = null;
    private DcMotorEx SM = null;

    private DcMotorEx PP = null;

    private DcMotor CM = null;
    private Servo PDF = null;

    private Servo ser = null;

    double oldTime = 0;
    private boolean sp = false;
    private boolean sb = false;
    private boolean sn = false;

    private ElapsedTime runtime = new ElapsedTime();
    private ElapsedTime specificTimer = new ElapsedTime();

    // для кор
    private double lastX = 0;
    private double lastY = 0;
    private double lastHeading = 0;

    // PID кэфы для кор
    private static final double CORRECTION_STRENGTH = 0.3; // сила кор (0.1-0.5)
    private static final double MIN_CORRECTION = 0.02; // мин кор
    private static final double STRAFE_CORRECTION_FACTOR = 1.2; // доп. кор для баку

    // переменные для отслеживания цели движения
    private double targetX = 0;
    private double targetY = 0;
    private boolean isCorrecting = false;

    @Override
    public void runOpMode() {
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "odo");

        RF = hardwareMap.get(DcMotor.class, "rf");
        RB = hardwareMap.get(DcMotor.class, "rb");
        LF = hardwareMap.get(DcMotor.class, "lf");
        LB = hardwareMap.get(DcMotor.class, "lb");
        SM = hardwareMap.get(DcMotorEx.class, "sm");
        CM = hardwareMap.get(DcMotor.class, "cm");

        colorSensor2 = hardwareMap.get(ColorSensor.class, "colorSensor2");

        RF.setDirection(DcMotorSimple.Direction.REVERSE);
        LF.setDirection(DcMotorSimple.Direction.REVERSE);
        SM.setDirection(DcMotorSimple.Direction.REVERSE);

        RF.setZeroPowerBehavior(BRAKE);
        RB.setZeroPowerBehavior(BRAKE);
        LF.setZeroPowerBehavior(BRAKE);
        LB.setZeroPowerBehavior(BRAKE);
        SM.setZeroPowerBehavior(BRAKE);

        SM.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        odo.setOffsets(-84.0, -168.0, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        odo.resetPosAndIMU();

        waitForStart();
        runtime.reset();
        colorSensor2.enableLed(true);

        Pose2D initialPos = odo.getPosition();
        lastX = initialPos.getX(DistanceUnit.MM);
        lastY = initialPos.getY(DistanceUnit.MM);
        lastHeading = initialPos.getHeading(AngleUnit.RADIANS);
        targetX = lastX;
        targetY = lastY;


        while (opModeIsActive()) {
            odo.update();

            DrivePlusCor();

            postrel();

            updateTelemetry();
        }
    }


    private void DrivePlusCor() {
        Pose2D currentPos = odo.getPosition();
        double currentX = currentPos.getX(DistanceUnit.MM);
        double currentY = currentPos.getY(DistanceUnit.MM);
        double currentHeading = currentPos.getHeading(AngleUnit.RADIANS);

        double strafe = gamepad1.left_stick_y;
        double drive = -gamepad1.left_stick_x;
        double turn = gamepad1.left_trigger - gamepad1.right_trigger;

        drive = applyInputCurve(drive);
        strafe = applyInputCurve(strafe);
        turn = applyInputCurve(turn);

        // определение, движется ли робот
        boolean isMoving = Math.abs(drive) > 0.1 || Math.abs(strafe) > 0.1;

        // если робот движется, обновляем целевую позицию
        if (isMoving) {
            // Обновляем целевую позицию на основе текущего движения
            // запоминаем текущую позицию как цель
            targetX = currentX;
            targetY = currentY;
            isCorrecting = true;
        } else {
            // если робот остановился, сбрасываем коррекцию
            isCorrecting = false;
        }

        // если коррекция включена и робот движется, добавление корректирующие сигналы
        double correctionX = 0;
        double correctionY = 0;

        if (isCorrecting && isMoving) {
            // рассчет ошибок по осям
            double errorX = targetX - currentX;
            double errorY = targetY - currentY;

            // коррекция только если ошибка значительна
            if (Math.abs(errorX) > 1.0) { // 1 мм порог
                correctionX = errorX * CORRECTION_STRENGTH * 0.001; // конверт. мм в метры
                // Ограничение коррекции
                correctionX = Math.max(-0.2, Math.min(0.2, correctionX));
                if (Math.abs(correctionX) < MIN_CORRECTION) {
                    correctionX = Math.copySign(MIN_CORRECTION, correctionX);
                }
            }

            if (Math.abs(errorY) > 1.0) { // 1 мм порог
                correctionY = errorY * CORRECTION_STRENGTH * 0.001;
                // Для движения в бок нужна более сильная коррекция
                if (Math.abs(strafe) > 0.1) {
                    correctionY *= STRAFE_CORRECTION_FACTOR;
                }
                correctionY = Math.max(-0.2, Math.min(0.2, correctionY));
                if (Math.abs(correctionY) < MIN_CORRECTION) {
                    correctionY = Math.copySign(MIN_CORRECTION, correctionY);
                }
            }

            telemetry.addData("Correction X", "%.4f", correctionX);
            telemetry.addData("Correction Y", "%.4f", correctionY);
            telemetry.addData("Error X", "%.1f mm", errorX);
            telemetry.addData("Error Y", "%.1f mm", errorY);
        }

        lastX = currentX;
        lastY = currentY;
        lastHeading = currentHeading;

        MotorsPowerPlusCor(drive, strafe, turn, correctionX, correctionY);
    }

    private void MotorsPowerPlusCor(double drive, double strafe, double turn, double correctionX, double correctionY) {
        double leftFrontPower = drive + strafe - turn;
        double rightFrontPower = drive - strafe - turn;
        double leftBackPower = drive - strafe - turn;
        double rightBackPower = drive + strafe - turn;


        // для коррекции смещения по x
        double correctedStrafe = strafe + correctionX;

        // для коррекции смещения по y
        double correctedDrive = drive + correctionY;

        // мощности с коррекцией
        leftFrontPower = correctedDrive + correctedStrafe - turn;
        rightFrontPower = correctedDrive - correctedStrafe - turn;
        leftBackPower = correctedDrive - correctedStrafe + turn;
        rightBackPower = correctedDrive + correctedStrafe + turn;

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

    private double applyInputCurve(double input) {
        double deadzone = 0.1;

        if (Math.abs(input) < deadzone) {
            return 0;
        }

        // квадр кривая для плавного управления
        return Math.copySign(input * input, input);
    }
    /*class postrel implements Runnable {
        {

        }

    }*/

    public void postrel() {

        if(gamepad1.circle){
            CM.setPower(1);
            sleep(200);
            CM.setPower(0);
            sleep(2200);
            CM.setPower(1);
            sleep(200);
            CM.setPower(0);
            sleep(2200);
            CM.setPower(1);
            sleep(400);
            CM.setPower(0);
        }

        if (gamepad1.right_bumper) {
            SM.setPower(0);
        }

        if (gamepad1.dpad_left) {
            SM.setPower(1);
            sleep(300);
            SM.setVelocity(1060);
        }

        if (gamepad1.dpad_right) {
            SM.setPower(1);
            sleep(300);
            SM.setVelocity(1270);
        }

        if (gamepad1.cross) {
            if (sn) {
                CM.setPower(0);
            } else {
                CM.setPower(1);
            }
            sn = !sn;
            sleep(300);
        }

        if (gamepad1.dpad_down) {
            SM.setPower(-1);
        } else if (gamepad1.dpad_up) {
            SM.setPower(1);
        } /*else if (!gamepad1.left_bumper && !gamepad1.right_bumper) {
            SM.setPower(0);
        }*/

        /*if(gamepad1.circle){
            //niga.start();
        }*/

        /*
         if(gamepad1.b){
            double timestart = runtime.milliseconds();

            while(timestart + 200 >= runtime.milliseconds() && opModeIsActive()){
                CM.setPower(1);
            }
            CM.setPower(0)

            while(timestart + 2400 >= runtime.milliseconds() && opModeIsActive()){
                CM.setPower(1);
            }
            CM.setPower(0);

            while(timestart + 4800 >= runtime.milliseconds() && opModeIsActive()){
                CM.setPower(1);
            }
            CM.setPower(0);
         }
        */


    }


    private void updateTelemetry() {
        Pose2D pos = odo.getPosition();
        double currentX = pos.getX(DistanceUnit.MM);
        double currentY = pos.getY(DistanceUnit.MM);
        double currentHeading = pos.getHeading(AngleUnit.DEGREES);

        double newTime = getRuntime();
        double loopTime = newTime - oldTime;
        double frequency = 1 / loopTime;
        oldTime = newTime;

        int red = colorSensor2.red();
        int green = colorSensor2.green();
        int blue = colorSensor2.blue();

        // расчет отклонения от прямой
        double deviationFromStraight = Math.sqrt(
                Math.pow(currentX - targetX, 2) +
                        Math.pow(currentY - targetY, 2)
        );


        telemetry.addLine("pos + cel of correction: ");
        telemetry.addData("X Position", "%.1f mm", currentX);
        telemetry.addData("Y Position", "%.1f mm", currentY);
        telemetry.addData("Target X", "%.1f mm", targetX);
        telemetry.addData("Target Y", "%.1f mm", targetY);
        telemetry.addData("Deviation", "%.1f mm", deviationFromStraight);
        telemetry.addData("Robot Heading", "%.1f°", currentHeading);
        telemetry.addData("Correction Active", isCorrecting ? "YES" : "NO");

        telemetry.addLine("моторы:");
        telemetry.addData("LF Power", "%.2f", LF.getPower());
        telemetry.addData("RF Power", "%.2f", RF.getPower());
        telemetry.addData("LB Power", "%.2f", LB.getPower());
        telemetry.addData("RB Power", "%.2f", RB.getPower());
        telemetry.addData("SM Velocity: ", SM.getVelocity());

        telemetry.addLine("сенсоры: ");
        telemetry.addData("Red", red);
        telemetry.addData("Green", green);
        telemetry.addData("Blue", blue);

        telemetry.addLine("statusi: ");
        telemetry.addData("Odometry Status", odo.getDeviceStatus());
        telemetry.addData("Pinpoint Frequency", "%.1f Hz", odo.getFrequency());
        telemetry.addData("Control Hub Frequency", "%.1f Hz", frequency);
        telemetry.addData("Runtime", "%.1f sec", runtime.seconds());

        telemetry.update();

        //niga.interrupt();
    }
}


    /*class kkk extends Thread{
        ElapsedTime timer = new ElapsedTime();

        boolean launch = false;

        double OpenTime = 0;

        public void run(){
            while(!isInterrupted()){
                if(launch){
                    timer.reset();
                    while(opModeIsActive() && timer.seconds() < 0.2){
                        idle();
                    }
                    timer.reset();
                    CM.setPower(1);
                    while(opModeIsActive() && timer.seconds() < 0.2){
                        idle();
                    }
                    timer.reset();
                    CM.setPower(0);
                    while(opModeIsActive() && timer.seconds() < 2.2){
                        idle();
                    }
                    timer.reset();
                    CM.setPower(1);
                    while(opModeIsActive() && timer.seconds() < 0.2){
                        idle();
                    }
                    timer.reset();
                    CM.setPower(0);
                    while(opModeIsActive() && timer.seconds() < 2.2){
                        idle();
                    }
                    timer.reset();
                    CM.setPower(1);
                    while(opModeIsActive() && timer.seconds() < 0.4){
                        idle();
                    }
                    timer.reset();
                    CM.setPower(0);

                    launch = !launch;
                }
            }
        }
    }
}*/



