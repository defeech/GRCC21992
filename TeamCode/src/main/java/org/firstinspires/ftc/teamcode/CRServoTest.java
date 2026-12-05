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

@TeleOp(name="CRServoTest", group="Linear OpMode")
//@Disabled

public class CRServoTest extends LinearOpMode {

    GoBildaPinpointDriver odo;

    private DcMotor RF = null;
    private DcMotor RB = null;
    private DcMotor LF = null;
    private DcMotor LB = null;
    //private DcMotorEx Shooter = null;
    //private DcMotorEx Intake = null;

    private CRServo AimServo = null;

    double oldTime = 0;
    private ElapsedTime runtime = new ElapsedTime();

    DistanceUnit distanceUnit = DistanceUnit.CM;
    AngleUnit angleUnit = AngleUnit.DEGREES;
    Pose2D pos = new Pose2D(distanceUnit, 0, 0, angleUnit, 0);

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

        AimServo = hardwareMap.get(CRServo.class, "aimservo");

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
            if(gamepad1.a){
                AimServo.setPower(1);
            }
            if(gamepad1.b){
                AimServo.setPower(0);
            }
        }
    }
}