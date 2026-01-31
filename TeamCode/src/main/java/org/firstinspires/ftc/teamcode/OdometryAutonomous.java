/*package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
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
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

@Autonomous(name = "OdometryAutonomous")
public class OdometryAutonomous extends LinearOpMode {
    private DcMotor RF = null;
    private DcMotor RB = null;
    private DcMotor LF = null;
    private DcMotor LB = null;
    private DcMotor SM = null;
    private DcMotor PP = null;
    private DcMotor CM = null;

    private CRServo PDF = null;
    private GoBildaPinpointDriver odo;
    private GoBildaPinpointDriver.EncoderDirection directionX = GoBildaPinpointDriver.EncoderDirection.FORWARD;
    private GoBildaPinpointDriver.EncoderDirection directionY = GoBildaPinpointDriver.EncoderDirection.FORWARD;

    public void runOpMode(){
        RF = hardwareMap.get(DcMotor.class, "rf");
        RB = hardwareMap.get(DcMotor.class, "rb");
        LF = hardwareMap.get(DcMotor.class, "lf");
        LB = hardwareMap.get(DcMotor.class, "lb");
        SM = hardwareMap.get(DcMotor.class, "sm");
        PP = hardwareMap.get(DcMotor.class, "pp");
        SM = hardwareMap.get(DcMotor.class, "sm");
        CM = hardwareMap.get(DcMotor.class, "cm");

        PDF = hardwareMap.get(CRServo.class, "pdf");

        odo = hardwareMap.get(GoBildaPinpointDriver.class, "odo");

        odo.setOffsets(-84.0, -168.0, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        odo.resetPosAndIMU();
        waitForStart();
        odo.recalibrateIMU();
        odo.resetPosAndIMU();

    }

    public double getX() {
        odo.update();
        Pose2D pos = odo.getPosition();
        return pos.getX(DistanceUnit.CM);
    }
    public double getYaw() {
        odo.update();
        Pose2D pos = odo.getPosition();
        double yaw = pos.getHeading(AngleUnit.DEGREES);
        if(yaw - oldYaw > 360) {
            rotations -= 1;
        }
        if(oldYaw - yaw > 360) {
            rotations += 1;
        }
        oldYaw = yaw;
        return rotations * 360.0 + yaw;
    }

    public double getY() {
        odo.update();
        pos = odo.getPosition();
        return pos.getY(DistanceUnit.CM);
    }
}*/
