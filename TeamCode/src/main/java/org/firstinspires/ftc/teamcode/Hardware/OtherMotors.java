package org.firstinspires.ftc.teamcode.Hardware;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class OtherMotors {
    public DcMotorEx Shooter = null;
    public DcMotorEx Intake = null;
    
    public void init(HardwareMap HM){
        Shooter = HM.get(DcMotorEx.class, "shooter");
        Intake = HM.get(DcMotorEx.class, "intake");

        Shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        Shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        Shooter.setZeroPowerBehavior(BRAKE);
    }
}
