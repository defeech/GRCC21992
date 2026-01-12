package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware. DcMotor;

@TeleOp(name = "htr")
public class encoder extends OpMode {

    private DcMotor SM = null;
    double ticks = 6000;
    double newTarget;


    @Override
    public void init(){
        SM = hardwareMap.get(DcMotor.class, "sm");

        SM.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        telemetry.addData("Hardware: ", "Initializated");
        telemetry.update();
    }

    public void loop(){
        if (gamepad1.a){
            encoder (2);
        }

        telemetry.addData("Motor ticks:", SM.getCurrentPosition());

        if(gamepad1.b){
            tracker();
        }
        telemetry.update();
    }
    public void encoder(int turnage){
        SM.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER) ;
        newTarget = ticks/turnage;
        SM.setTargetPosition((int)newTarget);
        SM.setPower(0.3);
        SM.setMode(DcMotor.RunMode.RUN_TO_POSITION);
    }
    public void tracker(){
        SM.setTargetPosition(0);
        SM.setPower(0.8);
        SM.setMode(DcMotor.RunMode.RUN_TO_POSITION);
    }
}