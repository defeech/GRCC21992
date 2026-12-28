package org.firstinspires.ftc.teamcode.Hardware;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Servos {
    public Servo AimServo = null;
    
    public void init(HardwareMap HM){
        AimServo = HM.get(Servo.class, "aimservo");

        AimServo.setPosition(0.5);
    }   
}
