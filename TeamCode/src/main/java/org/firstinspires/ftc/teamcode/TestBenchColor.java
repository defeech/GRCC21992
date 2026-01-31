/*
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class TestBenchColor{
        NormalizedColorSensor colorSensor;

        private ColorSensor colorSensor2;

        public enum DetectedColor {
            RED,
            BLUE,
            GREEN,
            UNKNOWN
        }

        public void init(HardwareMap hwMap) {
            colorSensor = hwMap.get(NormalizedColorSensor.class, "67zov67");
        }
        public DetectedColor getDetectedColor(Telemetry telemetry){
            NormalizedRGBA colors = colorSensor.getNormalizedColors();

            float normRed, normGreen, normBlue;
            normRed = colors.red / colors.alpha;
            normGreen = colors.green / colors.alpha;
            normBlue = colors.blue / colors.alpha;


            telemetry.addData("Red", normRed);
            telemetry.addData("Green", normGreen);
            telemetry.addData("Blue", normBlue);

            if (normRed > normGreen && normRed > normBlue) {
                telemetry.addData("Detected Color", "RED");
                return DetectedColor.RED;
            } else if (normGreen > normRed && normGreen > normBlue) {
                telemetry.addData("Detected Color", "GREEN");
                return DetectedColor.GREEN;
            } else if (normBlue > normRed && normBlue > normGreen) {
                telemetry.addData("Detected Color", "BLUE");
                return DetectedColor.BLUE;
            } else {
                telemetry.addData("Detected Color", "UNKNOWN");
                return DetectedColor.UNKNOWN;
            }
        }
}


 */