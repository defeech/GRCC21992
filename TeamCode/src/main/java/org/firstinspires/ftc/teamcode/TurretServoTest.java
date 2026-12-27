package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Turret Servo Test", group = "Tests")
public class TurretServoTest extends LinearOpMode {
    private static final double BASE_POSITION = 0.50;
    private static final double POSITION_STEP = 0.02;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        Servo aimServo = hardwareMap.get(Servo.class, "aimservo");
        // Use the same direction as McanumOpMode so the commands are comparable.
        aimServo.setDirection(Servo.Direction.REVERSE);

        telemetry.addData("Turret test", "After START: Cross sends 0.50; D-pad left/right changes command by 0.02");
        telemetry.addData("Test range", "0.48 to 0.52");
        telemetry.update();
        waitForStart();

        boolean hasCommand = false;
        int step = 0;
        int commandsSent = 0;
        // Cross held through START must be released before it can send a command.
        boolean wasCross = gamepad1.cross;
        boolean wasLeft = gamepad1.dpad_left;
        boolean wasRight = gamepad1.dpad_right;

        while (opModeIsActive()) {
            boolean cross = gamepad1.cross;
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;

            if (cross && !wasCross) {
                step = 0;
                aimServo.setPosition(BASE_POSITION);
                hasCommand = true;
                commandsSent++;
            } else if (hasCommand && !cross && left != right) {
                int nextStep = step;
                if (left && !wasLeft) {
                    nextStep = Math.max(-1, step - 1);
                } else if (right && !wasRight) {
                    nextStep = Math.min(1, step + 1);
                }
                if (nextStep != step) {
                    step = nextStep;
                    aimServo.setPosition(BASE_POSITION + step * POSITION_STEP);
                    commandsSent++;
                }
            }

            wasCross = cross;
            wasLeft = left;
            wasRight = right;

            telemetry.addData("Turret test", hasCommand ? "Cross = 0.50; D-pad left/right = -/+0.02" : "Press Cross to send 0.50");
            telemetry.addData("Commands sent", commandsSent);
            if (hasCommand) {
                telemetry.addData("Servo command (0-1)", BASE_POSITION + step * POSITION_STEP);
            }
            telemetry.update();
            sleep(20);
        }
    }
}
