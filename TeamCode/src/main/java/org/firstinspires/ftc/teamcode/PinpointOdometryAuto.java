package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.I2cAddr;
import com.qualcomm.robotcore.hardware.I2cDeviceSynch;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "Pinpoint Auto")
public class PinpointOdometryAuto extends LinearOpMode {

    private DcMotorEx RF = null;
    private DcMotorEx RB = null;
    private DcMotorEx LF = null;
    private DcMotorEx LB = null;

    private I2cDeviceSynch pinpointDevice;

    private static final I2cAddr PINPOINT_ADDRESS = I2cAddr.create7bit(0x28);
    private static final int REGISTER_STATUS = 0x00;
    private static final int REGISTER_X_POS_LOW = 0x01;
    private static final int REGISTER_X_POS_HIGH = 0x02;
    private static final int REGISTER_Y_POS_LOW = 0x03;
    private static final int REGISTER_Y_POS_HIGH = 0x04;
    private static final int REGISTER_HEADING_LOW = 0x05;
    private static final int REGISTER_HEADING_HIGH = 0x06;
    private static final int REGISTER_COMMAND = 0x07;

    private static final byte CMD_RESET = 0x01;
    private static final byte CMD_CALIBRATE = 0x02;

    private static final double PINPOINT_UNITS_PER_CM = 100.0;
    private static final double PINPOINT_UNITS_PER_DEGREE = 100.0;

    private double currentX_cm = 0;
    private double currentY_cm = 0;
    private double currentHeading_deg = 0;

    private static final double kP = 0.035;
    private static final double kI = 0.0005;
    private static final double kD = 0.008;

    private ElapsedTime runtime = new ElapsedTime();

    // Статус Pinpoint
    private enum PinpointStatus {
        READY,
        CALIBRATING,
        NOT_READY,
        FAULT_NO_PODS,
        FAULT_X_POD,
        FAULT_Y_POD,
        UNKNOWN
    }

    @Override
    public void runOpMode() {
        initializeHardware();

        telemetry.addData("Status", "Initializing Pinpoint...");
        telemetry.update();

        if (!initializePinpoint()) {
            telemetry.addData("ERROR", "Pinpoint initialization failed!");
            telemetry.update();
            while (opModeIsActive()) {
                sleep(100);
            }
            return;
        }

        telemetry.addData("Status", "Ready for start. Pinpoint: " + getPinpointStatus());
        telemetry.update();

        waitForStart();
        runtime.reset();

        moveToPosition(60, 0, 0, 0.6);

        turnToHeading(90, 0.4);

        moveToPosition(60, 60, 90, 0.6);

        turnToHeading(180, 0.4);

        moveToPosition(0, 60, 180, 0.6);

        turnToHeading(270, 0.4);
        moveToPosition(0, 0, 270, 0.6);
        turnToHeading(0, 0.4);

        stopRobot();
    }

    private void initializeHardware() {
        // Инициализация моторов как DcMotorEx
        RF = hardwareMap.get(DcMotorEx.class, "RF");
        RB = hardwareMap.get(DcMotorEx.class, "RB");
        LF = hardwareMap.get(DcMotorEx.class, "LF");
        LB = hardwareMap.get(DcMotorEx.class, "LB");

        LF.setDirection(DcMotorSimple.Direction.REVERSE);
        LB.setDirection(DcMotorSimple.Direction.REVERSE);
        RF.setDirection(DcMotorSimple.Direction.FORWARD);
        RB.setDirection(DcMotorSimple.Direction.FORWARD);

        setDriveMotorsMode(DcMotor.RunMode.RUN_USING_ENCODER);

        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        pinpointDevice = hardwareMap.get(I2cDeviceSynch.class, "pinpoint");
        pinpointDevice.setI2cAddress(PINPOINT_ADDRESS);
        pinpointDevice.engage();
    }

    private boolean initializePinpoint() {
        sendPinpointCommand(CMD_RESET);
        sleep(100);

        sendPinpointCommand(CMD_CALIBRATE);
        sleep(2000);

        ElapsedTime timeout = new ElapsedTime();
        timeout.reset();

        while (opModeIsActive() && timeout.seconds() < 5.0) {
            PinpointStatus status = getPinpointStatus();

            if (status == PinpointStatus.READY) {
                telemetry.addData("Pinpoint", "Calibrated and ready");
                telemetry.update();
                return true;
            } else if (status == PinpointStatus.CALIBRATING) {
                telemetry.addData("Pinpoint", "Calibrating...");
                telemetry.update();
            } else if (status == PinpointStatus.FAULT_NO_PODS ||
                    status == PinpointStatus.FAULT_X_POD ||
                    status == PinpointStatus.FAULT_Y_POD) {
                telemetry.addData("Pinpoint ERROR", status.toString());
                telemetry.update();
                return false;
            }

            sleep(100);
        }

        return false;
    }

    private void updatePositionFromPinpoint() {
        byte[] data = pinpointDevice.read(REGISTER_STATUS, 7);

        if (data == null || data.length < 7) {
            telemetry.addData("Pinpoint", "No data received");
            return;
        }

        int xRaw = ((data[2] & 0xFF) << 8) | (data[1] & 0xFF);
        if ((xRaw & 0x8000) != 0) {
            xRaw = -((~xRaw & 0xFFFF) + 1);
        }

        int yRaw = ((data[4] & 0xFF) << 8) | (data[3] & 0xFF);
        if ((yRaw & 0x8000) != 0) {
            yRaw = -((~yRaw & 0xFFFF) + 1);
        }

        int headingRaw = ((data[6] & 0xFF) << 8) | (data[5] & 0xFF);
        if ((headingRaw & 0x8000) != 0) {
            headingRaw = -((~headingRaw & 0xFFFF) + 1);
        }

        currentX_cm = xRaw / PINPOINT_UNITS_PER_CM;
        currentY_cm = yRaw / PINPOINT_UNITS_PER_CM;
        currentHeading_deg = headingRaw / PINPOINT_UNITS_PER_DEGREE;

        currentHeading_deg = normalizeAngle(currentHeading_deg);

        telemetry.addData("Position", "X: %.1f см, Y: %.1f см", currentX_cm, currentY_cm);
        telemetry.addData("Heading", "%.1f°", currentHeading_deg);
        telemetry.addData("Pinpoint", getPinpointStatus().toString());
    }

    private PinpointStatus getPinpointStatus() {
        byte[] data = pinpointDevice.read(REGISTER_STATUS, 1);
        if (data != null && data.length > 0) {
            return getStatusFromByte(data[0]);
        }
        return PinpointStatus.UNKNOWN;
    }

    private PinpointStatus getStatusFromByte(byte statusByte) {
        switch (statusByte & 0xFF) {
            case 0x00: return PinpointStatus.READY;
            case 0x01: return PinpointStatus.CALIBRATING;
            case 0x02: return PinpointStatus.NOT_READY;
            case 0x10: return PinpointStatus.FAULT_NO_PODS;
            case 0x11: return PinpointStatus.FAULT_X_POD;
            case 0x12: return PinpointStatus.FAULT_Y_POD;
            default: return PinpointStatus.UNKNOWN;
        }
    }

    private void sendPinpointCommand(byte command) {
        pinpointDevice.write8(REGISTER_COMMAND, command);
    }

    private void moveToPosition(double targetX_cm, double targetY_cm,
                                double targetHeading_deg, double maxPower) {
        ElapsedTime moveTimer = new ElapsedTime();
        moveTimer.reset();

        double integralX = 0, integralY = 0;
        double prevErrorX = 0, prevErrorY = 0;
        double prevTime = 0;

        while (opModeIsActive() && moveTimer.seconds() < 6.0) {
            updatePositionFromPinpoint();

            double currentTime = moveTimer.seconds();
            double dt = currentTime - prevTime;
            if (dt == 0) dt = 0.01;

            double errorX = targetX_cm - currentX_cm;
            double errorY = targetY_cm - currentY_cm;
            double errorHeading = normalizeAngle(targetHeading_deg - currentHeading_deg);

            integralX += errorX * dt;
            integralY += errorY * dt;

            double derivativeX = (errorX - prevErrorX) / dt;
            double derivativeY = (errorY - prevErrorY) / dt;

            double outputX = kP * errorX + kI * integralX + kD * derivativeX;
            double outputY = kP * errorY + kI * integralY + kD * derivativeY;

            outputX = clamp(outputX, -maxPower, maxPower);
            outputY = clamp(outputY, -maxPower, maxPower);

            double turnCorrection = errorHeading * 0.008;


            double frontLeftPower = outputY + outputX + turnCorrection;
            double frontRightPower = outputY - outputX - turnCorrection;
            double backLeftPower = outputY - outputX + turnCorrection;
            double backRightPower = outputY + outputX - turnCorrection;

            double maxCalc = Math.max(
                    Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                    Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))
            );

            if (maxCalc > 1.0) {
                double scale = 1.0 / maxCalc;
                frontLeftPower *= scale;
                frontRightPower *= scale;
                backLeftPower *= scale;
                backRightPower *= scale;
            }

            setMotorPowers(frontLeftPower, frontRightPower, backLeftPower, backRightPower);

            double distanceError = Math.sqrt(errorX * errorX + errorY * errorY);
            if (distanceError < 1.5 && Math.abs(errorHeading) < 2.0) {
                telemetry.addData("Move", "Target reached! Error: %.1f см", distanceError);
                telemetry.update();
                sleep(200);
                break;
            }

            prevErrorX = errorX;
            prevErrorY = errorY;
            prevTime = currentTime;

            sleep(20);
        }

        for (double power = 0.2; power > 0; power -= 0.05) {
            setMotorPowers(power, power, power, power);
            sleep(20);
        }
        setMotorPowers(0, 0, 0, 0);
    }

    private void turnToHeading(double targetHeading_deg, double maxPower) {
        ElapsedTime turnTimer = new ElapsedTime();
        turnTimer.reset();

        double integral = 0, prevError = 0, prevTime = 0;
        final double kP_turn = 0.015, kI_turn = 0.0002, kD_turn = 0.003;

        while (opModeIsActive() && turnTimer.seconds() < 4.0) {
            updatePositionFromPinpoint();

            double currentTime = turnTimer.seconds();
            double dt = currentTime - prevTime;
            if (dt == 0) dt = 0.01;

            double error = normalizeAngle(targetHeading_deg - currentHeading_deg);

            integral += error * dt;
            double derivative = (error - prevError) / dt;

            double output = kP_turn * error + kI_turn * integral + kD_turn * derivative;
            output = clamp(output, -maxPower, maxPower);

            setMotorPowers(output, -output, output, -output);

            if (Math.abs(error) < 1.0) {
                telemetry.addData("Turn", "Completed! Error: %.1f°", error);
                telemetry.update();
                sleep(100);
                break;
            }

            prevError = error;
            prevTime = currentTime;

            sleep(20);
        }

        setMotorPowers(0, 0, 0, 0);
    }

    // ===== ВСПОМОГАТЕЛЬНЫЕ МЕТОДЫ =====

    private double normalizeAngle(double angle) {
        angle %= 360;
        if (angle > 180) angle -= 360;
        if (angle <= -180) angle += 360;
        return angle;
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private void setDriveMotorsMode(DcMotor.RunMode mode) {
        if (LF != null) LF.setMode(mode);
        if (RF != null) RF.setMode(mode);
        if (LB != null) LB.setMode(mode);
        if (RB != null) RB.setMode(mode);
    }

    private void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        if (LF != null) LF.setZeroPowerBehavior(behavior);
        if (RF != null) RF.setZeroPowerBehavior(behavior);
        if (LB != null) LB.setZeroPowerBehavior(behavior);
        if (RB != null) RB.setZeroPowerBehavior(behavior);
    }

    private void setMotorPowers(double lf, double rf, double lb, double rb) {
        if (LF != null) LF.setPower(lf);
        if (RF != null) RF.setPower(rf);
        if (LB != null) LB.setPower(lb);
        if (RB != null) RB.setPower(rb);
    }

    private void stopRobot() {
        setMotorPowers(0, 0, 0, 0);
        telemetry.addData("Status", "Autonomous Complete");
        telemetry.addData("Final Position", "X: %.1f см, Y: %.1f см", currentX_cm, currentY_cm);
        telemetry.addData("Final Heading", "%.1f°", currentHeading_deg);
        telemetry.update();
    }
}