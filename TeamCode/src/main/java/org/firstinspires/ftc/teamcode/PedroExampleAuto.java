package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.api.Paths.line;

/**
 * Пример автонома на Pedro Pathing 3.
 *
 * <p>Стартовая поза и путь — заглушки. Замените координаты на реальные для поля
 * (или сгенерируйте путь в визуализаторе https://visualizer.pedropathing.com).
 */
@Autonomous(name = "Pedro Example Auto", group = "Pedro")
public class PedroExampleAuto extends OpMode {

    private Follower follower;

    private final Pose startPose = new Pose(0, 0, 0);
    private final Pose scorePose = new Pose(24, 24, Math.toRadians(90));

    private Path scorePath;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        scorePath = line(startPose, scorePose).linear(startPose, scorePose);
    }

    @Override
    public void start() {
        follower.follow(scorePath);
    }

    @Override
    public void loop() {
        follower.update();

        telemetry.addData("X", "%.2f", follower.pose().x());
        telemetry.addData("Y", "%.2f", follower.pose().y());
        telemetry.addData("Heading", "%.1f deg", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Mode", follower.mode());
        telemetry.addData("Busy", follower.isBusy());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.stop();
        }
    }
}
