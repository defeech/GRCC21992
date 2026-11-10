package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class PedroExampleAuto extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose path1 = poseFactory.of(56.532, 24.8289, 180);
    private final Pose penStroke = poseFactory.of(6.9154, 42.5564, -156.0381);
    private final Pose penStrokeThrough1 = poseFactory.of(49.5417, 23.406, 0);
    private final Pose penStrokeThrough2 = poseFactory.of(42.1669, 23.406, 0);
    private final Pose penStrokeThrough3 = poseFactory.of(35.0432, 24.4699, 0);
    private final Pose penStrokeThrough4 = poseFactory.of(28.8458, 27.5414, 0);
    private final Pose penStrokeThrough5 = poseFactory.of(23.0146, 31.581, 0);
    private final Pose penStrokeThrough6 = poseFactory.of(16.8799, 34.7197, 0);
    private final Pose penStrokeThrough7 = poseFactory.of(11.2409, 38.4856, 0);
    private final Pose penStroke_2 = poseFactory.of(56.3872, 109.0508, -95.2203);
    private final Pose penStroke_2Through1 = poseFactory.of(19.0193, 45.2162, 0);
    private final Pose penStroke_2Through2 = poseFactory.of(29.4361, 51.0677, 0);
    private final Pose penStroke_2Through3 = poseFactory.of(31.9173, 64.2315, 0);
    private final Pose penStroke_2Through4 = poseFactory.of(30.9503, 79.1644, 0);
    private final Pose penStroke_2Through5 = poseFactory.of(30.3214, 94.2373, 0);
    private final Pose penStroke_2Through6 = poseFactory.of(34.6794, 108.0892, 0);
    private final Pose penStroke_2Through7 = poseFactory.of(46.8483, 115.4342, 0);
    private final Pose penStroke_3 = poseFactory.of(4.7876, 117.0301, 170.1654);
    private final Pose penStroke_3Through1 = poseFactory.of(53.9618, 106.9229, 0);
    private final Pose penStroke_3Through2 = poseFactory.of(46.64, 107.5409, 0);
    private final Pose penStroke_3Through3 = poseFactory.of(39.4995, 109.5827, 0);
    private final Pose penStroke_3Through4 = poseFactory.of(32.8811, 112.0265, 0);
    private final Pose penStroke_3Through5 = poseFactory.of(26.2476, 113.8383, 0);
    private final Pose penStroke_3Through6 = poseFactory.of(19.066, 114.9866, 0);
    private final Pose penStroke_3Through7 = poseFactory.of(11.9093, 115.9662, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, penStroke()),
                follow(follower, penStroke_2()),
                follow(follower, penStroke_3())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path penStroke() {
        return Paths.through(path1, penStrokeThrough1, penStrokeThrough2, penStrokeThrough3, penStrokeThrough4, penStrokeThrough5, penStrokeThrough6, penStrokeThrough7, penStroke).tangent();
    }

    public Path penStroke_2() {
        return Paths.through(penStroke, penStroke_2Through1, penStroke_2Through2, penStroke_2Through3, penStroke_2Through4, penStroke_2Through5, penStroke_2Through6, penStroke_2Through7, penStroke_2).tangent();
    }

    public Path penStroke_3() {
        return Paths.through(penStroke_2, penStroke_3Through1, penStroke_3Through2, penStroke_3Through3, penStroke_3Through4, penStroke_3Through5, penStroke_3Through6, penStroke_3Through7, penStroke_3).tangent();
    }
}