package org.firstinspires.ftc.teamcode.ViennaIsAwesome;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.PedroPathing.Constants;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

@Autonomous
public class zoomzoomlime3 extends OpMode {
    private Hardware hardware;
    private Follower follower;

    private double a = 30.0; // angle of servo from vertical (deg)
    private double b; // angle of ty (deg)
    private double d = 4.75; // distance from camera to center of robot (in)
    private double h = 14.25; // height of limelight (in)
    private double distance;
    private volatile LLResult result;

    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(0, 0, 0);
    // Non-zero XY offset (0.6 in) prevents IllegalArgumentException: Line cannot have 0 length
    private final Pose spinEndPose = p.of(0.6, 0, 360);

    private Command seePollen;
    private Command limeServoSet;
    private Command waitToSpotPollen;
    private Command spinLook;

    private Command intake, intakeStop;
    private boolean pathScheduled = false;
    private String pathStatus = "Not started";
    private double lastTargetX = 0.0;
    private double lastTargetY = 0.0;
    private double lastXyDistance = 0.0;

    private double calculateDistance(LLResult targetResult) {
        if (targetResult != null && targetResult.isValid()) {
            b = targetResult.getTy();
            distance = (h * Math.tan(Math.toRadians(90.0 - a - b))) + d;
            return distance;
        }
        return 0.0;
    }

    private Path spin() {
        return Paths.line(startPose, spinEndPose).linear(startPose, spinEndPose);
    }

    public Path buildPollenPath(LLResult targetResult) {
        if (targetResult == null || !targetResult.isValid()) {
            pathStatus = "Skipped: invalid target";
            return null;
        }

        Pose currentPose = follower.pose() != null ? follower.pose() : startPose;
        double currentDistance = calculateDistance(targetResult);

        if (Double.isNaN(currentDistance) || Double.isInfinite(currentDistance) || currentDistance <= 0.5) {
            pathStatus = "Skipped: bad distance (" + (Math.round(currentDistance * 100.0) / 100.0) + ")";
            return null;
        }

        double txRad = Math.toRadians(targetResult.getTx());
        double targetHeading = currentPose.heading() + txRad;

        double targetX = currentPose.x() + currentDistance * Math.cos(targetHeading);
        double targetY = currentPose.y() + currentDistance * Math.sin(targetHeading);

        double xyDistance = Math.hypot(targetX - currentPose.x(), targetY - currentPose.y());
        lastTargetX = targetX;
        lastTargetY = targetY;
        lastXyDistance = xyDistance;

        if (xyDistance < 0.5) {
            pathStatus = "Skipped: xyDistance < 0.5 (" + (Math.round(xyDistance * 100.0) / 100.0) + ")";
            return null;
        }

        Pose targetPose = new Pose(targetX, targetY, targetHeading);
        pathStatus = "Built path (" + (Math.round(xyDistance * 100.0) / 100.0) + " in)";
        return Paths.line(currentPose, targetPose).linear(currentPose, targetPose);
    }

    private Command driveToPollen() {
        return Command.build()
                .setStart(() -> {
                    pathScheduled = false;
                    pathStatus = "Waiting for valid target";
                })
                .setExecute(() -> {
                    if (pathScheduled) {
                        return;
                    }

                    LLResult latest = hardware.limelight.getLatestResult();
                    if (latest != null) {
                        result = latest;
                    }

                    if (result == null || !result.isValid()) {
                        pathStatus = "Waiting: no valid target";
                        return;
                    }

                    Path dynamicPath = buildPollenPath(result);
                    if (dynamicPath != null) {
                        pathScheduled = true;
                        pathStatus = "Scheduled follow (" + (Math.round(lastXyDistance * 100.0) / 100.0) + " in)";
                        Scheduler.schedule(sequential(
                                intake,
                                follow(follower, dynamicPath),
                                hold(follower),
                                intakeStop
                        ));
                    }
                })
                .setDone(() -> pathScheduled);
    }


    private Command autoRoutine() {
        return parallel(
                limeServoSet,
                seePollen,
                linearAuto()
        );
    }

    private Command linearAuto() {
        return sequential(
                // spinLook,
                driveToPollen()
        );
    }

    @Override
    public void init() {
        hardware = new Hardware(hardwareMap);

        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        limeServoSet = Command.build()
                .setStart(() -> hardware.limeservo.setPosition(0.603));

        intake = Command.build()
                .setStart(() -> hardware.intakeFront.setPower(1.0));

        intakeStop = Command.build()
                .setStart(() -> hardware.intakeFront.setPower(0.0));

        seePollen = infinite(() -> {
            LLResult latest = hardware.limelight.getLatestResult();
            if (latest != null) {
                result = latest;
            }
        });

        waitToSpotPollen = waitUntil(() -> {
            LLResult latest = hardware.limelight.getLatestResult();
            if (latest != null) {
                result = latest;
            }
            return result != null && result.isValid();
        });

        spinLook = sequential(
                race(
                        waitToSpotPollen,
                        follow(follower, spin())
                ),
                hold(follower)
        );

        hardware.limelight.setPollRateHz(100);
        hardware.limelight.start();
        hardware.limelight.pipelineSwitch(0);
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        LLResult currentResult = result;
        double currentDistance = calculateDistance(currentResult);

        telemetry.addData("Path Status", pathStatus);
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Target Pose X", lastTargetX);
        telemetry.addData("Target Pose Y", lastTargetY);
        telemetry.addData("XY Distance", lastXyDistance);
        telemetry.addData("Calc Distance", currentDistance);
        telemetry.addData("limeservopos", hardware.limeservo.getPosition());

        if (currentResult == null) {
            telemetry.addData("Limelight", "No Result (check connection/config)");
        } else if (!currentResult.isValid()) {
            telemetry.addData("Limelight", "No Valid Target (pipeline " + currentResult.getPipelineIndex() + ")");
        } else {
            telemetry.addData("Target X", currentResult.getTx());
            telemetry.addData("Target Y", currentResult.getTy());
            telemetry.addData("Target Area", currentResult.getTa());
        }
        telemetry.update();
    }
}