package org.firstinspires.ftc.teamcode.Vision;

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
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

@Autonomous
public class zoomzoom4 extends OpMode {
    private enum ShootSide {
        LEFT,
        RIGHT
    }

    private Hardware hardware;
    private Follower follower;

    // Camera geometry
    private double a = 30.0;   // angle from vertical (deg)
    private double b;          // ty (deg)
    private double d = 4.375;  // camera to robot center (in)
    private double h = 14.25;  // limelight height (in)
    private volatile LLResult result;

    // Field & mission config
    private static final int MAX_POLLEN = 4;
    private static final int MAX_SEARCH_SPINS = 6; // 6 x 60 deg = 360 deg
    private static final double MIN_DIST_IN = 4.0;
    private static final double MAX_DIST_IN = 85.0;
    private static final double MIN_LINE_IN = 0.75;
    private static final double RIGHT_HALF_MIN_X = 0.0; // reject pollen/paths with X > 0

    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(-36, -36, 0);
    private final Pose presetEndPose = p.of(-24, -24, 45);
    private final Pose shootLeftPose = p.of(-48, 36, 135);
    private final Pose shootRightPose = p.of(48, 36, 45);
    private final Pose fallbackScanPose = p.of(-24, 0, 0);

    // Forbidden circles: {x, y, radiusIn}
    private static final double[][] FORBIDDEN_CIRCLES = {
            {0.0, 0.0, 10.0}
    };

    // Forbidden line segments: {x1, y1, x2, y2, clearanceIn}
    private static final double[][] FORBIDDEN_SEGMENTS = {
            {-12.0, -20.0, -12.0, 20.0, 6.0}
    };

    private ShootSide shootSide = ShootSide.LEFT;
    private int pollenCount = 0;
    private double targetX = 0.0;
    private double targetY = 0.0;
    private String statusText = "Init";

    private Command seePollen;
    private Command limeServoSet;
    private Command intakeOn;
    private Command intakeOff;

    private double calculateDistance(LLResult r) {
        if (r == null || !r.isValid()) return 0.0;
        b = r.getTy();
        return (h * Math.tan(Math.toRadians(90.0 - a - b))) + d;
    }

    private boolean isPointInForbiddenZone(double x, double y) {
        if (x > RIGHT_HALF_MIN_X) {
            return true;
        }
        for (double[] c : FORBIDDEN_CIRCLES) {
            if (Math.hypot(x - c[0], y - c[1]) <= c[2]) {
                return true;
            }
        }
        for (double[] s : FORBIDDEN_SEGMENTS) {
            if (distancePointToSegment(x, y, s[0], s[1], s[2], s[3]) <= s[4]) {
                return true;
            }
        }
        return false;
    }

    private boolean isPathSafe(Pose from, Pose to) {
        if (isPointInForbiddenZone(to.x(), to.y())) {
            return false;
        }
        int samples = 10;
        for (int i = 1; i <= samples; i++) {
            double t = (double) i / samples;
            double sx = from.x() + t * (to.x() - from.x());
            double sy = from.y() + t * (to.y() - from.y());
            if (isPointInForbiddenZone(sx, sy)) {
                return false;
            }
        }
        return true;
    }

    private double distancePointToSegment(double px, double py, double x1, double y1, double x2, double y2) {
        double vx = x2 - x1;
        double vy = y2 - y1;
        double wx = px - x1;
        double wy = py - y1;
        double lenSq = vx * vx + vy * vy;
        double t = (lenSq > 1e-6) ? Math.max(0.0, Math.min(1.0, (wx * vx + wy * vy) / lenSq)) : 0.0;
        double projX = x1 + t * vx;
        double projY = y1 + t * vy;
        return Math.hypot(px - projX, py - projY);
    }

    private Path safeLinePath(Pose from, Pose to) {
        double dx = to.x() - from.x();
        double dy = to.y() - from.y();
        if (Math.hypot(dx, dy) < MIN_LINE_IN) {
            Pose nudged = new Pose(
                    from.x() + MIN_LINE_IN * Math.cos(from.heading()),
                    from.y() + MIN_LINE_IN * Math.sin(from.heading()),
                    to.heading()
            );
            return Paths.line(from, nudged).linear(from, nudged);
        }
        return Paths.line(from, to).linear(from, to);
    }

    private void updateShootSideFromVision(LLResult r) {
        if (r != null && r.isValid() && r.getFiducialResults() != null && !r.getFiducialResults().isEmpty()) {
            int tagId = r.getFiducialResults().get(0).getFiducialId();
            shootSide = (tagId % 2 == 1) ? ShootSide.LEFT : ShootSide.RIGHT;
        }
    }

    private boolean tryFindValidPollen() {
        LLResult r = result;
        updateShootSideFromVision(r);
        if (r == null || !r.isValid()) {
            return false;
        }

        double dist = calculateDistance(r);
        if (Double.isNaN(dist) || Double.isInfinite(dist) || dist < MIN_DIST_IN || dist > MAX_DIST_IN) {
            return false;
        }

        Pose currentPose = follower.pose() != null ? follower.pose() : startPose;
        double bearing = currentPose.heading() + Math.toRadians(r.getTx());
        double candX = currentPose.x() + dist * Math.cos(bearing);
        double candY = currentPose.y() + dist * Math.sin(bearing);
        Pose candPose = new Pose(candX, candY, bearing);

        if (!isPathSafe(currentPose, candPose)) {
            statusText = "Rejected pollen in no-go zone";
            return false;
        }

        targetX = candX;
        targetY = candY;
        statusText = String.format("Locked pollen at (%.1f, %.1f)", targetX, targetY);
        return true;
    }

    private Command spinStepCommand(int stepIndex) {
        return lazy(() -> {
            if (tryFindValidPollen()) {
                return instant(() -> {});
            }
            Pose currentPose = follower.pose() != null ? follower.pose() : startPose;
            statusText = "Scanning spin " + stepIndex + "/" + MAX_SEARCH_SPINS;
            Pose turnPose = new Pose(
                    currentPose.x(),
                    currentPose.y(),
                    currentPose.heading() + Math.toRadians(60.0)
            );
            Path turnPath = safeLinePath(currentPose, turnPose);
            return race(
                    waitUntil(this::tryFindValidPollen),
                    sequential(
                            follow(follower, turnPath),
                            hold(follower)
                    )
            );
        });
    }

    private Command scanOnceCommand() {
        Command[] steps = new Command[MAX_SEARCH_SPINS + 1];
        for (int i = 0; i < MAX_SEARCH_SPINS; i++) {
            steps[i] = spinStepCommand(i + 1);
        }
        steps[MAX_SEARCH_SPINS] = lazy(() -> {
            if (tryFindValidPollen()) {
                return instant(() -> {});
            }
            Pose currentPose = follower.pose() != null ? follower.pose() : startPose;
            if (!isPathSafe(currentPose, fallbackScanPose)) {
                return instant(() -> {});
            }
            statusText = "Moving to safe scan pose";
            return sequential(
                    follow(follower, safeLinePath(currentPose, fallbackScanPose)),
                    hold(follower),
                    race(
                            waitUntil(this::tryFindValidPollen),
                            waitMs(400)
                    )
            );
        });
        return sequential(steps);
    }

    private Command pickupPollenCommand() {
        return lazy(() -> {
            Pose currentPose = follower.pose() != null ? follower.pose() : startPose;
            if (!tryFindValidPollen()) {
                return instant(() -> {});
            }
            double headingToTarget = Math.atan2(targetY - currentPose.y(), targetX - currentPose.x());
            Pose goalPose = new Pose(targetX, targetY, headingToTarget);
            Path toPollen = safeLinePath(currentPose, goalPose);
            statusText = "Driving to pollen #" + (pollenCount + 1);

            return sequential(
                    follow(follower, toPollen),
                    intakeOn,
                    hold(follower),
                    waitMs(400),
                    intakeOff,
                    instant(() -> {
                        pollenCount++;
                        statusText = "Collected pollen #" + pollenCount;
                    })
            );
        });
    }

    private Command shootCommand() {
        return lazy(() -> {
            Pose currentPose = follower.pose() != null ? follower.pose() : startPose;
            Pose dest = (shootSide == ShootSide.LEFT) ? shootLeftPose : shootRightPose;
            statusText = "Heading to shoot (" + shootSide + ")";
            return sequential(
                    follow(follower, safeLinePath(currentPose, dest)),
                    hold(follower),
                    instant(() -> statusText = "At shoot pose with " + pollenCount + " pollen")
            );
        });
    }

    private Command collectCycleCommand() {
        return lazy(() -> {
            if (pollenCount >= MAX_POLLEN) {
                return instant(() -> {});
            }
            return sequential(
                    scanOnceCommand(),
                    pickupPollenCommand(),
                    collectCycleCommand()
            );
        });
    }

    private Command mainMissionCommand() {
        return lazy(() -> {
            Pose currentPose = follower.pose() != null ? follower.pose() : startPose;
            statusText = "Running preset auto";
            return sequential(
                    follow(follower, safeLinePath(currentPose, presetEndPose)),
                    hold(follower),
                    collectCycleCommand(),
                    shootCommand()
            );
        });
    }

    @Override
    public void init() {
        hardware = new Hardware(hardwareMap);
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        limeServoSet = instant(() -> hardware.limeservo.setPosition(0.603));
        intakeOn = instant(() -> hardware.intakeFront.setPower(0.6));
        intakeOff = instant(() -> hardware.intakeFront.setPower(0.0));

        seePollen = infinite(() -> {
            LLResult latest = hardware.limelight.getLatestResult();
            if (latest != null) {
                result = latest;
            }
        });

        hardware.limelight.setPollRateHz(100);
        hardware.limelight.start();
        hardware.limelight.pipelineSwitch(0);
    }

    @Override
    public void start() {
        pollenCount = 0;
        statusText = "Starting mission";
        schedule(
                parallel(
                        limeServoSet,
                        seePollen,
                        mainMissionCommand()
        ));
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        Pose pose = follower.pose() != null ? follower.pose() : startPose;
        telemetry.addData("Status", statusText);
        telemetry.addData("Pollen Count", pollenCount + "/" + MAX_POLLEN);
        telemetry.addData("Shoot Side", shootSide);
        telemetry.addData("Pose", String.format("(%.1f, %.1f) @ %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.update();
    }
}