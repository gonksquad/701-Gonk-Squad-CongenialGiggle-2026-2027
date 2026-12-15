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
import static com.pedropathing.ivy.commands.Commands.waitMs;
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

    // Camera geometry (calibrate 'a' at servo pos 0.603 with a tape measure)
    private double a = 30.0;   // angle of servo from vertical (deg)
    private double b;          // angle of ty (deg)
    private double d = 4.375;  // horizontal distance from camera lens to robot center (in)
    private double h = 14.25;  // height of limelight lens off floor (in)
    private double distance;
    private volatile LLResult result; //always sees current value

    // Target lock & replanning parameters
    private static final double MIN_VALID_DIST_IN = 4.0;   //min target distance
    private static final double MAX_VALID_DIST_IN = 90.0;  //max target distance (ignores outside of bounds)
    private static final double SMOOTH = 0.35;         // exponential moving average smoothing (0-1; higher = faster update), weights new at 35%, old at 65%
    private static final double TARGET_LOCK = 12.0;    //prevents target switching, ignores more than 12in away
    private static final long UPDATE_MS = 180L;   // replan every 180 ms while driving
    private static final double UPDATE_THRESHOLD_IN = 1.5; // only replan if locked target shifted >1.5 in
    private static final double ARRIVAL_RADIUS_IN = 2.5;   // stop when within 2.5 in of locked field pose
    private static final double MIN_LINE_LENGTH_IN = 0.6;  // 0 line length error fix

    private boolean hasTargetLock = false;
    private double lockedTargetX = 0.0; //x-coord target (in)
    private double lockedTargetY = 0.0; //y-coord target (in)
    private double plannedEndX = 0.0;   //x endpoint in most recently planned path
    private double plannedEndY = 0.0;   //y endpoint in most recently planned path
    private long lastReplanMs = 0L;
    private String pathStatus = "Not started";

    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(0, 0, 0);
    private final Pose spinEndPose = p.of(0.6, 0, 360);

    private Command seePollen;
    private Command limeServoSet;
    private Command waitToSpotPollen;
    private Command spinLook;
    private Command intake;
    private Command intakeStop;

    /*1. needs to set its start position on the field, update it as it moves through the autonomous preset program, and then
    when it gets to the end of that and wants to find objects on the field, track its position and make sure the path planned doesnt
    go through set coordinates on the field, such as on the right half of the field, or into other spots like a couple points or lines on the field

    2. needs to be able to intake when it gets to the end of its path (or near the end) in order to pick up the pollen

    3. needs to add 1 to a count every time it successfully picks up the pollen and then when it has four or doesn't see anymore after searching
    it needs to go to the position to shoot

    4. needs to search for pollen directly after it finishes getting the pollen from the flowers and field, spin or move? best path? also it needs to search
    after it gets each pollen, reject ones that go into the no-go areas on the field

    5. needs to figure out which side of the field to shoot from (needs to store which side was up from before, or look at the apriltags under the seesaw

    6. find the distance of pollen and then go there

    7. dont want it to go back to the start pose after it goes to a pollen, it needs to search for another and update its count
    */

    private double calculateDistance(LLResult targetResult) {
        if (targetResult != null && targetResult.isValid()) {
            b = targetResult.getTy();
            distance = (h * Math.tan(Math.toRadians(90.0 - a - b))) + d; //distance computation (right angle triangle trig)
            return distance;
        }
        return 0.0; //if no valid target
    }

    private void resetTargetLock() { //resets lock variables to default before starting a new target search
        hasTargetLock = false;
        lockedTargetX = 0.0;
        lockedTargetY = 0.0;
        plannedEndX = 0.0;
        plannedEndY = 0.0;
        lastReplanMs = 0L;
    }

    private void updateTargetLock(LLResult currentResult) {      //detection -> field coordinates
        if (currentResult == null || !currentResult.isValid()) { //exits if no target is found
            return;
        }

        double dist = calculateDistance(currentResult);
        if (Double.isNaN(dist) || Double.isInfinite(dist)        //exits if dist is not a number or infinite or outside the range
                || dist < MIN_VALID_DIST_IN || dist > MAX_VALID_DIST_IN) {
            return;
        }

        Pose currentPose = follower.pose() != null ? follower.pose() : startPose;       //uses follower pose for current pose, if its null use startpose
        double bearing = currentPose.heading() + Math.toRadians(currentResult.getTx()); //robot heading plus tx camera value

        double fieldX = currentPose.x() + dist * Math.cos(bearing); //robot pose -> field pose
        double fieldY = currentPose.y() + dist * Math.sin(bearing);

        if (!hasTargetLock) {            //locks to first valid coords
            lockedTargetX = fieldX;
            lockedTargetY = fieldY;
            hasTargetLock = true;
        } else {                        // Reject sudden jumps to different ball
            double jump = Math.hypot(fieldX - lockedTargetX, fieldY - lockedTargetY);
            if (jump <= TARGET_LOCK) {  //<= 12 in away
                lockedTargetX = (1.0 - SMOOTH) * lockedTargetX + SMOOTH * fieldX;
                lockedTargetY = (1.0 - SMOOTH) * lockedTargetY + SMOOTH * fieldY;
            }
        }
    }

    private Path buildLockedPath(Pose currentPose) {
        double dx = lockedTargetX - currentPose.x();
        double dy = lockedTargetY - currentPose.y();
        double remaining = Math.hypot(dx, dy);

        if (remaining < MIN_LINE_LENGTH_IN) {
            return null;
        }

        double targetHeading = Math.atan2(dy, dx);
        Pose targetPose = new Pose(lockedTargetX, lockedTargetY, targetHeading);
        plannedEndX = lockedTargetX;
        plannedEndY = lockedTargetY;

        return Paths.line(currentPose, targetPose).linear(currentPose, targetPose);
    }

    private Path spin() {
        return Paths.line(startPose, spinEndPose).linear(startPose, spinEndPose);
    }

    private Command driveToLockedPollen() {
        return Command.build()
                .setStart(() -> {
                    resetTargetLock();
                    pathStatus = "Searching for initial lock";
                })
                .setExecute(() -> {
                    LLResult latest = hardware.limelight.getLatestResult();
                    if (latest != null) {
                        result = latest;
                    }

                    // Continuously refine locked field coordinates whenever visible
                    updateTargetLock(result);

                    if (!hasTargetLock) {
                        pathStatus = "Waiting for valid target";
                        return;
                    }

                    Pose currentPose = follower.pose() != null ? follower.pose() : startPose;
                    double remainingDist = Math.hypot(
                            lockedTargetX - currentPose.x(),
                            lockedTargetY - currentPose.y()
                    );


                    // Close enough to pick up: stop replanning and finish via odometry
                    if (remainingDist <= ARRIVAL_RADIUS_IN) {
                        pathStatus = "Arrived (" + (Math.round(remainingDist * 10.0) / 10.0) + " in)";

                        return;
                    }

                    long now = System.currentTimeMillis();
                    double endpointDrift = Math.hypot(
                            lockedTargetX - plannedEndX,
                            lockedTargetY - plannedEndY
                    );

                    boolean firstPlan = (lastReplanMs == 0L);
                    boolean timeToReplan = (now - lastReplanMs >= UPDATE_MS)
                            && (endpointDrift >= UPDATE_THRESHOLD_IN);

                    if (firstPlan || timeToReplan) {
                        Path updatedPath = buildLockedPath(currentPose);
                        if (updatedPath != null) {
                            lastReplanMs = now;
                            follower.follow(updatedPath);
                            pathStatus = (firstPlan ? "Initial lock (" : "Replanned (")
                                    + (Math.round(remainingDist * 10.0) / 10.0) + " in)";
                        }
                    }
                })
                .setDone(() -> {
                    if (!hasTargetLock) {
                        return false;
                    }
                    Pose currentPose = follower.pose() != null ? follower.pose() : startPose;
                    double remainingDist = Math.hypot(
                            lockedTargetX - currentPose.x(),
                            lockedTargetY - currentPose.y()
                    );
                    boolean arrived = remainingDist <= ARRIVAL_RADIUS_IN;
                    boolean finishedPath = (lastReplanMs > 0L) && !follower.following() && remainingDist <= 6.0;
                    return arrived || finishedPath;

                })
                .setEnd(interrupted -> follower.hold(follower.pose()));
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
               // intake,
                driveToLockedPollen(),
                hold(follower)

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
                .setStart(() -> hardware.intakeFront.setPower(0.6));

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
        Pose currentPose = follower.pose() != null ? follower.pose() : startPose;
        double remainingDist = hasTargetLock
                ? Math.hypot(lockedTargetX - currentPose.x(), lockedTargetY - currentPose.y())
                : 0.0;

        telemetry.addData("Path Status", pathStatus);
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Robot Pose", String.format("(%.1f, %.1f) @ %.1f deg",
                currentPose.x(), currentPose.y(), Math.toDegrees(currentPose.heading())));
        telemetry.addData("Locked Target", hasTargetLock
                ? String.format("(%.1f, %.1f) [rem: %.1f in]", lockedTargetX, lockedTargetY, remainingDist)
                : "Unlocked");
        telemetry.addData("Raw Calc Dist", String.format("%.1f in (ty=%.1f)", currentDistance, b));

        if (currentResult == null) {
            telemetry.addData("Limelight", "No Result");
        } else if (!currentResult.isValid()) {
            telemetry.addData("Limelight", "No Valid Target (pipe " + currentResult.getPipelineIndex() + ")");
        } else {
            telemetry.addData("Target X / Y / A", String.format("%.1f / %.1f / %.2f",
                    currentResult.getTx(), currentResult.getTy(), currentResult.getTa()));
        }
        telemetry.update();
    }
}