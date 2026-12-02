package org.firstinspires.ftc.teamcode.ScrimmageSturf;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.PedroPathing.Constants;

@Autonomous
public class ScrimmageAutoFar extends OpMode {

    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();
    private final PoseFactory poseFactory = PoseFactory.degrees();


    private final Pose start = poseFactory.of(62.6819, 135.8035, 0);
    private final Pose point1 = poseFactory.of(31.85, 131.85, 32);
    private final Pose point1Control1 = poseFactory.of(60.3832, 101.3592, 0);
    private final Pose point2 = poseFactory.of(7.8874, 122.4631, 0);


    private Servo blocker;
    private DcMotor intakeFront, intakeBack;
    private DcMotor shoot;


    public Path path1() {
        return Paths.curve(start, point1Control1, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point1, point2).constant(point2);
    }

    @Override
    public void init() {

        blocker = hardwareMap.get(Servo.class, "blocker");
        intakeFront = hardwareMap.get(DcMotor.class, "front");
        intakeBack = hardwareMap.get(DcMotor.class, "back");
        shoot = hardwareMap.get(DcMotor.class, "shoot");
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
    }


    private Command autoRoutine() {
        return sequential(
                //shoot first
                waitMs(6000),
                setShootPower(1f),
                follow(follower, path1()),
                waitMs(500),
                block(false),
                setIntakePower(1),
                waitMs(4000),
                block(true),
                setShootPower(0),

                //go to end
                follow(follower, path2())
                /*follow(follower, path3()),
                waitMs(1000),
                setIntakePower(0),

                //move to shoot pos and shoot
                follow(follower, path4()),
                setShootPower(0.4f),
                setIntakePower(1),
                waitMs(100),
                block(false),
                waitMs(3000),
                setIntakePower(0),
                setShootPower(0),
                block(true),
                follow(follower, path5())*/
        );
    }

    private Command setIntakePower(float power) {
        return instant(() -> setIntakePowerVoid(power));
    }
    private void setIntakePowerVoid(float power) {
        intakeFront.setPower(power);
        intakeBack.setPower(power);
    }

    private Command block(boolean blocking) {
        return instant(() -> blockVoid(blocking));
    }
    private void blockVoid(boolean blocking) {
        blocker.setPosition(blocking ? 0 : 0.8);
    }

    private Command setShootPower(float power) {
        return instant(() -> setShootPowerVoid(power));
    }
    private void setShootPowerVoid(float power) {
        shoot.setPower(-power);
    }

}