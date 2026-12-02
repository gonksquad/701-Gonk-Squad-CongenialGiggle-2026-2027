package org.firstinspires.ftc.teamcode.ScrimmageSturf;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.*;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;


import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.PedroPathing.Constants;
@Autonomous
public class ScrimmageAutoClose extends OpMode {

    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();
    private final PoseFactory poseFactory = PoseFactory.degrees();

    /*private final Pose start = poseFactory.of(56, 8, 180);
    private final Pose point1 = poseFactory.of(31.8494, 12.1516, 150);
    private final Pose point2Start = poseFactory.of(31.8494, 12.1516, 155);
    private final Pose point2 = poseFactory.of(35, 14, 180);
    private final Pose path1Start = poseFactory.of(35, 14, 180);
    private final Pose path1 = poseFactory.of(13.9132, 9.1444, 180);
    private final Pose point4Start = poseFactory.of(13.9132, 9.1444, 180);
    private final Pose point4 = poseFactory.of(54.4101, 124.0506, 0);
    private final Pose point4Control1 = poseFactory.of(34.5157, 40.4371, 0);
    private final Pose point4Control2 = poseFactory.of(24.5978, 105.3416, 0);
    private final Pose point5 = poseFactory.of(8.4769, 123.6423, 0.5093);*/


    private final Pose start = poseFactory.of(56, 8, 180);
    private final Pose point1 = poseFactory.of(31.8494, 12.1516, 152);
    private final Pose point2 = poseFactory.of(9.4596, 93.975, 180);


    private Servo blocker;
    private DcMotor intakeFront, intakeBack;
    private DcMotor shoot;


   /* public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(path1Start, path1).linear(path1Start, path1);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4Control2, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).reverseTangent();
    }*/


    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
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