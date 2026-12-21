package org.firstinspires.ftc.teamcode.qualifierSturf;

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
public class QualAuto extends OpMode {

    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(53, 8, 90);
    private final Pose path1 = poseFactory.of(9.0924, 8.0931, 180);
    private final Pose path1Control1 = poseFactory.of(51.4903, 29.9213, 0);
    private final Pose path1Control2 = poseFactory.of(26.3347, 7.8611, 0);
    private final Pose spikeToFarStart = poseFactory.of(6.0924, 8.0931, 180);
    private final Pose spikeToFar = poseFactory.of(60.7356, 133.4769, 270);
    private final Pose spikeToFarControl1 = poseFactory.of(31.1005, 22.9446, 0);
    private final Pose spikeToFarControl2 = poseFactory.of(0, 141.5, 0);
    private final Pose spikeToFarControl3 = poseFactory.of(57.7792, 104.4054, 0);

    private final Pose farToFFlowerStart = poseFactory.of(60.7356, 133.4769, 270);
    private final Pose farToFFlower = poseFactory.of(46.3714, 129.5276, 90);
    private final Pose farToFFlowerControl1 = poseFactory.of(63.9206, 121.5524, 0);
    private final Pose fFlowertoFarStart = poseFactory.of(46.3714, 129.5276, 90);
    private final Pose fFlowertoFar = poseFactory.of(61.2699, 133.7269, 270);
    private final Pose fFlowertoFarControl1 = poseFactory.of(65.1981, 120.0293, 0);


    private final Pose farToCFlowerStart = poseFactory.of(60.7356, 133.4769, 270);
    private final Pose farToCFlower = poseFactory.of(8.245, 47.1825, 180);
    private final Pose farToCFlowerControl1 = poseFactory.of(45.2505, 113.8878, 0);
    private final Pose cFlowertoFarStart = poseFactory.of(8.245, 47.1825, 180);
    private final Pose cFlowertoFar = poseFactory.of(61.2699, 133.7269, 270);
    private final Pose cFlowertoFarControl1 = poseFactory.of(49.6724, 115.9023, 0);

    //private Servo blocker;
    //private DcMotor intakeFront, intakeBack;
    //private DcMotor shoot;



    private byte pathNum = 0;
    //0 = shoot close, shoot spike mark far, shoot far flower far
    //1 = shoot close, shoot spike mark far, shoot close flower far


    public Path path1() {
        return Paths.curve(start, path1Control1, path1Control2, path1).tangent();
    }

    public Path spikeToFar() {
        return Paths.curve(spikeToFarStart, spikeToFarControl1, spikeToFarControl2, spikeToFarControl3, spikeToFar).linear(spikeToFarStart, spikeToFar);
    }

    public Path farToFFlower() {
        return Paths.curve(farToFFlowerStart, farToFFlowerControl1, farToFFlower).linear(farToFFlowerStart, farToFFlower);
    }

    public Path fFlowertoFar() {
        return Paths.curve(fFlowertoFarStart, fFlowertoFarControl1, fFlowertoFar).linear(fFlowertoFarStart, fFlowertoFar);
    }


    public Path farToCFlower() {
        return Paths.curve(farToCFlowerStart, farToCFlowerControl1, farToCFlower).linear(farToCFlowerStart, farToCFlower);
    }

    public Path cFlowertoFar() {
        return Paths.curve(cFlowertoFarStart, cFlowertoFarControl1, cFlowertoFar).linear(cFlowertoFarStart, cFlowertoFar);
    }


    @Override
    public void init() {

        //blocker = hardwareMap.get(Servo.class, "blocker");
        //intakeFront = hardwareMap.get(DcMotor.class, "front");
        //intakeBack = hardwareMap.get(DcMotor.class, "back");
        //shoot = hardwareMap.get(DcMotor.class, "shoot");
        QualsHardware hw = new QualsHardware(hardwareMap);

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
                //setShootPower(1f),
                follow(follower, path1()),
                waitMs(500),
                //block(false),
                //setIntakePower(1),
                waitMs(4000),
                //block(true),
                //setShootPower(0),

                //intake spikemark
                follow(follower, path1()),
                //intake motors

                //go far & shoot
                follow(follower, spikeToFar()),
                // shoot code

                //get from flower
                follow(follower, (pathNum == 0) ? farToFFlower() : farToCFlower()),
                //intake

                //shoot far
                follow(follower, (pathNum == 0) ? fFlowertoFar() : cFlowertoFar())
                //shoot

                //park maybe i forgot
        );
    }

    /*private Command setIntakePower(float power) {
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
    }*/

}