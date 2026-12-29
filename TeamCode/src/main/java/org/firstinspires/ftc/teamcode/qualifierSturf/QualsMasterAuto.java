package org.firstinspires.ftc.teamcode.qualifierSturf;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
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

import org.firstinspires.ftc.teamcode.PedroPathing.Constants;
public class QualsMasterAuto {

    public Follower follower; //28, 134
    private final PoseFactory p = PoseFactory.degrees();

    ///////////////////////////////////////////////////////
    /////////////// pose for auto multiple ////////////////
    ///////////////////////////////////////////////////////
    private final Pose startClose = p.of(50, 3, 180);
    
    private final Pose spikeClose = p.of(6, 2, 180);
    //private final Pose jiggleJohn = p.of(7.5,3.5, 180);

    private final Pose farFlower = p.of(43, 126, 90);
    private final Pose farFlowerControl1 = p.of(50, 90, 0);

    ///////////////////////////////////////////////////////
    ///////////// pose for auto close and far /////////////
    ///////////////////////////////////////////////////////
    

    private final Pose farShoot1Num1 = p.of(53.5, 133, 270);
    private final Pose farShoot1Num1Control1 = p.of(31.1005, 22.9446, 270);
    private final Pose farShoot1Num1Control2 = p.of(0, 141.5, 270);
    private final Pose farShoot1Num1Control3 = p.of(57.7792, 104.4054, 270);


    //    private final Pose jiggleJohnFarFlower = p.of(40, 125.5, 90);
    private final Pose farShoot1Num2 = p.of(20, 133, 0);
    private final Pose farShoot1Num2Control1 = p.of(29, 90, 0);

    private final Pose parkFar = p.of(10,120, 0);

    ///////////////////////////////////////////////////////
    ///////////////// pose for auto close /////////////////
    ///////////////////////////////////////////////////////
    
    private final Pose flowerClose = p.of(6.75, 45, 180);
    private final Pose flowerCloseControl = p.of(50 ,45, 180);
    //private final Pose jiggleJohnFlowerClose = p.of(8, 45, 180);

    private final Pose parkClose = p.of(10,100, 0);
    private final Pose parkCloseControl = p.of(10, 50, 0);

    ///////////////////////////////////////////////////////
    ////////////////// pose for auto far //////////////////
    ///////////////////////////////////////////////////////
    private final Pose startFar = p.of(28, 134, 0);

    private final Pose farFlower2Control1 = p.of(35, 134, 0);
    private final Pose farFlower2Control2 = p.of(28, 90, 0);
    private final Pose farFlower2Control3 = p.of(50, 94, 0);

    private final Pose farShoot2Num1 = p.of(55, 125, 180);
    private final Pose farShoot2Num1Control = p.of(55, 90, 0);

    private final Pose preloadIntake = p.of(19, 132, 90);
    private final Pose preloadIntakeControl = p.of(20, 100, 0);
    /*private final Pose farToCFlowerStart = p.of(60.7356, 133.4769, 270);
        private final Pose farToCFlower = p.of(8.245, 47.1825, 180);
        private final Pose farToCFlowerControl1 = p.of(45.2505, 113.8878, 0);
        private final Pose cFlowertoFarStart = p.of(8.245, 47.1825, 180);
        private final Pose cFlowertoFar = p.of(61.2699, 133.7269, 270);
        private final Pose cFlowertoFarControl1 = p.of(49.6724, 115.9023, 0);
    */
    
    public QualsHardware hw;

    //private Servo blocker;
    //private DcMotor intakeFront, intakeBack;
    //private DcMotor shoot;



    private byte pathNum = 0;
    //0 = shoot close, shoot spike mark far, shoot far flower far
    //1 = shoot close, shoot spike mark far, shoot close flower far


    public Path closeToSpike() {
        return Paths.line(startClose, /*spike1Control1, spike1Control2,*/ spikeClose).linear(startClose, spikeClose).with(Constants.foresightConfig.maxPathSpeed.at(0.5));
    }
//    public Path jiggleSpike() {
//        return Paths.line(spikeClose, jiggleJohn).linear(spikeClose, jiggleJohn);
//    }

    public Path jiggleJohn(Pose pos, double jiggleX, double jiggleY) {
        return Paths.line(pos, new Pose(pos.x()+jiggleX, pos.y()+jiggleY, pos.heading())).linear(pos, pos);
    }
    public Path spikeToClose() {
        return Paths.line(spikeClose, startClose).linear(spikeClose, startClose);
    }
    public Path farShoot1Num1() {
        return Paths.curve(spikeClose, farShoot1Num1Control1, farShoot1Num1Control2, farShoot1Num1Control3, farShoot1Num1).linear(spikeClose, farShoot1Num1);
    }
    public Path farToFarFlower() {
        return Paths.curve(farShoot1Num1, farFlowerControl1, farFlower).linear(farShoot1Num1, farFlower);
    }
//    public Path jiggleFarFlower() {
//        return Paths.line(farFlower, jiggleJohn2).linear(farFlower, jiggleJohn2);
//    }
    public Path parkCloseAndFar(){
        return Paths.line(farShoot1Num2, parkFar).linear(farShoot1Num2, parkFar);
    }

//    public Path jiggleCFlower() {
//        return Paths.line(flowerClose, jiggleJohnFlowerClose).linear(farFlower, jiggleJohnFlowerClose);
//    }

    public Path farShoot2() {
        return Paths.curve(farFlower, farShoot1Num2Control1, farShoot1Num2).linear(farFlower, farShoot1Num2);
    }

////////////////////////////////////////////////

    public Path startToFlowerClose(){
        return Paths.curve(startClose, flowerCloseControl, flowerClose).linear(startClose, flowerClose);
    }
    public Path flowerCloseToStart() {
        return Paths.line(flowerClose, startClose).linear(flowerClose, startClose);
    }
    public Path parkClose() {
        return Paths.curve(startClose, parkCloseControl, parkClose).linear(startClose, parkClose);
    }

////////////////////////////////////////////////
    public Path startFarToFlowerFar() {
        return Paths.curve(startFar, farFlower2Control1, farFlower2Control2, farFlower2Control3, farFlower).linear(startFar, farFlower);
    }
    public Path flowerFarToShoot() {
        return Paths.curve(farFlower, farShoot2Num1Control, farShoot2Num1).linear(farFlower, farShoot2Num1);
    }
    public Path shootToIntakePreloads() {
        return Paths.curve(farShoot2Num1, farFlower2Control3, preloadIntakeControl, preloadIntake).linear(farShoot2Num1, preloadIntake).with(Constants.foresightConfig.maxPathSpeed.at(0.5));
    }
    public Path intakePreloadsToShoot() {
        return Paths.curve(preloadIntake, preloadIntakeControl, farFlower2Control3, farShoot2Num1).linear(preloadIntake, farShoot2Num1);
    }
    public Path shootToPark() {
        return Paths.curve(farShoot2Num1, farFlower2Control3, parkFar).linear(farShoot2Num1, parkFar);
    }
    public QualsMasterAuto(int autoNum) { // 0=close, 1=close and far, 2=far
        Scheduler.reset();
        hw = new QualsHardware(hardwareMap);
        follower = Constants.create(hardwareMap);
        follower.setPose(startFar);
        follower.update();
    }

    public void runAuto(int autoNum) {
        switch(autoNum) {
            case 0:
                follower.setPose(startClose);
                schedule(autoRoutineClose());
                break;
            case 1:
                follower.setPose(startClose);
                schedule(autoRoutineCloseAndFar());
                break;
            case 2:
                follower.setPose(startFar);
                schedule(autoRoutineFar());
                break;
            default:
                throw new RuntimeException("Auto routine scheduled in auto constructor is not 0, 1, or 2");
        }
    }

    public void loop() {
        follower.update();
        Scheduler.execute();
        //setTurretPosition();
        telemetry.addLine("pos:" + follower.pose().x() + ", " + follower.pose().y() + ", " + follower.pose().heading());
    }

    private Command autoRoutineFar() {
        return sequential(
            block(true),
            flower(false),
            //delays the flower mechanism to drop during path
                parallel(
                  sequential(
                      waitMs(500),
                      flower(true),
                      setIntakePower(1)
                  ),
                    follow(follower, startFarToFlowerFar())
                ),
            waitMs(2000),
            flower(false),
            setIntakePower(0),

            follow(follower, flowerFarToShoot()),
            shootSequence(1, 1480),

            setIntakePower(1),
            block(true),
            follow(follower, shootToIntakePreloads()),
            waitMs(1000),
            setIntakePower(0),

            follow(follower, intakePreloadsToShoot()),
            shootSequence(1, 1480),
            setIntakePower(0),
            setOuttakeVelocity(0),

            follow(follower, shootToPark())
        );
    }
    private Command autoRoutineClose() {
        return sequential(
                //  preloads
                block(true),
                flower(false),
                shootSequence(0, 1400), //shoot preloads
                flower(true),

                follow(follower, startToFlowerClose()),
                waitMs(500),
                //follow(follower, jiggleCFlower()),
                waitMs(2000),
                follow(follower, flowerCloseToStart()),
                shootSequence(0, 1400),

                flower(false),
                follow(follower, closeToSpike()), //drive to spike
                waitMs(1500),
                //follow(follower, jiggleSpike()), //move a bit to better intake
                waitMs(1500),
                follow(follower, spikeToClose()),
                shootSequence(0, 1400),

                follow(follower, parkClose())



        );
    }
    private Command autoRoutineCloseAndFar() {
        return sequential(
                //  preloads
                block(true),
                flower(false),
                shootSequence(0, 1400), //shoot preloads

                // spike mark intake
                follow(follower, closeToSpike()), //drive to spike
                waitMs(1500),
                //follow(follower, jiggleSpike()), //move a bit to better intake
                waitMs(1500),

                // far shoot 1
                follow(follower, farShoot1Num1()), //go to the shoot pos
                setIntakePower(0),
                shootSequence(0.5, 1400), //shoot balls

                // flower intake
                flower(true), //lower flower mechanism
                setIntakePower(1),
                follow(follower, farToFarFlower()), //go to flower to intake
                waitMs(500),
                //follow(follower, jiggleFarFlower()), //move a bit to better intake
                waitMs(2000),

                // far shoot pos 2
                follow(follower, farShoot2()), // go to next shooting pos
                flower(false),
                shootSequence(0.2, 1400), // shoot last balls

                // park
                follow(follower, parkCloseAndFar()) // park
         );

    }

    private Command setIntakePower(float power) {
        return instant(() -> hw.setIntakeMotors(power));
    }

    private Command block(boolean blocking) {
        return instant(() ->  hw.blocker.setPosition(blocking ? 0 : 1));
    }
    private Command flower(boolean intaking) {
        return instant(() -> hw.flowerSetPosition(intaking, 0.15, 0.64));
    }

    private Command setOuttakeVelocity(int velocity) {
        return instant(() -> hw.runOuttake(true, 1, velocity));
    }
    private Command shootSequence (double turretPos, int vel) {
        return sequential(
                setTurrentPositionManual(turretPos),
                outtakeWait(vel),
                setOuttakeVelocity(1000),
                waitMs(500),
                block(true)
                );
    }
    private Command setTurretPosition() {
        return instant(() -> hw.turretSetPosition(follower.pose()));
    }
    private Command setTurrentPositionManual(double pos) {
        return instant(() -> hw.turretRight.setPosition(pos));
    }

    //set outtake velocity and wait til close enough
    private Command outtakeWait(int velocity) {
        return sequential(
                setOuttakeVelocity(velocity),
                waitUntil(() -> hw.outtake.getVelocity() >= velocity - 100),
                setOuttakeVelocity(velocity+400),
                block(false),
                waitMs(1500),
                block(true)
        );

    }
}