package org.firstinspires.ftc.teamcode.ScrimmageSturf;

//import static com.pedropathing.ivy.Scheduler.schedule;
//import static com.pedropathing.ivy.groups.Groups.sequential;
//import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

//import com.pedropathing.api.Paths;
//import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

//import com.pedropathing.follower.Follower;
//import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.PedroPathing.Constants;

public class QualsHardware {

    public DcMotor frontRight, frontLeft, backRight, backLeft;
    public DcMotor intakeFront, intakeBack;
    public DcMotorEx outtake;
    public Servo blocker;
    public Servo turretLeft, turretRight;
    public Servo flowerLeft, flowerRight;

    public double botX, botY, botRot; // rot in radians
    //    private Follower follower;
//    private Pose robotPose;
    private boolean odoTravel = false;

    //    public void startFollower(Pose start) {
//        follower = Constants.create(hardwareMap);
//        follower.setPose(start);
//        follower.update();
//    }
    ElapsedTime waitToOuttakeTimer = new ElapsedTime();
    public QualsHardware(HardwareMap hardwareMap) {

        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        //frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        backRight = hardwareMap.get(DcMotor.class, "backRight");
            backRight.setDirection(DcMotorSimple.Direction.REVERSE);
            backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
            //backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
            backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intakeFront = hardwareMap.get(DcMotor.class, "intakeFront");
            intakeFront.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeBack = hardwareMap.get(DcMotor.class, "intakeBack");
            intakeBack.setDirection(DcMotorSimple.Direction.REVERSE);

        blocker = hardwareMap.get(Servo.class, "blocker");

        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
            outtake.setDirection(DcMotorSimple.Direction.FORWARD);

        turretLeft = hardwareMap.get(Servo.class, "turretLeft");
            turretLeft.setDirection(Servo.Direction.FORWARD);
        turretRight = hardwareMap.get(Servo.class, "turretRight");
            turretRight.setDirection(Servo.Direction.REVERSE);

        flowerLeft = hardwareMap.get(Servo.class, "flowerLeft");
            flowerLeft.setDirection(Servo.Direction.FORWARD);
        flowerRight = hardwareMap.get(Servo.class, "flowerRight");
            flowerRight.setDirection(Servo.Direction.REVERSE);

    }

    public void runDrive(double ctrlX, double ctrlY, double ctrlYaw) {
        if (odoTravel) {
//            odoTravel = follower.following();
        } else {
            if (Math.abs(ctrlY) < 0.1) {
                ctrlY = 0;
            }
            if (Math.abs(ctrlX) < 0.1) {
                ctrlX = 0;
            }
            if (Math.abs(ctrlYaw) < 0.1) {
                ctrlYaw = 0;
            } else if (Math.abs(ctrlYaw) < 0.5) {
                ctrlYaw = Math.signum(ctrlYaw) * 0.35;
            }

            double flPwr = ctrlY - ctrlYaw - ctrlX;
            double frPwr = ctrlY + ctrlYaw + ctrlX;
            double blPwr = ctrlY - ctrlYaw + ctrlX;
            double brPwr = ctrlY + ctrlYaw - ctrlX;

            double denominator = Math.max(Math.max(Math.max(flPwr, frPwr), Math.max(blPwr, brPwr)), 1);

            frontLeft.setPower(flPwr / denominator * 0.75);
            frontRight.setPower(frPwr / denominator * 0.75);
            backLeft.setPower(blPwr / denominator * 0.75);
            backRight.setPower(brPwr / denominator * 0.75);
        }


//        follower.update();
//        robotPose = follower.pose();
//        botX = robotPose.x();
//        botY = robotPose.y();
//        botRot = robotPose.heading();
    }

    public void runIntake(boolean intakeBtn, boolean flushBtn, double power) {
        if (intakeBtn) {
            power = Math.max(-1, Math.min(power, 1)); // clamp between -1 and 1

            setIntakeMotors(power);
        } else if (flushBtn) {
            setIntakeMotors(-power);
        }
    }
        public void runOuttake ( boolean outtakeBtn, double intakePower, double outtakeWaitMillisecs, int outtakeVel)
        {
            if (outtakeBtn) {
                outtake.setVelocity(outtakeVel);
                if (outtake.getVelocity() > outtakeVel-150) { // unblocks 200 milliseconds early
                    int blockerPos = Boolean.compare(outtakeBtn, true) + 1; // pos 0 = blocked, pos 1 = unblocked
                    blocker.setPosition(blockerPos);
                    if (outtake.getVelocity() > outtakeVel-50) {
                        intakePower = Math.max(-1, Math.min(intakePower, 1)); // clamp between -1 and 1
                        setIntakeMotors(intakePower);
                    }
                }
                /*if (waitToOuttakeTimer.milliseconds() > outtakeWaitMillisecs - 300) { // unblocks 200 milliseconds early
                    int blockerPos = Boolean.compare(outtakeBtn, true) + 1; // pos 0 = blocked, pos 1 = unblocked
                    blocker.setPosition(blockerPos);
                    if (waitToOuttakeTimer.milliseconds() > outtakeWaitMillisecs) {

                        intakePower = Math.max(-1, Math.min(intakePower, 1)); // clamp between -1 and 1
                        setIntakeMotors(intakePower);
                    }
                }*/
            } else {
                waitToOuttakeTimer.reset();
                blocker.setPosition(0); // blocked
                outtake.setVelocity(1200);
            }
        }


        public void setIntakeMotors(double power) {
            intakeFront.setPower(power);
            intakeBack.setPower(power);
        }
        public void turretTestSetPosition(boolean servoBtn) {
            int position = Boolean.compare(servoBtn, true) + 1;
            position = Math.max(0, Math.min(position, 1)); //0 <= position <= 1

            turretLeft.setPosition(position);
            turretRight.setPosition(position);
        }
        public void flowerTestSetPosition(boolean flowerBtn) {
            int position = Boolean.compare(flowerBtn, true) + 1;
            position = Math.max(0, Math.min(position, 1)); //0 <= position <= 1

            turretLeft.setPosition(position);
            turretRight.setPosition(position);
        }
//    public void setOdoTravel(Pose endPos) {
//        odoTravel = true;
//        schedule(lineToPos(endPos));
//    }
//
//    private Command lineToPos(Pose endPos) {
//        return sequential(
//            follow(follower, Paths.line(follower.pose(), endPos))
//            );}

    }
