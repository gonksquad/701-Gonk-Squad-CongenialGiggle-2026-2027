package org.firstinspires.ftc.teamcode.qualifierSturf;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

//import com.pedropathing.follower.Follower;
//import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

public class QualsHardware {

    public AnalogInput floodgateCurrent;

    public DcMotor frontRight, frontLeft, backRight, backLeft;
    public DcMotor intakeFront, intakeBack;
    public DcMotorEx outtake;
    public Servo blocker;
    public Servo turretLeft, turretRight;
    public Servo flowerLeft, flowerRight;

    public double botX, botY, botRot; // rot in radians
    public Follower follower;
    private Pose robotPos;
    public double angleToGoal;
    public double lastAngleToGoal = 0;
    public boolean autoAiming = true;
    public String currentColor;
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose goalPosCloseRed = p.of(55, 55, 0);//55.5, 45, 0);
    private final Pose goalPosFarRed = p.of(59, 89, 0);
    private final Pose goalPosCloseBlue = p.of(144-72, 55, 0);//55.5, 45, 0);
    private final Pose goalPosFarBlue = p.of(144-72, 89, 0);

    private Pose goalPosClose = p.of(0, 0, 0);//55.5, 45, 0);
    private Pose goalPosFar = p.of(0, 0, 0);
    private Pose currentAimPose = p.of(0,0,0);
    private int halfFieldTolerance = 5; // used to not make robot jitter when at halfway point

    public final Pose startPos = p.of(5.5, 7.5, 90);
    public final Pose resetPosRed = p.of(35, 72, 0);
    public final Pose resetPosBlue = p.of(100, 72, 180);

    public Pose resetPos = p.of(0, 0, 0);

    ElapsedTime waitToOuttakeTimer = new ElapsedTime();
    ElapsedTime autoAimToggleWait = new ElapsedTime();
    public QualsHardware(HardwareMap hardwareMap) {

        floodgateCurrent = hardwareMap.get(AnalogInput.class, "floodgateCurrent");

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
            intakeBack.setDirection(DcMotorSimple.Direction.FORWARD);

        blocker = hardwareMap.get(Servo.class, "blocker");

        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
            outtake.setDirection(DcMotorSimple.Direction.REVERSE);

        turretLeft = hardwareMap.get(Servo.class, "turretLeft");
            turretLeft.setDirection(Servo.Direction.REVERSE);
        turretRight = hardwareMap.get(Servo.class, "turretRight");
            turretRight.setDirection(Servo.Direction.REVERSE);

        flowerLeft = hardwareMap.get(Servo.class, "flowerLeft");
            flowerLeft.setDirection(Servo.Direction.FORWARD);
        flowerRight = hardwareMap.get(Servo.class, "flowerRight");
            flowerRight.setDirection(Servo.Direction.REVERSE);
    }

    public void runDrive(double ctrlX, double ctrlY, double ctrlYaw) {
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

            frontLeft.setPower(flPwr / denominator * -0.75);
            frontRight.setPower(frPwr / denominator * -0.75);
            backLeft.setPower(blPwr / denominator * -0.75);
            backRight.setPower(brPwr / denominator * -0.75);
    }

    public void runIntake(boolean intakeBtn, boolean flushBtn, boolean flowerBtn, double power) {
        power = Math.max(-1, Math.min(power, 1)); // clamp between -1 and 1
        if(flowerBtn) {
            setIntakeMotors(power);
            flowerSetPosition(true, 0.15, 0.64);
        } else if (intakeBtn) {
            flowerSetPosition(false, 0.15, 0.64);
            setIntakeMotors(power);
        } else if (flushBtn) {
            flowerSetPosition(false, 0.15, 0.64);
            setIntakeMotors(-power);
        } else {
            flowerSetPosition(false, 0.15, 0.64);
        }
    }
    public void runOuttake ( boolean outtakeBtn, double intakePower, int outtakeVel)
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
                //outtake.setVelocity(1200);
                outtake.setVelocity(0);
            }
        }


        public void setIntakeMotors(double power) {
            intakeFront.setPower(power);
            intakeBack.setPower(power);
        }
        public void turretTestSetPosition(boolean servoBtn, double limLeft, double limRight) {
            double position = (Boolean.compare(servoBtn, true) + 1) * (limRight - limLeft) + limLeft; // bounds between limleft and right
            position = Math.max(limLeft, Math.min(position, limRight)); //0 <= position <= 1
            //turretLeft.setPosition(position);
            turretRight.setPosition(position);
        }
        public void flowerSetPosition(boolean flowerBtn, double limLeft, double limRight) {
            double position = (Boolean.compare(flowerBtn, true) + 1) * (limRight - limLeft) + limLeft; // bounds between limleft and right rlly complicated because i dont feel like making up a reason
            position = Math.max(limLeft, Math.min(position, limRight)); //0 <= position <= 1

            flowerLeft.setPosition(position);
            flowerRight.setPosition(position);
        }

        public void updateFollower() {
            follower.update();
            robotPos = follower.pose();
            botX = robotPos.x();
            botY = robotPos.y();
            botRot = robotPos.heading();
        }
        public void initTeleConstants(boolean redAlliance){
            if(redAlliance) {
                currentColor = "Red";
                goalPosClose = goalPosCloseRed;
                goalPosFar = goalPosFarRed;
                resetPos = resetPosRed;
            } else {
                currentColor = "Blue";
                goalPosClose = goalPosCloseBlue;
                goalPosFar = goalPosFarBlue;
                resetPos = resetPosBlue;
            }
        }
        public void turretSetPosition(Pose robotPosOverride, boolean autoAimToggle) {
            if(autoAimToggle && autoAimToggleWait.milliseconds()>500) {
                autoAiming = !autoAiming;
                autoAimToggleWait.reset();
            }

            updateFollower();
            if(robotPosOverride != null) {
                botX = robotPosOverride.x();
                botY = robotPosOverride.y();
                botRot = robotPosOverride.heading();
            }
            //(in radians) ex: 90deg = face straight ahead, 0deg = face directly right
            if(botY > 72 + halfFieldTolerance) { //field halfway point
                angleToGoal = Math.atan2((botY-goalPosFar.y()), botX-goalPosFar.x());
                currentAimPose = goalPosFar;
                halfFieldTolerance = -24;
            } else {
                angleToGoal = Math.atan2((botY-goalPosClose.y()), botX-goalPosClose.x());
                currentAimPose = goalPosClose;
                halfFieldTolerance = 24;
            }

            //convert to degrees
            angleToGoal = -Math.toDegrees(angleToGoal);

            //(still in radians) 0deg = face turret straight, -90deg = right, 90deg = left
            angleToGoal += Math.toDegrees(botRot)-90;
            if(autoAiming) {
                if(Math.abs(lastAngleToGoal-angleToGoal)>0.1d) {
                    turretRight.setPosition((-angleToGoal / 180d) + 1);
                    lastAngleToGoal = angleToGoal;
                }
            } else {
                turretRight.setPosition(0.5);
            }
        }
        public double shootDistance(){
            double x = Math.abs(robotPos.x()-currentAimPose.x());
            double y = Math.abs(robotPos.y()-currentAimPose.y());
            return Math.sqrt(Math.pow(x,2) + Math.pow(y,2));
        }
        public void resetOdoPos() {
            follower.setPose(resetPos);
        }

    }
