package org.firstinspires.ftc.teamcode.qualifierSturf;


import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;

import org.firstinspires.ftc.teamcode.PedroPathing.Constants;

@TeleOp
public class QualsBotTele extends LinearOpMode{

    @Override
    public void runOpMode() throws InterruptedException {

        QualsHardware hw = new QualsHardware(hardwareMap);
        waitForStart();
        hw.follower = Constants.create(hardwareMap);
        hw.follower.setPose(hw.startPos);
        hw.follower.update();
        hw.initTeleConstants(true);

        // drive el robo
        while (opModeIsActive()) {
            float ctrlX = gamepad1.left_stick_x;
            float ctrlY = gamepad1.left_stick_y;
            float ctrlYaw = gamepad1.right_stick_x;
            hw.runDrive(ctrlX, ctrlY, ctrlYaw);


            boolean intakeBtn = gamepad1.left_trigger>0.1 || gamepad2.left_trigger>0.1;
            boolean flushBtn = gamepad1.b || gamepad2.b;
            boolean resetBtn = gamepad1.rightTriggerWasPressed();
            double intakePower = 1;

            boolean flowerBtn = gamepad1.left_bumper || gamepad2.left_bumper;
            hw.runIntake(intakeBtn, flushBtn, flowerBtn, intakePower);

            boolean outtakeBtn = gamepad1.a || gamepad2.a;
            hw.runOuttake(outtakeBtn, 1, 1520);
            if(!intakeBtn && !flushBtn && !outtakeBtn && !flowerBtn) {
                hw.setIntakeMotors(0);
            }

            if(resetBtn) {
                hw.resetOdoPos();
            }

//            boolean servoBtn = gamepad1.y;
//            hw.turretTestSetPosition(servoBtn, 0, 0.5);
            //hw.flowerSetPosition(gamepad1.y, 0.15, 0.64);
            boolean autoAimToggle = gamepad1.dpad_left;
            hw.turretSetPosition(null, autoAimToggle);
            telemetry.addData("pos", "(" + Math.round(hw.botX) + ", " + Math.round(hw.botY) + "), rot = " + Math.round(Math.toDegrees(hw.botRot)));
            telemetry.addData("angle to goal", Math.round(hw.angleToGoal));
            telemetry.addData("outtake speed", hw.outtake.getVelocity());
            telemetry.addData("distance to goal", hw.shootDistance());
            double currentAmps = (hw.floodgateCurrent.getVoltage()/3.3) * 80;
            telemetry.addData("Amperage", currentAmps);
            telemetry.addLine(hw.currentColor + " alliance");
            telemetry.update();


        }

    }
}
