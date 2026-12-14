package org.firstinspires.ftc.teamcode.ScrimmageSturf;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@TeleOp
public class QualsBotTele extends LinearOpMode{

    @Override
    public void runOpMode() throws InterruptedException {
        QualsHardware hw = new QualsHardware(hardwareMap);
        waitForStart();

        // drive el robo
        while (opModeIsActive()) {
            float ctrlX = gamepad1.left_stick_x;
            float ctrlY = gamepad1.left_stick_y;
            float ctrlYaw = gamepad1.right_stick_x;
            hw.runDrive(ctrlX, ctrlY, ctrlYaw);


            boolean intakeBtn = gamepad1.left_trigger>0.1 || gamepad2.left_trigger>0.1;
            boolean flushBtn = gamepad1.b || gamepad2.b;
            float intakePower = 1;
            hw.runIntake(intakeBtn, flushBtn, intakePower);

            boolean outtakeBtn = gamepad1.a || gamepad2.a;
            hw.runOuttake(outtakeBtn, 1, 1400, 1650);
            if(!intakeBtn && !flushBtn && !outtakeBtn) {
                hw.setIntakeMotors(0);
            }

            boolean servoBtn = gamepad1.y;
            hw.turretTestSetPosition(servoBtn);

            boolean flowerBtn = gamepad1.dpad_down;
            hw.flowerTestSetPosition(flowerBtn);

            telemetry.addData("outtake speed", hw.outtake.getVelocity());
            telemetry.update();


        }

    }
}
