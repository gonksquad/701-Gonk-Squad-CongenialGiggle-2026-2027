package org.firstinspires.ftc.teamcode.qualifierSturf;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.PedroPathing.Constants;

@Autonomous
public class QualsAutoFar extends LinearOpMode{


    @Override
    public void runOpMode() {
        Scheduler.reset();
        QualsMasterAuto qma = new QualsMasterAuto(2);
        qma.hw = new QualsHardware(hardwareMap);
        qma.follower = Constants.create(hardwareMap);
        qma.follower.update();

        waitForStart();

    }
}
