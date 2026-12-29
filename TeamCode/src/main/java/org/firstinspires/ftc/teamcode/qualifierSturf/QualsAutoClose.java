package org.firstinspires.ftc.teamcode.qualifierSturf;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.PedroPathing.Constants;

@Autonomous
public class QualsAutoClose extends LinearOpMode{


    @Override
    public void runOpMode() {
        Scheduler.reset();
        QualsMasterAuto qma = new QualsMasterAuto(hardwareMap);

        waitForStart();
        qma.runAuto(0);
        while(opModeIsActive()){
            qma.follower.update();
            Scheduler.execute();

            telemetry.addLine("pos:" + qma.follower.pose().x() + ", " + qma.follower.pose().y() + ", " + qma.follower.pose().heading());

        }

    }
}
