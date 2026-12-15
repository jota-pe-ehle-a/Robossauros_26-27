package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "TeleOp")
public class TeleOp2026 extends LinearOpMode {
    Robot robot;
    Armazenamento armazenamento;
    @Override
    public void runOpMode() throws InterruptedException {
        armazenamento = new Armazenamento(hardwareMap.appContext);
        robot = new Robot(hardwareMap,armazenamento.lerPose(),gamepad1,gamepad2);
        telemetry.addData("Pose[x,y,heading]","["+robot.getPose().x()+","+robot.getPose().y()+","+Math.toDegrees(robot.getPose().heading())+"]");
        telemetry.update();
        waitForStart();
        while (opModeIsActive()){
            robot.update();
        }
    }
}
