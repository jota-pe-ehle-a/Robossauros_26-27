package org.firstinspires.ftc.teamcode.TesteEasyStack;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


import org.firstinspires.ftc.teamcode.other.Chave;
import org.firstinspires.ftc.teamcode.other.RobotContainer;

import dev.easyfamily.EasyStack.gamepad.EasyGamepad;
import dev.easyfamily.EasyStack.geometry.EasyPose2d;
import dev.easyfamily.EasyStack.license.EasyLicense;

@Disabled
@TeleOp(name = "EasyStack Teste de Movimentação")
public class TesteES extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        EasyLicense.setKey(new Chave().getChave());
        RobotContainer robo = new RobotContainer(hardwareMap, new EasyGamepad(gamepad1),new EasyGamepad(gamepad2),telemetry);
        robo.setInitialPose(new EasyPose2d(135,60,Math.PI));
        waitForStart();
        robo.startTeleOp();
        while (opModeIsActive()){
            robo.updateTeleOp();
            robo.telemetry();
            robo.update();
            if(!opModeIsActive()){
                throw new InterruptedException();
            }
        }
    }
}