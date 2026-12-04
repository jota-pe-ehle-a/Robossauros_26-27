package org.firstinspires.ftc.teamcode.TesteEasyStack;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


import org.firstinspires.ftc.teamcode.other.RobotContainer;

import dev.easyfamily.EasyStack.gamepad.EasyGamepad;
import dev.easyfamily.EasyStack.geometry.EasyPose2d;
import dev.easyfamily.EasyStack.license.EasyLicense;

@TeleOp(name = "EasyStack Teste de Movimentação")
public class TesteES extends LinearOpMode {
    final String chave = "ES1-eyJ2IjoxLCJ0ZWFtIjoxNjA0MywiaWF0IjoxNzk1MTEwNzg5LCJleHAiOjE4MDI4ODY3ODl9.MEUCIQDIbT-L9V39-vNwauPrgISHIdEwtnfn9F4igaTveODjkwIgN1WRYSJgz1MJDYSHEC6dJnpzmIm9lqOryJA5qvmdpHs";
    @Override
    public void runOpMode() throws InterruptedException {
        EasyLicense.setKey(chave);
        RobotContainer robo = new RobotContainer(hardwareMap, new EasyGamepad(gamepad1),new EasyGamepad(gamepad2),telemetry);
        robo.setInitialPose(new EasyPose2d());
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