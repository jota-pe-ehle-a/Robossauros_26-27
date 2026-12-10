package org.firstinspires.ftc.teamcode.TesteEasyStack;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.other.Chave;
import org.firstinspires.ftc.teamcode.other.RobotContainer;

import dev.easyfamily.EasyStack.gamepad.EasyGamepad;
import dev.easyfamily.EasyStack.geometry.EasyPose2d;
import dev.easyfamily.EasyStack.license.EasyLicense;
import dev.easyfamily.EasyStack.opmode.EasyOpMode;

@Disabled
@TeleOp(name = "Teste OpMode")
public class TesteOpMode extends EasyOpMode {
    RobotContainer robotContainer;
    @Override
    public void initialize() {
        EasyLicense.setKey(new Chave().getChave());
        robotContainer = new RobotContainer(hardwareMap,new EasyGamepad(gamepad1),new EasyGamepad(gamepad2),telemetry);
        robotContainer.setInitialPose(new EasyPose2d());
    }
    @Override
    public void onStart(){
        robotContainer.startTeleOp();
    }

    @Override
    public void onUpdate() {
        robotContainer.updateTeleOp();
        robotContainer.update();
    }
}
