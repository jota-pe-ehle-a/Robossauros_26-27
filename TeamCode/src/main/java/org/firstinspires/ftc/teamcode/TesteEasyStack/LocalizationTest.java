package org.firstinspires.ftc.teamcode.TesteEasyStack;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.other.Chave;
import org.firstinspires.ftc.teamcode.subsystems.Localizador;

import dev.easyfamily.EasyStack.dashboard.EasyDash;
import dev.easyfamily.EasyStack.hardware.Sensors.EasyRevIMU;
import dev.easyfamily.EasyStack.license.EasyLicense;

@Disabled
@TeleOp(name = "Localization test")
public class LocalizationTest extends LinearOpMode {
    Localizador localizador = new Localizador();
    EasyRevIMU imu;
    @Override
    public void runOpMode() throws InterruptedException {
        EasyLicense.setKey(new Chave().getChave());
        localizador.init(hardwareMap);
        imu = new EasyRevIMU(hardwareMap,"imu", RevHubOrientationOnRobot.LogoFacingDirection.UP, RevHubOrientationOnRobot.UsbFacingDirection.LEFT);
        imu.init();
        waitForStart();
        while(opModeIsActive()){
            localizador.updatePosition();
            EasyDash.pose(localizador.getPose());
            EasyDash.tick();
        }
    }
}
