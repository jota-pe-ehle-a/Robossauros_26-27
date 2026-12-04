package org.firstinspires.ftc.teamcode.TesteEasyStack;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Chassi;

import dev.easyfamily.EasyStack.gamepad.EasyGamepad;

@TeleOp(name = "Teste das Portas do Chassi")
public class TesteDePorta extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        Chassi drive = new Chassi();
        drive.init(hardwareMap);
        EasyGamepad pad = new EasyGamepad(gamepad1);
        waitForStart();
        while (opModeIsActive()){
            pad.update();
            drive.getMotores()[0].setPower(pad.a()? 1:0); // A = mFE
            drive.getMotores()[1].setPower(pad.b()? 1:0); // B = mFD
            drive.getMotores()[2].setPower(pad.x()? 1:0); // X = mTE
            drive.getMotores()[3].setPower(pad.y()? 1:0); // Y = mTD
        }
    }
}
