package org.firstinspires.ftc.teamcode.TesteEasyStack;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.other.Chave;
import org.firstinspires.ftc.teamcode.other.CurvaBezier;
import org.firstinspires.ftc.teamcode.other.RobotContainer;

import dev.easyfamily.EasyStack.dashboard.EasyDash;
import dev.easyfamily.EasyStack.gamepad.EasyGamepad;
import dev.easyfamily.EasyStack.geometry.EasyPose2d;
import dev.easyfamily.EasyStack.license.EasyLicense;

@Autonomous(name = "Autônomo Vemelho Direito")
public class TesteAuto extends LinearOpMode {
    private EasyGamepad pad;
    private RobotContainer robo;

    @Override
    public void runOpMode() throws InterruptedException {
        EasyLicense.setKey(new Chave().getChave());
        pad = new EasyGamepad(gamepad1);
        robo = new RobotContainer(hardwareMap,pad,new EasyGamepad(gamepad2),telemetry);
        this.robo.setInitialPose(new EasyPose2d(342.9,213.36,-Math.PI));
        ElapsedTime timer = new ElapsedTime();
        waitForStart();
        timer.startTime();
        int i = 0;
        CurvaBezier curva = new CurvaBezier(new EasyPose2d(342.9,213.36,-Math.PI),robo.estacionarVermelho,new EasyPose2d(335.6,0,0));
        while (opModeIsActive()){
            robo.seguirLinha(curva);
            robo.update();
            EasyDash.pose(robo.getPose());
            EasyDash.tick();
            telemetry.addData("Pose",robo.getPose());
            telemetry.update();
        }
    }
}
