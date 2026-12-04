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
    private ElapsedTime timer;

    @Override
    public void runOpMode() throws InterruptedException {
        EasyLicense.setKey(new Chave().getChave());
        pad = new EasyGamepad(gamepad1);
        robo = new RobotContainer(hardwareMap,pad,new EasyGamepad(gamepad2),telemetry);
        this.robo.setInitialPose(new EasyPose2d(320.04,213.36,-Math.PI));
        waitForStart();
        timer.startTime();
        boolean reseted = false;
        int i = 0;
        CurvaBezier curva = new CurvaBezier(robo.atirarVermelhoDir,new EasyPose2d(182.88,91.44,0),robo.estacionarVermelho);
        while (opModeIsActive()){
            switch (i){
                case 0:
                    robo.irParaPose(robo.atirarVermelhoDir);
                    if(robo.atPose(robo.atirarVermelhoDir)){
                        i++;
                        break;
                    }
                case 1:
                    robo.stop();
                    if(!reseted){timer.reset();}
                    robo.atirar().schedule();
                    if(timer.milliseconds() >= 5000){
                        robo.atirar().end(true);
                        i++;
                        break;
                    }
                case 2:
                    robo.seguirLinha(curva);
                    if (curva.getTaxaDeProgresso() >= 0.99) {
                        robo.stop();
                        i = -1;
                        break;
                    }
                default:
                    break;
            }
            robo.update();
            EasyDash.pose(robo.getPose());
            EasyDash.tick();
        }
    }
}
