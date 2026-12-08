package org.firstinspires.ftc.teamcode.TesteEasyStack;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.other.Chave;
import org.firstinspires.ftc.teamcode.other.CurvaBezier;
import org.firstinspires.ftc.teamcode.other.RobotContainer;

import dev.easyfamily.EasyStack.Commands.EasyCommand;
import dev.easyfamily.EasyStack.dashboard.EasyDash;
import dev.easyfamily.EasyStack.gamepad.EasyGamepad;
import dev.easyfamily.EasyStack.geometry.EasyPose2d;
import dev.easyfamily.EasyStack.license.EasyLicense;
import dev.easyfamily.EasyStack.trajectory.EasyTrajectoryConfig;
import dev.easyfamily.EasyStack.trajectory.EasyTrajectoryGenerator;

@Autonomous(name = "Autônomo Vemelho Direito")
public class TesteAuto extends LinearOpMode {
    private EasyGamepad pad;
    private RobotContainer robo;

    @Override
    public void runOpMode() throws InterruptedException {
        EasyLicense.setKey(new Chave().getChave());
        pad = new EasyGamepad(gamepad1);
        robo = new RobotContainer(hardwareMap,pad,new EasyGamepad(gamepad2),telemetry);
        robo.setInitialPose(new EasyPose2d(135,60,-Math.PI));
        ElapsedTime timer = new ElapsedTime();
        waitForStart();
        timer.startTime();
        boolean reseted = false;
        int i = 0;
        CurvaBezier linha = new CurvaBezier(robo.getPose(),robo.atirarVermelhoDir);
        CurvaBezier curva = null;
        while (opModeIsActive()){
            robo.update();
            robo.telemetry();
            EasyDash.tick();
            switch (i){
                case 0:
                    robo.seguirLinha(linha);
                    if(linha.getTaxaDeProgresso()>=.99){
                        i++;
                    }
                    if(robo.getPose().getY()<40){
                        robo.atirar();
                    }
                    break;
                case 1:
                    if(!reseted){
                        timer.reset();
                        reseted = true;
                    }
                    robo.stop();
                    robo.atirar();
                    if(timer.milliseconds() >= 6000){
                        robo.getScheduler().cancelAll();
                        i++;
                    }
                    break;
                case 2:
                    if(curva==null){
                        curva = new CurvaBezier(robo.getPose(),robo.estacionarVermelho,new EasyPose2d(robo.estacionarVermelho.getX(),robo.estacionarVermelho.getY()+10,robo.estacionarVermelho.getHeading()));
                        break;
                    }
                    robo.seguirLinha(curva);
                    if (curva.getTaxaDeProgresso()>=.99) {
                        robo.stop();
                        i = -1;
                    }
                    break;
                default:
                    robo.stop();
                    return;
            }
        }
    }
}
