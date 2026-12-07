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
        EasyCommand atirar = robo.atirar();
        ElapsedTime timer = new ElapsedTime();
        waitForStart();
        timer.startTime();
        boolean reseted = false;
        int i = 0;
        CurvaBezier linha = new CurvaBezier(robo.getPose(),robo.atirarVermelhoDir);
        CurvaBezier curva = new CurvaBezier(robo.atirarVermelhoDir,robo.estacionarVermelho,new EasyPose2d(72,48,0));
        while (opModeIsActive()){
            robo.update();
            robo.telemetry();
            EasyDash.tick();
            switch (i){
                case 0:
                    robo.seguirLinha(linha);
                    EasyDash.trajectory(EasyTrajectoryGenerator.generate(linha.getLinha(), new EasyTrajectoryConfig(1,1)));
                    if(robo.atPose(robo.atirarVermelhoDir)){
                        i++;
                    }
                    break;
                case 1:
                    robo.stop();
                    if(!reseted){
                        timer.reset();
                        reseted = true;
                        atirar.schedule();

                    }
                    if(timer.milliseconds() >= 5000){
                        robo.getScheduler().cancel(atirar);
                        i++;
                    }
                    break;
                case 2:
                    robo.seguirLinha(curva);
                    EasyDash.trajectory(EasyTrajectoryGenerator.generate(curva.getLinha(), new EasyTrajectoryConfig(1,1)));
                    if (robo.atPose(robo.estacionarVermelho)) {
                        robo.stop();
                        i = -1;
                    }
                    break;
                default:
                    robo.stop();
                    break;
            }
        }
    }
}
