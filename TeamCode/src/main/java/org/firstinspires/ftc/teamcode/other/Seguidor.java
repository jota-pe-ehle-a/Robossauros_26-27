package org.firstinspires.ftc.teamcode.other;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.Chassi;
import org.firstinspires.ftc.teamcode.subsystems.Localizador;

import dev.easyfamily.EasyStack.Commands.EasyCommand;
import dev.easyfamily.EasyStack.gamepad.EasyGamepad;
import dev.easyfamily.EasyStack.geometry.EasyPose2d;
import dev.easyfamily.EasyStack.util.EasyMathFunctions;

public class Seguidor {
    private Localizador localizador;
    private Chassi chassi;
    private EasyPose2d poseAlvo;
    private EasyPose2d poseAtual;
    private final double kR = 1/Math.PI;
    private Config config = Config.PARADO;


    public Seguidor(HardwareMap hardwareMap) {
        this.localizador = new Localizador();
        this.localizador.init(hardwareMap);
        this.chassi = new Chassi();
        this.chassi.init(hardwareMap);
    }
    public void setInitialPose(EasyPose2d initialPose){
        this.localizador.setInitialPose(initialPose);
    }
    private void setPose(EasyPose2d alvo, double velMax){
        this.poseAlvo = alvo;
        this.poseAtual = this.localizador.getPose();
        double theta = this.localizador.getPose().getHeading();

        double deltaX = poseAlvo.getX() - this.poseAtual.getX();
        double deltaY = poseAlvo.getY() - this.poseAtual.getY();
        double deltaR = EasyMathFunctions.normalizeAngle(poseAlvo.getHeading()-this.poseAtual.getHeading());

        double max = Math.max(Math.abs(deltaX),Math.abs(deltaY));
        if(this.localizador.atPose(this.poseAlvo,0.005,0.005,0.0005)){
            this.chassi.stop().schedule();
            this.config = Config.PARADO;
            return;
        }
        this.chassi.autoMove(velMax*deltaX/max,velMax*deltaY/max,deltaR*this.kR,theta).schedule();
    }
    public void seguirLinha(CurvaBezier bezier){
        if(config == Config.PARADO){
            this.config = Config.AUTONOMO;
        }
        if (config == Config.AUTONOMO){
            bezier.atualizarTaxaDeProgresso(this.localizador.atPose(bezier.getPonto(bezier.getTaxaDeProgresso()), 0.5, 0.5, Math.PI / 90));
            double t = bezier.getTaxaDeProgresso();
            this.setPose(bezier.getPonto(t), EasyMathFunctions.clamp(Math.sin(Math.PI*t),0.1,0.7) );
        }
    }
    public EasyCommand update(){
        return this.localizador.update();
    }
    public void seguirTeleOp(EasyGamepad pad){
        if (this.config == Config.TELE_OP){
            this.chassi.teleOpMove(pad.leftStickX(), pad.leftStickY(), pad.rightStickX()).schedule();
        }
    }
    public void startTeleOp(){
        this.config = Config.TELE_OP;
    }
    public enum Config{
        TELE_OP,
        AUTONOMO,
        PARADO
    }
    public void irParaPose(EasyPose2d pose){
        this.setPose(pose,0.5);
    }
    public boolean atPose(EasyPose2d pose, double toleranciaX,double toleranciaY, double toleranciaR){
        return this.localizador.atPose(pose,toleranciaX,toleranciaY,toleranciaR);
    }
    public EasyPose2d getPose(){
        return this.poseAtual;
    }
    public void stop(){
        this.chassi.stop();
    }
}
