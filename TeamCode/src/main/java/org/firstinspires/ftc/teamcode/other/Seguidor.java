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
        this.poseAtual = this.localizador.getPose();
    }
    private void setPose(EasyPose2d alvo, double velMax){
        this.poseAlvo = alvo;
        this.poseAtual = this.localizador.getPose();
        double theta = this.localizador.getPose().getHeading();

        double deltaX = poseAlvo.getX() - this.poseAtual.getX();
        double deltaY = poseAlvo.getY() - this.poseAtual.getY();
        double deltaR = EasyMathFunctions.normalizeAngle(poseAlvo.getHeading()-this.poseAtual.getHeading());

        double max = Math.max(
                Math.abs(deltaX),
                Math.abs(deltaY)
        );

        double vx = 0;
        double vy = 0;

        if (max > 1e-6) {
            vx = velMax * deltaX / max;
            vy = velMax * deltaY / max;
        }

        this.chassi.autoMove(vx, vy, -deltaR * this.kR, theta).schedule();
    }
    public void seguirLinha(CurvaBezier bezier){

        if(config == Config.PARADO){
            config = Config.AUTONOMO;
            bezier.resetarOProgresso();
        }
        double t = bezier.getTaxaDeProgresso();

        EasyPose2d atual = localizador.getPose();
        EasyPose2d alvo = bezier.getPonto(t);

        if(t < 1.0 && distanciaXY(atual, alvo) < 1.0){
            bezier.atualizarTaxaDeProgresso(true);
            t = bezier.getTaxaDeProgresso();
            alvo = bezier.getPonto(t);
        }
        if(t >= 1.0){
            if(finalizarTrajetoria(alvo)){
                return;
            }
        }
        double distancia = distanciaXY(atual, alvo);
        double velocidade = EasyMathFunctions.clamp(distancia * 0.1, 0.1, 0.3);

        this.setPose(alvo, velocidade);
    }
    public EasyCommand update(){
        this.poseAtual = this.localizador.getPose();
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
        this.setPose(pose,1);
    }
    public boolean atPose(EasyPose2d pose, double toleranciaX,double toleranciaY, double toleranciaR){
        return this.localizador.atPose(pose,toleranciaX,toleranciaY,toleranciaR);
    }
    public EasyPose2d getPose(){
        return this.poseAtual;
    }
    public void stop(){
        this.chassi.stop().schedule();
    }
    private double distanciaXY(EasyPose2d pose1, EasyPose2d pose2){
        return Math.hypot(pose2.getX() - pose1.getX(), pose2.getY() - pose1.getY());
    }
    private boolean finalizarTrajetoria(EasyPose2d destino){
        if(this.localizador.atPose(destino, 1.0, 1.0, Math.toRadians(3))){
            this.chassi.stop().schedule();
            this.config = Config.PARADO;
            return true;
        }
        return false;
    }
}
