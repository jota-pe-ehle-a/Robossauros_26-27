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
    private final double lookaheadDistance = 1.0;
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

        double max = Math.hypot(deltaX,deltaY);

        double vx = 0;
        double vy = 0;

        if (max > 1e-6) {
            vx = velMax * deltaX / max;
            vy = velMax * deltaY / max;
        }

        this.chassi.autoMove(vx, vy, -deltaR * this.kR, theta);
    }
    public void seguirLinha(CurvaBezier bezier){

        if(config == Config.PARADO){
            config = Config.AUTONOMO;
            bezier.resetarOProgresso();
        }

        EasyPose2d atual = localizador.getPose();

        int indiceMaisProximo = this.encontrarPontoMaisProximo(bezier, atual);

        bezier.setIndiceProgresso(indiceMaisProximo);

        EasyPose2d destinoFinal = bezier.getPontoPorIndice(bezier.getQuantidadePontos()-1);

        if(finalizarTrajetoria(destinoFinal)){
            return;
        }

        EasyPose2d alvo = encontrarLookahead(bezier, indiceMaisProximo);

        double distancia = distanciaXY(atual, alvo);

        double velocidade = EasyMathFunctions.clamp(distancia * .1, 0.1, 0.4);

        this.setPose(alvo, velocidade);
    }
    public EasyCommand update(){
        if(poseAlvo!=null){
            this.setPose(poseAlvo,0.7);
        }
        this.poseAtual = this.localizador.getPose();
        return this.localizador.update();

    }
    public void seguirTeleOp(EasyGamepad pad){
        if (this.config == Config.TELE_OP){
            this.chassi.teleOpMove(pad.leftStickX(), pad.leftStickY(), pad.rightStickX());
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
    private int encontrarPontoMaisProximo(
            CurvaBezier bezier,
            EasyPose2d atual
    ){
        int inicio = bezier.getIndiceProgresso();

        int fim = Math.min(
                inicio + 1,
                bezier.getQuantidadePontos()-1
        );

        int melhorIndice = inicio;
        double menorDistancia = Double.MAX_VALUE;

        for(int i = inicio; i <= fim; i++){

            EasyPose2d ponto = bezier.getPontoPorIndice(i);

            double distancia = distanciaXY(atual, ponto);

            if(distancia < menorDistancia){
                menorDistancia = distancia;
                melhorIndice = i;
            }
        }

        return melhorIndice;
    }

    private EasyPose2d encontrarLookahead(
            CurvaBezier bezier,
            int indiceInicial
    ){
        double distanciaAcumulada = 0;

        EasyPose2d anterior =
                bezier.getPontoPorIndice(indiceInicial);

        for(int i = indiceInicial + 1;
            i < bezier.getQuantidadePontos();
            i++){

            EasyPose2d atual =
                    bezier.getPontoPorIndice(i);

            distanciaAcumulada += distanciaXY(
                    anterior,
                    atual
            );

            if(distanciaAcumulada >= lookaheadDistance){
                return atual;
            }

            anterior = atual;
        }

        return bezier.getPontoPorIndice(
                bezier.getQuantidadePontos()-1
        );
    }
}
