package org.firstinspires.ftc.teamcode.other;


import java.util.ArrayList;
import java.util.Arrays;

import dev.easyfamily.EasyStack.geometry.EasyPose2d;
import dev.easyfamily.EasyStack.util.EasyMathFunctions;

public class CurvaBezier {
    private ArrayList<EasyPose2d> poses = new ArrayList<>();
    private ArrayList<EasyPose2d> linha = new ArrayList<>();
    private int i = 0;
    public CurvaBezier(EasyPose2d poseInicial, EasyPose2d poseFinal, EasyPose2d... midPoses){
        double t;
        this.poses.add(poseInicial);
        this.poses.addAll(Arrays.asList(midPoses));
        this.poses.add(poseFinal);
        for(double i = 0; i <= 100; i++){
            t = i/100.0;
            this.linha.add(this.calcularBezier(t));
        }
    }
    public ArrayList<EasyPose2d> getLinha(){
        return new ArrayList<>(this.linha);
    }
    public EasyPose2d getPonto(double t){
        if (t<0 ||t>1){
            throw new IllegalArgumentException("t deve estar entre 0 e 1");
        }
        t = Math.round(100*t);
        return this.linha.get((int)t);
    }
    private EasyPose2d calcularBezier(double t){
        ArrayList<EasyPose2d> pontos = new ArrayList<>(this.poses);
        while(pontos.size() > 1){
            ArrayList<EasyPose2d> proximos = new ArrayList<>();
            for(int j = 0; j < pontos.size()-1; j++){
                proximos.add(BezierSimples(pontos.get(j), pontos.get(j+1), t));
            }
            pontos = proximos;
        }
        return pontos.get(0);
    }
    private EasyPose2d BezierSimples(EasyPose2d inicio, EasyPose2d fim, double t){
        return new EasyPose2d(
                (1-t)* inicio.getX()+t*fim.getX(),
                (1-t)* inicio.getY()+t*fim.getY(),
                inicio.getHeading()+t*normalizarErroAngular(inicio.getHeading(), fim.getHeading())
        );
    }
    private double normalizarErroAngular(double angInicial, double angFinal){
        return EasyMathFunctions.normalizeAngle(angFinal-angInicial);
    }
    public void atualizarTaxaDeProgresso(boolean sim){
        if(sim && this.i < 100){
            this.i++;
        }
    }
    public void resetarOProgresso(){
        this.i = 0;
    }
    public double getTaxaDeProgresso(){
        return this.i/100.0;
    }
    public int getQuantidadePontos(){
        return this.linha.size();
    }

    public EasyPose2d getPontoPorIndice(int indice){
        return this.linha.get(indice);
    }

    public int getIndiceProgresso(){
        return this.i;
    }

    public void setIndiceProgresso(int indice){
        this.i = Math.max(
                this.i,
                Math.min(indice, this.linha.size()-1)
        );
    }
}
