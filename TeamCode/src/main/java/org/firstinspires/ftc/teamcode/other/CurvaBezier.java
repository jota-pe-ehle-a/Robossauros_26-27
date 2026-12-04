package org.firstinspires.ftc.teamcode.other;


import java.util.ArrayList;
import java.util.Arrays;

import dev.easyfamily.EasyStack.geometry.EasyPose2d;
import dev.easyfamily.EasyStack.util.EasyMathFunctions;

public class CurvaBezier {
    private ArrayList<EasyPose2d> poses = new ArrayList<>();
    private ArrayList<EasyPose2d> posesSecundarias;
    private ArrayList<EasyPose2d> posesTerciarias = new ArrayList<>();
    private ArrayList<EasyPose2d> posesQuaternarias = new ArrayList<>();
    private ArrayList<EasyPose2d> linha = new ArrayList<>();
    private int i = 0;
    public CurvaBezier(EasyPose2d poseInicial, EasyPose2d poseFinal, EasyPose2d... midPoses){
        double t;
        this.poses.add(poseInicial);
        this.poses.addAll(Arrays.asList(midPoses));
        this.poses.add(poseFinal);
        this.posesSecundarias = this.poses;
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
        this.posesSecundarias = this.poses;
        for(int i = 0; i < this.posesSecundarias.size()-1; i++){
            for(int j = 0; j < this.posesSecundarias.size()-1; j++){
                if(i%2 == 0){
                    this.posesTerciarias.add(j,this.BezierSimples(this.posesSecundarias.get(j),this.posesSecundarias.get(j+1),t));
                }
                else {
                    this.posesQuaternarias.add(j,this.BezierSimples(this.posesSecundarias.get(j),this.posesSecundarias.get(j+1),t));
                }
            }
            this.posesSecundarias = i%2==0 ? this.posesTerciarias : this.posesQuaternarias;
            if(i%2==0){
                this.posesQuaternarias.clear();
            }else {
                this.posesTerciarias.clear();
            }
        }
        return this.posesSecundarias.get(0);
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
    public double getTaxaDeProgresso(){
        return this.i/100.0;
    }
}
