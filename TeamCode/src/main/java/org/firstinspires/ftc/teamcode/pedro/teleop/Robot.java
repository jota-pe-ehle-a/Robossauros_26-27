package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import static com.pedropathing.ivy.pedro.PedroCommands.*;

import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Coletor;
import org.firstinspires.ftc.teamcode.subsystems.Lancador;
import org.firstinspires.ftc.teamcode.subsystems.Suporte;
import org.firstinspires.ftc.teamcode.subsystems.Torreta;

import java.util.Objects;

import dev.easyfamily.EasyStack.Commands.EasyCommandScheduler;
import dev.easyfamily.EasyStack.dashboard.EasyDash;
import dev.easyfamily.EasyStack.dashboard.EasyTunable;

public class Robot {
    private final Lancador lancador;
    private final Coletor coletor;
    private final Suporte suporte;
    private final Torreta torreta;

    private final Follower follower;
    private final PoseFactory factory = PoseFactory.degrees();
    private final Gamepad driver, controller;

    private final Pose atirarVermelhoDireita  = factory.of(14,14,45);
    private final Pose atirarVermelhoEsquerda = factory.of(18,128,-45);
    private final Pose atirarAzulDireita      = factory.of(130,130,-135);
    private final Pose atirarAzulEsquerda     = factory.of(130,10,135);

    private boolean autoTargetEnabled = false;

    @EasyTunable
    private static double RPM_ALVO = 200;

    public Robot(HardwareMap hardwareMap,Pose poseInicial, Gamepad driver, Gamepad controller){
        if(Objects.equals(poseInicial,new Pose(0,0,0))){
            autoTargetEnabled = false;
        }
        this.lancador = new Lancador();
        this.lancador.init(hardwareMap);

        this.coletor = new Coletor();
        this.coletor.init(hardwareMap);

        this.suporte = new Suporte();
        this.suporte.init(hardwareMap);

        this.torreta = new Torreta();
        this.torreta.init(hardwareMap);
        this.torreta.resetarEncoder();

        this.follower = Constants.create(hardwareMap);
        this.follower.setPose(poseInicial);
        this.follower.update();

        this.driver = driver;
        this.controller = controller;
        Scheduler.execute();
    }
    public Command goToPose(Pose alvo){
        Pose inicio = this.getPose();
        Path path = Paths.line(inicio, alvo).linear(inicio, alvo);
        return follow(this.follower,path);
    }
    public Pose getPose(){
        return this.follower.pose();
    }
    public void stop(){
        this.follower.stop();
    }
    public void update(){
//        if(driver.aWasPressed() && this.atPoseAtirar() && autoTargetEnabled){
//            this.follower.stop();
//            Pose inicio = this.getPose();
//            Path path = null;
//            if(this.atPose(atirarAzulDireita,24,24)){
//                path = Paths.line(inicio,atirarAzulDireita).linear(inicio,atirarAzulDireita);
//            }
//            else if(this.atPose(atirarAzulEsquerda,24,24)){
//                path = Paths.line(inicio,atirarAzulEsquerda).linear(inicio,atirarAzulEsquerda);
//            }
//            else if(this.atPose(atirarVermelhoEsquerda,24,24)){
//                path = Paths.line(inicio,atirarVermelhoEsquerda).linear(inicio,atirarVermelhoEsquerda);
//            }
//            else if(this.atPose(atirarVermelhoDireita,24,24)){
//                path = Paths.line(inicio,atirarVermelhoDireita).linear(inicio,atirarVermelhoDireita);
//            }
//            if (path != null){
//                Scheduler.schedule(follow(this.follower,path));
//            }
//        }

        if (controller.x || controller.y) {
            this.lancador.Lancar();
        } else {
            this.lancador.Lancar(true);
        }
        if (controller.right_bumper || controller.left_bumper) {
            this.suporte.Rodar(controller.right_bumper?1:-1);
        } else {
            this.suporte.Rodar(0);
        }
        if (controller.a || controller.b) {
            this.coletor.Coletar(controller.a? 1:-.5);
        } else {
            this.coletor.Coletar(0);
        }

        if(!follower.following()){
            this.follower.manual(-driver.left_stick_y,-driver.left_stick_x,-driver.right_stick_x);
        }
        this.follower.update();
        this.torreta.update();
        EasyDash.tunables(Robot.class);
        EasyDash.put("Alvo",RPM_ALVO);
        EasyDash.put("RPM ",lancador.getRPM());
        EasyDash.camera("Webcam1", torreta.source());
        Scheduler.execute();
    }
    private boolean atPose(Pose pose, double toleranciaX, double toleranciaY){
        double raio = Math.hypot(toleranciaX,toleranciaY);
        double distancia = Math.hypot(Math.abs(this.follower.pose().x()-pose.x()),Math.abs(this.follower.pose().y()-pose.y()));
        return raio > distancia;
    }
    private boolean atPoseAtirar(){
        return    this.atPose(atirarAzulDireita,24,24)
                ||this.atPose(atirarAzulEsquerda,24,24)
                ||this.atPose(atirarVermelhoDireita,24,24)
                ||this.atPose(atirarVermelhoEsquerda,24,24);
    }
}
