package org.firstinspires.ftc.teamcode.other;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Coletor;
import org.firstinspires.ftc.teamcode.subsystems.Lancador;
import org.firstinspires.ftc.teamcode.subsystems.Suporte;


import dev.easyfamily.EasyStack.Commands.EasyCommand;
import dev.easyfamily.EasyStack.Commands.EasyCommandScheduler;
import dev.easyfamily.EasyStack.Commands.EasySequentialCommandGroup;
import dev.easyfamily.EasyStack.dashboard.EasyTunable;
import dev.easyfamily.EasyStack.gamepad.EasyGamepad;
import dev.easyfamily.EasyStack.geometry.EasyPose2d;
import dev.easyfamily.EasyStack.dashboard.EasyDash;

public class RobotContainer {
    private final Coletor coletor;
    private final Lancador lancador;
    private final Suporte suporte;
    private final EasyGamepad driver;
    private final EasyGamepad efetuator;
    private final Seguidor seguidor;
    private final Telemetry telemetry;
    private final EasyCommandScheduler scheduler;

    public final EasyPose2d atirarVermelhoEsq = new EasyPose2d(12,12,Math.PI/4);
    public final EasyPose2d atirarVermelhoDir = new EasyPose2d(132,12,3*Math.PI/4);
    public final EasyPose2d atirarAzulEsq = new EasyPose2d(132,132,-3*Math.PI/4);
    public final EasyPose2d atirarAzulDir = new EasyPose2d(12,132,-Math.PI/4);

    public final EasyPose2d estacionarVermelho = new EasyPose2d(36,24,Math.PI/2);
    public final EasyPose2d estacionarAzul = new EasyPose2d(108,120,-Math.PI/2);


    @EasyTunable
    static int rpm = 1200;

    public RobotContainer(HardwareMap hardwareMap, EasyGamepad pad1, EasyGamepad pad2, Telemetry telemetry){
        this.seguidor = new Seguidor(hardwareMap);
        this.scheduler = EasyCommandScheduler.getInstance();
        this.suporte = new Suporte();
        this.suporte.init(hardwareMap);
        this.lancador = new Lancador();
        this.lancador.init(hardwareMap);
        this.coletor = new Coletor();
        this.coletor.init(hardwareMap);
        this.driver = pad1;
        this.driver.setInvertY(true);
        this.efetuator = pad2;
        this.telemetry = telemetry;
    }
    public void updateTeleOp(){
        this.driver.update();
        this.efetuator.update();
        this.seguidor.seguirTeleOp(this.driver);
        if(this.driver.aPressed() && (this.verificarPoseAtirar(atirarAzulEsq)||this.verificarPoseAtirar(atirarAzulDir)||this.verificarPoseAtirar(atirarVermelhoEsq)||this.verificarPoseAtirar(atirarVermelhoDir))){
            if(this.verificarPoseAtirar(atirarAzulDir)){
                this.seguidor.irParaPose(atirarAzulDir);
            }
            else if(this.verificarPoseAtirar(atirarAzulEsq)){
                this.seguidor.irParaPose(atirarAzulEsq);
            }
            else if(this.verificarPoseAtirar(atirarVermelhoEsq)){
                this.seguidor.irParaPose(atirarVermelhoEsq);
            }
            else {
                this.seguidor.irParaPose(atirarVermelhoDir);
            }
        }
        if(this.efetuator.x() || this.efetuator.y()){
            this.lancador.lancar(this.efetuator.x()? rpm:-600).schedule();
            if (this.lancador.getRPM() >= 1200 && this.lancador.getRPM() <= 1260) {
                this.suporte.rodar(1).schedule();
                this.coletor.coletar(1).schedule();
                return;
            }
            else if (this.lancador.getRPM() > 1260){
                this.scheduler.cancel(this.lancador.lancar(rpm));
            }
        } else {
            this.lancador.lancar(0).schedule();
        }
        if(this.efetuator.a() || this.efetuator.b()){
            this.coletor.coletar(this.efetuator.a()? .8:-.4).schedule();
        } else {
            this.coletor.coletar(0).schedule();
        }
        if(this.efetuator.leftBumper() || this.efetuator.rightBumper()){
            this.suporte.rodar(this.efetuator.rightBumper()?1:-1).schedule();
        } else {
            this.suporte.parar().schedule();
        }
    }
    public void update(){
        this.seguidor.update().schedule();
        this.scheduler.run();
    }
    public void startTeleOp(){
        this.seguidor.startTeleOp();
    }
    public void seguirLinha(CurvaBezier bezier){
        this.seguidor.seguirLinha(bezier);
    }
    public void telemetry(){
        telemetry.addData("RPM",this.lancador.getRPM());
        telemetry.update();
        EasyDash.tunables(RobotContainer.class);
        EasyDash.put("Velocidade(RPM): ",this.lancador.getRPM());
        EasyDash.pose(this.getPose());
        EasyDash.tick();
    }
    public void setInitialPose(EasyPose2d pose){
        this.seguidor.setInitialPose(pose);
    }
    private boolean verificarPoseAtirar(EasyPose2d pose){
        return this.seguidor.atPose(pose,91.44,91.44,Math.PI);
    }
    public void irParaPose(EasyPose2d pose){
        this.seguidor.irParaPose(pose);
    }
    public boolean atPose(EasyPose2d pose){
        return this.seguidor.atPose(pose,0.5,0.5,Math.PI/90);
    }
    public EasyCommand atirar(){
        return new EasySequentialCommandGroup(this.lancador.lancar(rpm),this.suporte.rodar(1).alongWith(this.coletor.coletar(0.7)).onlyIf(()->this.lancador.getRPM() >= 1200));
    }
    public EasyPose2d getPose(){
        return this.seguidor.getPose();
    }
    public void stop(){
        this.seguidor.stop();
    }
}
