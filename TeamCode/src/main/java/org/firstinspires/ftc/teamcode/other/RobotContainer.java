package org.firstinspires.ftc.teamcode.other;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Coletor;
import org.firstinspires.ftc.teamcode.subsystems.Lancador;
import org.firstinspires.ftc.teamcode.subsystems.Suporte;


import dev.easyfamily.EasyStack.Commands.EasyCommandScheduler;
import dev.easyfamily.EasyStack.Commands.EasyParallelCommandGroup;
import dev.easyfamily.EasyStack.dashboard.EasyTunable;
import dev.easyfamily.EasyStack.gamepad.EasyGamepad;
import dev.easyfamily.EasyStack.geometry.EasyPose2d;
import dev.easyfamily.EasyStack.dashboard.EasyDash;
import dev.easyfamily.EasyStack.util.EasyEdgeDetector;
import dev.easyfamily.EasyStack.util.EasyMovingAverageFilter;

public class RobotContainer {
    private final Coletor coletor;
    private final Lancador lancador;
    private final Suporte suporte;
    private final EasyGamepad driver;
    private final EasyGamepad efetuator;
    private final Seguidor seguidor;
    private final Telemetry telemetry;
    private final EasyCommandScheduler scheduler;
    private final EasyParallelCommandGroup atirar;

    public final EasyPose2d atirarVermelhoEsq = new EasyPose2d(15,15,Math.PI/4);
    public final EasyPose2d atirarVermelhoDir = new EasyPose2d(140,20,Math.toRadians(135));
    public final EasyPose2d atirarAzulEsq = new EasyPose2d(140,140,-3*Math.PI/4);
    public final EasyPose2d atirarAzulDir = new EasyPose2d(12,140,-Math.PI/4);

    public final EasyPose2d estacionarVermelho = new EasyPose2d(36,12,Math.PI/2);
    public final EasyPose2d estacionarAzul = new EasyPose2d(108,132,-Math.PI/2);

    private final EasyEdgeDetector detector = new EasyEdgeDetector();
    private final EasyMovingAverageFilter filter = new EasyMovingAverageFilter(5);

    private double lastRPM, ultimoLancamento;


    @EasyTunable
    static int rpm = 350;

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

        this.atirar = new EasyParallelCommandGroup(this.lancador.lancar(rpm));
    }
    public void updateTeleOp(){
        this.driver.update();
        this.efetuator.update();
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
            else if(this.verificarPoseAtirar(atirarVermelhoDir)){
                this.seguidor.irParaPose(atirarVermelhoDir);
            }
        }
        if(this.efetuator.x()){
            this.lancador.lancar(rpm).schedule();
            if (this.lancador.getRPM() >= rpm){
                this.suporte.rodar(1).schedule();
                this.coletor.coletar(1).schedule();
            }
            return;
        }
        else if(this.efetuator.y()){
            this.lancador.lancar(-rpm).schedule();
        }else {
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
        this.seguidor.seguirTeleOp(this.driver);
    }
    public void update(){
        detector.update(filter.calculate(this.lancador.getRPM())>this.lastRPM);
        seguidor.update().schedule();
        this.scheduler.run();
        if(detector.falling()){
            this.ultimoLancamento = lastRPM;
        }
        this.lastRPM = filter.calculate(this.lancador.getRPM());
    }
    public void startTeleOp(){
        this.lastRPM = filter.calculate(this.lancador.getRPM());
        this.ultimoLancamento = this.lastRPM;
        this.seguidor.startTeleOp();
    }
    public void seguirLinha(CurvaBezier bezier){
        this.seguidor.seguirLinha(bezier);
        telemetry.addData("Porcentagem",bezier.getTaxaDeProgresso()*100+"%");
    }
    public void telemetry(){
        EasyDash.tunables(RobotContainer.class);
        EasyDash.put("Velocidade(ticks/s): ",this.lancador.getRPM());
        EasyDash.pose(this.normalizarPoseDash(this.getPose()));
        telemetry.addData("Área Atirar Vermelho Direito",this.verificarPoseAtirar(atirarVermelhoDir));
        telemetry.addData("Área Atirar Vermelho Esquerdo",this.verificarPoseAtirar(atirarVermelhoEsq));
        telemetry.addData("Área Atirar Azul Direito",this.verificarPoseAtirar(atirarAzulDir));
        telemetry.addData("Área Atirar Azul Esquerdo",this.verificarPoseAtirar(atirarAzulEsq));
        telemetry.addData("Pose",this.getPose());
        telemetry.addData("Ultimo Lancamento",ultimoLancamento);
        EasyDash.tick();
        telemetry.update();
    }
    public void setInitialPose(EasyPose2d pose){
        this.seguidor.setInitialPose(pose);
    }
    private boolean verificarPoseAtirar(EasyPose2d pose){
        return this.seguidor.atPose(pose,36,36,Math.PI);
    }
    public boolean atPose(EasyPose2d pose){
        return this.seguidor.atPose(pose,3,3,Math.PI/72);
    }
    public void atirar(){
        if (lancador.getRPM()>= rpm){
            this.suporte.rodar(1).alongWith(this.coletor.coletar(1)).schedule();
        }
        atirar.schedule();
    }
    public EasyPose2d getPose(){
        return this.seguidor.getPose();
    }
    public void stop(){
        this.seguidor.stop();
    }
    public EasyCommandScheduler getScheduler(){
        return this.scheduler;
    }
    private EasyPose2d normalizarPoseDash(EasyPose2d pose){
        return new EasyPose2d(pose.getX()-72,pose.getY()-72,pose.getHeading());
    }
    public boolean estaAtirando(){
        return this.lancador.isBusy();
    }
}
