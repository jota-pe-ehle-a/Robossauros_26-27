package org.firstinspires.ftc.teamcode.pedro.autos;

import static com.pedropathing.ivy.commands.Commands.waitMs;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.teleop.Armazenamento;
import org.firstinspires.ftc.teamcode.subsystems.Coletor;
import org.firstinspires.ftc.teamcode.subsystems.Gap;
import org.firstinspires.ftc.teamcode.subsystems.Lancador;
import org.firstinspires.ftc.teamcode.subsystems.Suporte;
import org.firstinspires.ftc.teamcode.subsystems.Torreta;

import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import java.util.Objects;

@Autonomous(name="Vermelho Esquerda")
public class AutoVE extends LinearOpMode {

    private Lancador lancador;
    private Coletor coletor;
    private Suporte suporte;
    private Torreta torreta;
    private Gap gap;

    private Follower follower;
    private final PoseFactory factory = PoseFactory.degrees();

    private static final double RPM_ALVO = 350;
    private static final double RPM_MINIMO = 350;

    private final Pose startpose = factory.of(60,134,-90);
    private final Pose ctrl1 = factory.of(60,115,0);
    private final Pose lancar = factory.of(14,134,-45);
    private final Pose frenteFlor = factory.of(48,120,90);
    private final Pose dentroFlor = factory.of(48,128,90);
    private final Pose ctrl2 = factory.of(48,112,0);
    private final Pose estacionamento = factory.of(16,108,0);

    private Path irLancar, irParaFlor, pegarFlor, irLancar2, estacionar;


    private void inicializar() {

        Scheduler.reset();

        lancador = new Lancador();
        coletor = new Coletor();
        suporte = new Suporte();
        torreta = new Torreta();
        gap = new Gap(hardwareMap);

        lancador.init(hardwareMap);
        coletor.init(hardwareMap);
        suporte.init(hardwareMap);
        torreta.init(hardwareMap);
        torreta.resetarEncoder();

        follower = Constants.create(hardwareMap);
        follower.localizer.reset();
        follower.setPose(startpose);
        follower.update();

        criarTrajetorias();
    }
    private Command sleepS(double segundos){
        return waitMs(segundos*1000);
    }
    private Armazenamento armazenamento;
    private Command lancarObjeto() {
        ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(timer::reset)
                .setExecute(()-> {
                    follower.stop();
                    lancador.Lancar();
                    if(lancador.daPraLancar()) {
                        suporte.Rodar(1);
                        coletor.Coletar(1);
                    }
                })
                .setDone(()-> timer.seconds() >= 6)
                .setEnd(endCondition -> {
                    lancador.parar();
                    suporte.Rodar(0);
                    coletor.Coletar(0);
                })
                .requiring(lancador,suporte,coletor);
    }
    private Command comecarColeta(){
        ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(timer::reset)
                .setExecute(()->{
                    suporte.Rodar(0.6);
                    coletor.Coletar(0.8);
                    gap.baixar();
                })
                .setDone(()->gap.stopped())
                .setEnd(endCondition -> {
                    suporte.Rodar(0.6);
                    coletor.Coletar(0.8);
                })
                .requiring(suporte, coletor, gap);
    }

    private Command terminarColeta(){
        return Command.build()
                .setStart(()->{
                    suporte.Rodar(0);
                    coletor.Coletar(0);
                    gap.subir();
                })
                .setDone(()->gap.stopped())
                .setEnd(endCondition -> {
                    suporte.Rodar(0);
                    coletor.coletar(0);
                })
                .requiring(suporte,coletor,gap);
    }
    private Command lancamento1(){
        return sequential(
                follow(follower,irLancar),
                lancarObjeto(),
                follow(follower,irParaFlor),
                comecarColeta(),
                follow(follower,pegarFlor),
                sleepS(1),
                parallel(follow(follower,irLancar2),terminarColeta()),
                lancarObjeto(),
                follow(follower,estacionar)
        );
    }
    private void criarTrajetorias() {

        irLancar = Paths.curve(startpose,ctrl1, lancar)
                .linear(startpose, lancar);

        irParaFlor = Paths.line(lancar, frenteFlor)
                .linear(lancar, frenteFlor);

        pegarFlor = Paths.line(frenteFlor, dentroFlor)
                .constant(frenteFlor);

        irLancar2 = Paths.curve(dentroFlor, ctrl2,lancar)
                .linear(dentroFlor, lancar);

        estacionar = Paths.line(lancar, estacionamento)
                .linear(lancar, estacionamento);
    }
    @Override
    public void runOpMode() throws InterruptedException {
        inicializar();
        armazenamento = new Armazenamento(hardwareMap.appContext);
        telemetry.addLine("Autônomo Vermelho Esquerdo");
        telemetry.addLine("Aguardando início...");
        telemetry.update();

        waitForStart();

        Scheduler.schedule(lancamento1());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            torreta.update();

            telemetry.addData("RPM", lancador.getRPM());
            telemetry.addData("Seguindo caminho", follower.following());
            telemetry.update();
            Pose pose = torreta.getPose();
            if(!Objects.equals(pose,null)){
                Pose atual = follower.pose();
                double xMedio = (atual.x()+pose.x())/2;
                double yMedio = (atual.y()+pose.y())/2;
                double hMedio = (atual.heading()+pose.heading())/2;

                follower.setPose(factory.of(xMedio,yMedio,hMedio));
            }
        }

        lancador.parar();
        coletor.Coletar(0);
        suporte.Rodar(0);
        armazenamento.salvarPose(follower.pose());
        Scheduler.reset();
    }
}
