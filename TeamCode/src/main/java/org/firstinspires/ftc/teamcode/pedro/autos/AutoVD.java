
package org.firstinspires.ftc.teamcode.pedro.autos;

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
import org.firstinspires.ftc.teamcode.subsystems.Lancador;
import org.firstinspires.ftc.teamcode.subsystems.Suporte;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name = "Vermelho Direita")
public class AutoVD extends LinearOpMode {

    private Lancador lancador;
    private Coletor coletor;
    private Suporte suporte;

    private Follower follower;
    private final PoseFactory factory = PoseFactory.degrees();

    private static final double RPM_ALVO = 350;
    private static final double RPM_MINIMO = 350;

    private static final double TEMPO_ALIMENTACAO = 5.0;
    private static final double TIMEOUT_ACELERACAO = 4.0;

    private final Pose startpose = factory.of(60, 10, 90);
    private final Pose lancar = factory.of(14, 14, 45);
    private final Pose frenteDaFlor = factory.of(24, 44, 180);
    private final Pose dentroDaFlor = factory.of(16, 44, 180);
    private final Pose lancar2 = factory.of(18, 128, -45);
    private final Pose estacionamento = factory.of(18, 78, -90);

    private Path irLancar;
    private Path irParaFlor;
    private Path pegarFlor;
    private Path sairFlor;
    private Path irLancar2;
    private Path estacionar;

    private Command sleepS(double segundos){
        return waitMs(segundos*1000);
    }

    private Armazenamento armazenamento;

    private void inicializar() {

        Scheduler.reset();

        lancador = new Lancador();
        coletor = new Coletor();
        suporte = new Suporte();

        lancador.init(hardwareMap);
        coletor.init(hardwareMap);
        suporte.init(hardwareMap);

        follower = Constants.create(hardwareMap);
        follower.stop();
        follower.setPose(startpose);
        follower.update();

        criarTrajetorias();
    }

    private void criarTrajetorias() {

        irLancar = Paths.line(startpose, lancar)
                .linear(startpose, lancar);

        irParaFlor = Paths.line(lancar, frenteDaFlor)
                .linear(lancar, frenteDaFlor);

        pegarFlor = Paths.line(frenteDaFlor, dentroDaFlor)
                .linear(frenteDaFlor, dentroDaFlor);

        sairFlor = Paths.line(dentroDaFlor, frenteDaFlor)
                .linear(dentroDaFlor, frenteDaFlor);

        irLancar2 = Paths.line(frenteDaFlor, lancar2)
                .linear(frenteDaFlor, lancar2);

        estacionar = Paths.line(lancar2, estacionamento)
                .linear(lancar2, estacionamento);
    }

    private Command lancarObjeto() {
        ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(timer::reset)
                .setExecute(()-> {
                    follower.stop();
                    lancador.Lancar(RPM_ALVO);
                    waitUntil(()->lancador.getRPM()>=RPM_MINIMO);
                    suporte.Rodar(1);
                    coletor.Coletar(1);
                })
                .setDone(()-> timer.seconds() >= 6)
                .setEnd(endCondition -> {
                    lancador.Lancar(0);
                    suporte.Rodar(0);
                    coletor.Coletar(0);
                })
                .requiring(lancador,suporte,coletor);
    }

    private Command lancamento1() {

        return sequential(
                follow(follower, irLancar),
                lancarObjeto(),
                follow(follower, irParaFlor),
                follow(follower, pegarFlor),
                sleepS(2),
                follow(follower, sairFlor),
                follow(follower, irLancar2),
                lancarObjeto(),
                follow(follower, estacionar)
        );
    }

    @Override
    public void runOpMode() throws InterruptedException {
        inicializar();
        armazenamento = new Armazenamento(hardwareMap.appContext);
        telemetry.addLine("Autônomo Vermelho Direita");
        telemetry.addLine("Aguardando início...");
        telemetry.update();

        waitForStart();
        Scheduler.schedule(lancamento1());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("RPM", lancador.getRPM());
            telemetry.addData("Seguindo caminho", follower.following());
            telemetry.update();
        }

        lancador.Lancar(0);
        coletor.Coletar(0);
        suporte.Rodar(0);
        armazenamento.salvarPose(follower.pose());
        Scheduler.reset();
    }
}
