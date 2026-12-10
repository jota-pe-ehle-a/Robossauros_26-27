
package org.firstinspires.ftc.teamcode.pedro.autos;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;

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

import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name="Azul Esquerda")
public class AutoAE extends LinearOpMode {

    private Lancador lancador;
    private Coletor coletor;
    private Suporte suporte;

    private Follower follower;
    private final PoseFactory factory = PoseFactory.degrees();

    private static final double RPM_ALVO = 350;
    private static final double RPM_MINIMO = 350;

    private static final double TEMPO_ALIMENTACAO = 5.0;
    private static final double TIMEOUT_ACELERACAO = 4.0;

    private final Pose startpose = factory.of(84, 10, 90);
    private final Pose ctrl1 = factory.of(84, 29, -180);
    private final Pose lancar = factory.of(130, 10, 135);

    private final Pose frenteFlor = factory.of(96, 24, -90);
    private final Pose dentroFlor = factory.of(96, 16, -90);

    private final Pose ctrl2 = factory.of(96, 32, -180);
    private final Pose estacionamento = factory.of(128, 36, -180);

    private Path irLancar, irParaFlor, pegarFlor, irLancar2, estacionar;


    private void inicializar() {

        Scheduler.reset();

        lancador = new Lancador();
        coletor = new Coletor();
        suporte = new Suporte();

        lancador.init(hardwareMap);
        coletor.init(hardwareMap);
        suporte.init(hardwareMap);

        follower = Constants.create(hardwareMap);
        follower.localizer.reset();
        follower.stop();
        follower.setPose(startpose);
        follower.update();

        criarTrajetorias();
    }

    private Command sleepS(double segundos) {
        return waitMs(segundos * 1000);
    }

    private Armazenamento armazenamento;

    private Command lancarObjeto() {

        ElapsedTime timer = new ElapsedTime();

        return Command.build()

                .setStart(timer::reset)

                .setExecute(() -> {

                    follower.stop();

                    lancador.Lancar(RPM_ALVO);

                    waitUntil(() -> lancador.getRPM() >= RPM_MINIMO);

                    suporte.Rodar(1);
                    coletor.Coletar(1);
                })

                .setDone(() -> timer.seconds() >= 6)

                .setEnd(endCondition -> {

                    lancador.Lancar(0);
                    suporte.Rodar(0);
                    coletor.Coletar(0);
                })

                .requiring(lancador, suporte, coletor);
    }

    private Command lancamento1() {

        return sequential(

                follow(follower, irLancar),

                lancarObjeto(),

                follow(follower, irParaFlor),

                follow(follower, pegarFlor),

                sleepS(2),

                follow(follower, irLancar2),

                lancarObjeto(),

                follow(follower, estacionar)
        );
    }

    private void criarTrajetorias() {

        irLancar = Paths.curve(startpose, ctrl1, lancar)
                .linear(startpose, lancar);

        irParaFlor = Paths.line(lancar, frenteFlor)
                .linear(lancar, frenteFlor);

        pegarFlor = Paths.line(frenteFlor, dentroFlor)
                .constant(frenteFlor);

        irLancar2 = Paths.curve(dentroFlor, ctrl2, lancar)
                .linear(dentroFlor, lancar);

        estacionar = Paths.line(lancar, estacionamento)
                .linear(lancar, estacionamento);
    }

    @Override
    public void runOpMode() throws InterruptedException {

        inicializar();
        armazenamento = new Armazenamento(hardwareMap.appContext);

        telemetry.addLine("Autonomo Azul Esquerdo");
        telemetry.addLine("Aguardando inicio...");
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
