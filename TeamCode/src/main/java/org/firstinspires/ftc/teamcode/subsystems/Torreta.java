
package org.firstinspires.ftc.teamcode.subsystems;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

import dev.easyfamily.EasyStack.hardware.Motors.EasyMotor;
import dev.easyfamily.EasyStack.hardware.Motors.EasyMotorType;
import dev.easyfamily.EasyStack.subsytem.EasySubsystemBase;

public class Torreta extends EasySubsystemBase {

    private EasyMotor motor;
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;

    private static final String MOTOR_NAME = "torreta";
    private static final String CAMERA_NAME = "Webcam1";
    private static final String TARGET_NAME = "RED SCORING";

    private static final double LIMITE_MAX = 0.5;
    private static final double LIMITE_MIN = -0.5;

    private static final double RAD_TO_ROT = 1.0 / (2.0 * Math.PI);

    private static final double BEARING_DIRECTION = 1.0;

    private double ultimoAlvo = 0.0;

    private boolean inicializado = false;

    @Override
    public void init(HardwareMap hardwareMap) {
        motor = new EasyMotor(
                hardwareMap,
                MOTOR_NAME,
                EasyMotorType.REV_CORE_HEX
        )
                .brakeMode()
                .setPositionPIDF(0.01, 0.001, 0, 0.001);

        ultimoAlvo = limitar(
                motor.getRotations()
        );

        aprilTag = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .setCameraPose(
                        new Position(DistanceUnit.CM, 0, 0, 0, 0),
                        new YawPitchRollAngles(AngleUnit.DEGREES, 0, 45, 0, 0)
                )
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.RADIANS)
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .build();

        VisionPortal.Builder builder =
                new VisionPortal.Builder()
                        .setCameraResolution(new Size(640, 480))
                        .enableLiveView(true)
                        .addProcessor(aprilTag)
                        .setAutoStopLiveView(true);
        CameraName camera;

        try {
            camera = hardwareMap.get(CameraName.class, CAMERA_NAME);
        } catch (IllegalArgumentException e) {
            camera = null;
        }

        if (camera != null) {
            builder.setCamera(camera);
        } else {
            builder.setCamera(
                    BuiltinCameraDirection.BACK
            );
        }
        visionPortal = builder.build();
        inicializado = true;
        setDefaultCommand(this.run(this::update));
    }

    public void update() {
        if (!inicializado) {
            return;
        }
        List<AprilTagDetection> detections = aprilTag.getDetections();
        Double erroAngular = calcularErroAngular(detections);

        if (erroAngular == null) {
            motor.moveToRotations(ultimoAlvo);
            return;
        }
        double posicaoAtual = motor.getRotations();
        double correcao = erroAngular * RAD_TO_ROT * BEARING_DIRECTION;

        double novoAlvo = posicaoAtual + correcao;

        novoAlvo = normalizarAngulo(novoAlvo*2.0*Math.PI)/(2.0*Math.PI);

        ultimoAlvo = limitar(novoAlvo);

        motor.moveToRotations(ultimoAlvo);
    }

    private Double calcularErroAngular(
            List<AprilTagDetection> detections
    ) {

        if (detections == null || detections.isEmpty()) {
            return null;
        }

        double somaSenos = 0;
        double somaCossenos = 0;

        int quantidade = 0;

        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagClusterDetection)) {
                continue;
            }
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (cluster.metadata == null) {
                continue;
            }
            if (!TARGET_NAME.equals(cluster.metadata.name)) {
                continue;
            }
            if (cluster.ftcPose == null) {
                continue;
            }
            double bearing = cluster.ftcPose.bearing;
            if (!Double.isFinite(bearing)) {
                continue;
            }
            somaSenos += Math.sin(bearing);
            somaCossenos += Math.cos(bearing);

            quantidade++;
        }

        if (quantidade == 0) {
            return null;
        }

        if (Math.hypot(somaSenos, somaCossenos) < 1e-9) {
            return null;
        }

        return Math.atan2(
                somaSenos,
                somaCossenos
        );
    }

    private double limitar(double valor) {
        return Math.max(LIMITE_MIN, Math.min(LIMITE_MAX, valor));
    }

    public void resetarEncoder() {
        if (!inicializado) {
            return;
        }
        motor.stopAndResetEncoder();
        ultimoAlvo = 0.0;
        motor.moveToRotations(ultimoAlvo);
    }

    public void stopStreaming() {
        if (visionPortal != null) {
            visionPortal.stopStreaming();
        }
    }

    public void resumeStreaming() {
        if (visionPortal != null) {
            visionPortal.resumeStreaming();
        }
    }

    public CameraStreamSource source() {
        return visionPortal;
    }

    public void close() {
        if (motor != null) {
            motor.stop();
        }
        if (visionPortal != null) {
            visionPortal.close();
            visionPortal = null;
        }
        inicializado = false;
    }
    private double normalizarAngulo(double angulo) {
        return Math.atan2(
                Math.sin(angulo),
                Math.cos(angulo)
        );
    }
}
