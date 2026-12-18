
package org.firstinspires.ftc.teamcode.subsystems;

import android.util.Size;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.Objects;

import dev.easyfamily.EasyStack.hardware.Motors.EasyMotor;
import dev.easyfamily.EasyStack.hardware.Motors.EasyMotorType;
import dev.easyfamily.EasyStack.subsytem.EasySubsystemBase;

public class Torreta extends EasySubsystemBase {

    private EasyMotor motor;
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private final PoseFactory factory = PoseFactory.radians();
    private Limelight3A lL3A;
    private Pose3D lastPose = new Pose3D(
            new Position(DistanceUnit.METER,0,0,0,0),
            new YawPitchRollAngles(AngleUnit.RADIANS,0,0,0,0)
    );

    private static final String MOTOR_NAME = "torreta";
    private static final String CAMERA_NAME = "Webcam1";

    private static final double LIMITE_MAX = 0.5;
    private static final double LIMITE_MIN = -0.5;

    private static final double BEARING_DIRECTION = 1.0;

    private double ultimoAlvo = 0.0;

    private boolean inicializado = false;

    private double offsetX = 0.0;
    private double offsetY = 0.0;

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
            camera = hardwareMap.get(CameraName.class, "limelight");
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
        this.lL3A = hardwareMap.get(Limelight3A.class,"limelight");
        this.lL3A.setPollRateHz(100);
        this.lL3A.pipelineSwitch(0);
        this.lL3A.start();
        visionPortal = builder.build();
        inicializado = true;
        setDefaultCommand(this.run(this::update));
    }

    public void update() {
        if (!inicializado) {
            return;
        }
//        List<AprilTagDetection> detections = aprilTag.getDetections();
//        Double erroAngular = this.getMaior(detections) == null ?
//                this.getMaior(detections).ftcPose.bearing :
//                null;
        LLResult result = lL3A.getLatestResult();
        double erroAngular = Double.NaN;
        if(result != null){
            if(result.isValid()){
                erroAngular = Math.toRadians(result.getTx());
            }
        }

        if (Double.isNaN(erroAngular)) {
            motor.moveToRotations(ultimoAlvo);
            return;
        }
        double posicaoAtual = motor.getRotations()*2.0*Math.PI;
        double novoAlvo = normalizarAngulo(posicaoAtual+erroAngular);


        ultimoAlvo = limitar(novoAlvo);

        motor.moveToRotations(ultimoAlvo);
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

//    public void stopStreaming() {
//        if (visionPortal != null) {
//            visionPortal.stopStreaming();
//        }
//    }
//
//    public void resumeStreaming() {
//        if (visionPortal != null) {
//            visionPortal.resumeStreaming();
//        }
//    }

    public CameraStreamSource source() {
        return visionPortal;
    }

//    public void close() {
//        if (motor != null) {
//            motor.stop();
//        }
//        if (visionPortal != null) {
//            visionPortal.close();
//            visionPortal = null;
//        }
//        inicializado = false;
//    }
    private double normalizarAngulo(double angulo) {
        return Math.atan2(
                Math.sin(angulo),
                Math.cos(angulo)
        );
    }
    private Pose getPoseTorreta(){
        LLResult result = this.lL3A.getLatestResult();
        Pose3D  pose3D = lastPose;
        if(result == null){
            if(result.isValid()){
                pose3D = result.getBotpose();
            }
        }
        double x = pose3D.getPosition().toUnit(DistanceUnit.INCH).x;
        double y = pose3D.getPosition().toUnit(DistanceUnit.INCH).y;
        double heading = pose3D.getOrientation().getYaw(AngleUnit.RADIANS);

        double pedroX = y + 72;
        double pedroY = 72 - x;
        double pedroHeading = heading - (Math.PI/2);
        pedroHeading = AngleUnit.normalizeRadians(pedroHeading);

        this.lastPose = pose3D;
        return factory.of(pedroX,pedroY,pedroHeading);
    }
//    public AprilTagClusterDetection getMaior(List<AprilTagDetection> detections){
//        int maior = 0;
//        AprilTagClusterDetection cluster = null;
//        for(AprilTagDetection d : detections){
//            if(d instanceof AprilTagClusterDetection){
//                if(((AprilTagClusterDetection)d).percentClusterFound > maior){
//                    cluster = (AprilTagClusterDetection) d;
//                    maior = cluster.percentClusterFound;
//                }
//            }
//        }
//        return cluster;
//    }
    private Pose transformarPoseTorretaParaRobo() {
        if(this.getPoseTorreta() == null){
            return null;
        }
        Pose poseDaTorreta = this.getPoseTorreta();

        double anguloEncoder = this.motor.getRotations() * 2.0 * Math.PI;

        double headingRobo = AngleUnit.normalizeRadians(poseDaTorreta.heading() - anguloEncoder);

        double deslocamentoX = offsetX * Math.cos(headingRobo) - offsetY * Math.sin(headingRobo);
        double deslocamentoY = offsetX * Math.sin(headingRobo) + offsetY * Math.cos(headingRobo);

        double xRobo = poseDaTorreta.x() - deslocamentoX;
        double yRobo = poseDaTorreta.y() - deslocamentoY;

        return factory.of(xRobo, yRobo, headingRobo);
    }
    public Pose getPose(){
        return this.transformarPoseTorretaParaRobo();
    }
}
