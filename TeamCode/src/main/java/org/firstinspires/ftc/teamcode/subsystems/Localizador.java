package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.other.Encoder;

import dev.easyfamily.EasyStack.Commands.EasyCommand;
import dev.easyfamily.EasyStack.geometry.EasyPose2d;
import dev.easyfamily.EasyStack.hardware.Sensors.EasyRevIMU;
import dev.easyfamily.EasyStack.subsytem.EasySubsystemBase;
import dev.easyfamily.EasyStack.util.EasyMathFunctions;

public class Localizador extends EasySubsystemBase {
    private final double inPerTicks = 1.889764*Math.PI/2000;
    private EasyPose2d poseInicial;
    private EasyPose2d poseAtual;
    private double positionF;
    private double positionL;
    private double lastTheta;

    private double deltaX;
    private double deltaY;

    private final double offSetF = -0.590551;
    private final double offSetL = -1.968504;


    private Encoder encoderF;
    private Encoder encoderL;


    private EasyRevIMU imu;

    @Override
    public void init(HardwareMap hardwareMap) {
        this.encoderF = new Encoder(hardwareMap,"motorFE", Encoder.Direction.REVERSE);
        this.encoderL = new Encoder(hardwareMap,"motorTD", Encoder.Direction.FORWARD);

        this.imu = new EasyRevIMU(hardwareMap,"imu", RevHubOrientationOnRobot.LogoFacingDirection.UP, RevHubOrientationOnRobot.UsbFacingDirection.LEFT);
        this.imu.init();
        this.imu.reset();
        this.poseInicial = new EasyPose2d();
        this.poseAtual = poseInicial;
        this.lastTheta = this.poseInicial.getHeading();

        this.setDefaultCommand(this.update());
    }

    public void setInitialPose(EasyPose2d poseInicial){
        this.poseInicial = poseInicial;
        this.poseAtual = this.poseInicial;
        this.lastTheta = this.poseInicial.getHeading();
    }
    public EasyCommand update(){
        return this.run(this::updatePosition);
    }
    public boolean atPose(EasyPose2d pose, double toleranciaX, double toleranciaY, double toleranciaR){
        boolean xVerdadeiro = this.getPose().getX() > pose.getX()-toleranciaX && this.getPose().getX() < pose.getX()+toleranciaX;
        boolean yVerdadeiro = this.getPose().getY() > pose.getY()-toleranciaY && this.getPose().getY() < pose.getY()+toleranciaY;
        boolean rVerdadeiro = Math.abs(EasyMathFunctions.normalizeAngle(pose.getHeading()-this.poseAtual.getHeading())) < toleranciaR;
        return xVerdadeiro && yVerdadeiro && rVerdadeiro;
    }
    public void updatePosition(){
        double thetaAtual = this.getTheta();
        double deltaTheta = this.getDeltaTheta();

        this.positionF = this.encoderF.getDeltaPosition()*this.inPerTicks-deltaTheta*this.offSetF;
        this.positionL = this.encoderL.getDeltaPosition()*this.inPerTicks-deltaTheta*this.offSetL;

        this.deltaX = Math.cos(thetaAtual)*positionF - Math.sin(thetaAtual)*positionL;
        this.deltaY = Math.sin(thetaAtual)*positionF + Math.cos(thetaAtual)*positionL;

        this.poseAtual = new EasyPose2d(
                this.poseAtual.getX() + deltaX,
                this.poseAtual.getY() + deltaY,
                this.lastTheta + deltaTheta/2
        );

        this.lastTheta = thetaAtual;
    }
    public EasyPose2d getPose(){
        return this.poseAtual;
    }
    private double getTheta(){
        return EasyMathFunctions.normalizeAngle(this.poseInicial.getHeading()+imu.getHeading(AngleUnit.RADIANS));
    }
    private double getDeltaTheta(){
        return EasyMathFunctions.normalizeAngle(this.getTheta()-this.lastTheta);
    }


}
