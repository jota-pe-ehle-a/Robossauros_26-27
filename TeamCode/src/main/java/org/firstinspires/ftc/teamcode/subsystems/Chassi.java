package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

import dev.easyfamily.EasyStack.Commands.EasyCommand;
import dev.easyfamily.EasyStack.drivebase.EasyMecanumDrive;
import dev.easyfamily.EasyStack.hardware.Motors.EasyMotor;
import dev.easyfamily.EasyStack.hardware.Motors.EasyMotorType;
import dev.easyfamily.EasyStack.subsytem.EasySubsystemBase;

public class Chassi extends EasySubsystemBase {
    private EasyMecanumDrive drive;
    private EasyMotor[] motores = new EasyMotor[4];
    @Override
    public void init(HardwareMap hardwareMap) {
        String[] nomesDosMotores = {"motorFE", "motorFD", "motorTE", "motorTD"};
        for(int i = 0; i < nomesDosMotores.length; i++){
            this.motores[i] = new EasyMotor(hardwareMap, nomesDosMotores[i], EasyMotorType.REV_HD_HEX_40).brakeMode().setPowerRamp(2);
        }
        this.drive = new EasyMecanumDrive(true,this.motores[0],this.motores[1],this.motores[2],this.motores[3]).setMaxOutput(1);
    }
    public void teleOpMove(double x, double y, double rx){
        this.drive.driveRobotCentric(x,y,rx);
    }
    public void autoMove(double x, double y, double rx, double theta){
       this.drive.driveFieldCentric(x,y,rx,theta);
    }
    public EasyCommand stop(){
        return this.run(()->this.drive.stop());
    }
    public EasyMotor[] getMotores(){
        return this.motores;
    }
}
