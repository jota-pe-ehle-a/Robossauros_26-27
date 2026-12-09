package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

import dev.easyfamily.EasyStack.Commands.EasyCommand;
import dev.easyfamily.EasyStack.dashboard.EasyTunable;
import dev.easyfamily.EasyStack.feedforward.EasyFFCoefficients;
import dev.easyfamily.EasyStack.feedforward.EasyFFController;
import dev.easyfamily.EasyStack.hardware.Motors.EasyMotor;
import dev.easyfamily.EasyStack.hardware.Motors.EasyMotorType;
import dev.easyfamily.EasyStack.subsytem.EasySubsystemBase;

public class Lancador extends EasySubsystemBase {
    private EasyMotor motor;
    @EasyTunable
    private EasyFFCoefficients coefficients = new EasyFFCoefficients(0.16,0.0001);
    @Override
    public void init(HardwareMap hardwareMap) {
        this.motor = new EasyMotor(hardwareMap,"lancador", EasyMotorType.REV_HD_NAKED).brakeMode();
        this.motor = this.motor.reversed();
        this.motor.setVelocityPIDF(0.001,0.0005,0,0);
        this.motor.setVoltageCompensation(true);
        this.motor.setVelocityFF(new EasyFFController(coefficients));
        this.setDefaultCommand(this.lancar(0));
    }
    public EasyCommand lancar(double rpm){
        return this.run(()->this.motor.setRPM(rpm));
    }
    public void Lancar(double rpm){
        this.motor.setRPM(rpm);
    }
    public EasyCommand setPower(double power){return this.run(()->this.motor.setPower(power));}
    public double getRPM(){
        return this.motor.getRPM();
    }
    public boolean isBusy(){
        return this.motor.isMoving();
    }
}
