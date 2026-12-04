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
    private EasyFFCoefficients coefficients = new EasyFFCoefficients(0.165,0.1);
    @Override
    public void init(HardwareMap hardwareMap) {
        this.motor = new EasyMotor(hardwareMap,"lancador", EasyMotorType.REV_HD_NAKED).floatMode();
        this.motor = this.motor.reversed();
        this.motor.setRPMTolerance(100);
        this.motor.setVelocityPIDF(0.55,0,0,0.0018);
        this.motor.setVelocityFF(new EasyFFController(coefficients));
        this.setDefaultCommand(this.lancar(0));
    }
    public EasyCommand lancar(double rpm){
        return this.run(()->this.motor.setRPM(rpm));
    }
    public EasyCommand setPower(double power){return this.run(()->this.motor.setPower(power));}
    public double getRPM(){
        return this.motor.getRPM();
    }
}
