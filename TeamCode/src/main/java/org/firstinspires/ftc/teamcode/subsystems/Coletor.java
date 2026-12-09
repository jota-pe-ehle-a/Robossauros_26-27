package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

import dev.easyfamily.EasyStack.Commands.EasyCommand;
import dev.easyfamily.EasyStack.hardware.Motors.EasyMotor;
import dev.easyfamily.EasyStack.hardware.Motors.EasyMotorType;
import dev.easyfamily.EasyStack.subsytem.EasySubsystemBase;
import dev.easyfamily.EasyStack.util.EasyMathFunctions;

public class
Coletor extends EasySubsystemBase {
    private EasyMotor motor;
    @Override
    public void init(HardwareMap hardwareMap) {
        this.motor = new EasyMotor(hardwareMap,"coletor", EasyMotorType.REV_HD_NAKED).brakeMode().reversed();
        this.setDefaultCommand(this.coletar(0.0));
    }
    public EasyCommand coletar(double potencia){
        return this.run(()->this.subir(potencia))   ;
    }
    public void Coletar(double potencia){
        subir(potencia);
    }
    private void subir(double potencia){
        this.motor.setPower(this.normalizarPotencia(potencia));
    }
    private double normalizarPotencia(double potencia){return EasyMathFunctions.clamp(potencia,-1,1);}
}