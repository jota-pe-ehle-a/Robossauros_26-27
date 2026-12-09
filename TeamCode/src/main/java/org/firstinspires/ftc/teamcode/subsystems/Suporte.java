package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

import dev.easyfamily.EasyStack.Commands.EasyCommand;
import dev.easyfamily.EasyStack.hardware.Motors.EasyMotor;
import dev.easyfamily.EasyStack.hardware.Motors.EasyMotorType;
import dev.easyfamily.EasyStack.hardware.Servo.EasyCRServo;
import dev.easyfamily.EasyStack.subsytem.EasySubsystemBase;

public class Suporte extends EasySubsystemBase {
    private EasyMotor motor;
    @Override
    public void init(HardwareMap hardwareMap) {
        this.motor = new EasyMotor(hardwareMap,"apoio", EasyMotorType.REV_CORE_HEX).brakeMode().setDeadband(0.05).reversed();
        this.setDefaultCommand(this.run(()->subir(0)));
    }
    public EasyCommand rodar(double potencia){
        return this.run(()->this.subir(potencia));
    }
    public void Rodar(double potencia){this.motor.setPower(potencia);}
    private void subir(double potencia){
        this.motor.setPower(potencia);
    }
    public EasyCommand parar(){
        return this.rodar(0);
    }
}
