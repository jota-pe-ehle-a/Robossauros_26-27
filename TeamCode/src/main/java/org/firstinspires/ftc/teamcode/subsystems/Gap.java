package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

import dev.easyfamily.EasyStack.hardware.Servo.EasyServo;

public class Gap {
    private final EasyServo servo;
    private final String subido = "SUBIR";
    private final String baixado = "BAIXAR";

    public Gap(HardwareMap hardwareMap){
        this.servo = new EasyServo(hardwareMap,"gap")
//                .reverse()
                .addState(subido,1)
                .addState(baixado,0.1)
                .setSpeed(1.58);
    }
    public void baixar(){
        this.servo.setState(subido);
        servo.isAtTarget();
    }
    public void subir(){
        this.servo.setState(baixado);
    }
    public boolean stopped(){
        return this.servo.isAtTarget();
    }
}
