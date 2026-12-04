package org.firstinspires.ftc.teamcode.TesteEasyStack;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Teste do Lancador")
public class TestFlywheel extends LinearOpMode {
    DcMotorEx motor;
    double P = 0;
    double I = 0;
    double D = 0;
    double F = 0;
    @Override
    public void runOpMode() throws InterruptedException {
        motor = hardwareMap.get(DcMotorEx.class,"lancador");
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setVelocityPIDFCoefficients(P,I,D,F);

        waitForStart();
        {
            while (opModeIsActive()){
                if(gamepad1.right_bumper){
                    motor.setVelocity(1400);
                    motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                } else {
                    motor.setVelocity(0);
                }

                if (gamepad1.a && gamepad1.dpad_up){
                    P += 0.0001;
                    while (gamepad1.dpad_up || gamepad1.a);
                } else if (gamepad1.a && gamepad1.dpad_down){
                    P -= 0.0001;
                    while (gamepad1.dpad_down && gamepad1.a);
                }
                if (gamepad1.b && gamepad1.dpad_up){
                    I += 0.0001;
                    while (gamepad1.dpad_up || gamepad1.b);
                } else if (gamepad1.b && gamepad1.dpad_down){
                    I -= 0.0001;
                    while (gamepad1.dpad_down && gamepad1.b);
                }
                if (gamepad1.x && gamepad1.dpad_up){
                    D += 0.0001;
                    while (gamepad1.dpad_up || gamepad1.x);
                } else if (gamepad1.x && gamepad1.dpad_down){
                    D -= 0.0001;
                    while (gamepad1.dpad_down && gamepad1.x);
                }
                if (gamepad1.y && gamepad1.dpad_up){
                    F += 0.0001;
                    while (gamepad1.dpad_up || gamepad1.y);
                } else if (gamepad1.y && gamepad1.dpad_down){
                    F -= 0.0001;
                    while (gamepad1.dpad_down && gamepad1.y);
                }
                telemetry.addData("Velocidade Desejada",1400);
                telemetry.addData("Velocidade(Ticks/s)",motor.getVelocity());
                telemetry.addData("P",P);
                telemetry.addData("I",I);
                telemetry.addData("D",D);
                telemetry.addData("F",F);
                telemetry.update();
            }
        }
    }
}
