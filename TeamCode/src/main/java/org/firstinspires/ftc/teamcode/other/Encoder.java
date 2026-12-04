package org.firstinspires.ftc.teamcode.other;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Encoder {
    private DcMotor encoder;
    private int multiplicador;
    private int ultimaPosicao;
    private int posicaoAtual;
    public enum Direction{
        FORWARD(1),
        REVERSE(-1);

        final int sinal;
        Direction(int i){
            this.sinal = i;
        }
    }
    public Encoder(HardwareMap hardwareMap, String encName, Direction direction){
        this.encoder = hardwareMap.dcMotor.get(encName);
        this.multiplicador = direction.sinal;
        this.encoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        this.ultimaPosicao = this.getPosition();
    }
    public int getDeltaPosition(){
        posicaoAtual = this.getPosition();
        int diferenca = posicaoAtual - ultimaPosicao;
        ultimaPosicao = posicaoAtual;
        return diferenca;
    }
    private int getPosition(){
        return this.encoder.getCurrentPosition()*multiplicador;
    }
}
