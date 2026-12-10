package org.firstinspires.ftc.teamcode.pedro.teleop;

import android.content.Context;
import android.content.SharedPreferences;

import com.pedropathing.math.Pose;

public class Armazenamento {

    private final SharedPreferences prefs;

    public Armazenamento(Context context) {
        prefs = context.getSharedPreferences(
                "Robossauros",
                Context.MODE_PRIVATE
        );
    }
    private void salvarFloat(String chave, float valor) {
        prefs.edit().putFloat(chave, valor).apply();
    }

    private float lerFloat(String chave, float padrao) {
        return prefs.getFloat(chave, padrao);
    }
    public void salvarPose(Pose pose){
        this.salvarFloat("x",(float)pose.x());
        this.salvarFloat("y",(float)pose.y());
        this.salvarFloat("h",(float)pose.heading());
    }
    public Pose lerPose(){
        double x = this.lerFloat("x",0);
        double y = this.lerFloat("y",0);
        double h = this.lerFloat("h",0);
        return new Pose(x,y,h);
    }
}
