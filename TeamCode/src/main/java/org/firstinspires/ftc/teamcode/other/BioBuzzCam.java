package org.firstinspires.ftc.teamcode.other;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

public class BioBuzzCam {
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;

    public BioBuzzCam(HardwareMap hardwareMap){
        aprilTag = new AprilTagProcessor.Builder()
                .setCameraPose(new Position(DistanceUnit.CM,10,0,20,10),new YawPitchRollAngles(AngleUnit.DEGREES,0,45,0,10))
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .build();
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(CameraName.class,"Webcam"))
                .setCameraResolution(new Size(480,320))
                .enableLiveView(true)
                .addProcessor(aprilTag)
                .build();
    }
}
