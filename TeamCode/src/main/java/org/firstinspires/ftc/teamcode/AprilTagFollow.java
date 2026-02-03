package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
//import com.acmerobotics.dashboard.FtcDashboard;
//import org.firstinspires.ftc.vision.VisionPortal;
//import org.firstinspires.ftc.vision.apriltag.AprilTagDetectionPipeline;


import java.util.List;

@TeleOp(name = "FollowApril")
public class AprilTagFollow extends LinearOpMode {

    DcMotor left;
    DcMotor right;
    DcMotor camera;

    VisionPortal visionPortal;
    AprilTagProcessor aprilTag;

    // ===== PID ПЕРЕМЕННЫЕ =====
    double kp = 0.0015;   // пропорциональный
    double ki = 0.0;     // интегральный
    double kd = 0.000001;  // дифференциальный

    double integral = 0;
    double lastError = 0;
    long lastTime = 0;
    // ==========================

    @Override
    public void runOpMode() throws InterruptedException {

        right = hardwareMap.get(DcMotor.class, "right");
        left  = hardwareMap.get(DcMotor.class, "left");
        camera = hardwareMap.get(DcMotor.class, "camera");

        aprilTag = new AprilTagProcessor.Builder().build();
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTag)
                .build();

        waitForStart();
        lastTime = System.nanoTime();

        while (opModeIsActive()) {

            List<AprilTagDetection> detections = aprilTag.getDetections();

            if (!detections.isEmpty()) {

                AprilTagDetection tag = detections.get(0);

                double x = tag.center.x;
                double screenCenter = 640 / 2.0;
                double Cleanerror = x - screenCenter;
                double error = Cleanerror * 2;


                // PID РАСЧЁТ
                long now = System.nanoTime();
                double dt = (now - lastTime) / 1e9;
                lastTime = now;

                integral += error * dt;
                double derivative = (error - lastError) / dt;
                lastError = error;

                double output = kp * error + ki * integral + kd * derivative;

                // ограничение мощности
                output = Math.max(-0.5, Math.min(0.5, output));

                camera.setPower(-output);
                // ======================
            } else {
                camera.setPower(0);
                integral = 0;
                lastError = 0;
            }

            right.setPower(gamepad1.right_stick_y + gamepad1.left_stick_x);
            left.setPower(-gamepad1.right_stick_y + gamepad1.left_stick_x);
        }
    }
}
