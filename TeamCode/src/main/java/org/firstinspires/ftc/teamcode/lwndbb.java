package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@TeleOp(name = "CameraTracking_Stable")
public class lwndbb extends LinearOpMode {

    private DcMotor cam;

    // --- ПАРАМЕТРЫ ---
    final double CAMERA_WIDTH = 640.0;

    final double DEADZONE_PX = 14.0;    // погрешность в пикселях
    final double GAIN = 0.002;          // чувствительность
    final double MAX_POWER = 0.35;      // ограничение скорости

    final double FILTER_ALPHA = 0.9;    // фильтр ошибки (0.85–0.95)

    private double filteredError = 0.0;

    @Override
    public void runOpMode() throws InterruptedException {

        cam = hardwareMap.dcMotor.get("cam");
        cam.setDirection(DcMotor.Direction.FORWARD);
        cam.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        AprilTagProcessor aprilTag = new AprilTagProcessor.Builder().build();
        VisionPortal visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTag)
                .build();

        telemetry.addData("Status", "Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            double power = 0.0;
            List<AprilTagDetection> detections = aprilTag.getDetections();

            if (!detections.isEmpty()) {
                AprilTagDetection tag = detections.get(0);

                double rawError = tag.center.x - (CAMERA_WIDTH / 2.0);

                // экспоненциальный фильтр
                filteredError =
                        FILTER_ALPHA * filteredError +
                                (1.0 - FILTER_ALPHA) * rawError;

                if (Math.abs(filteredError) > DEADZONE_PX) {
                    power = filteredError * GAIN;
                    power = Range.clip(power, -MAX_POWER, MAX_POWER);
                } else {
                    power = 0.0;
                }

            } else {
                filteredError = 0.0;
                power = 0.0;
            }

            cam.setPower(power);

            telemetry.addData("Filtered error", filteredError);
            telemetry.addData("Power", power);
            telemetry.update();
        }

        visionPortal.close();
    }
}
