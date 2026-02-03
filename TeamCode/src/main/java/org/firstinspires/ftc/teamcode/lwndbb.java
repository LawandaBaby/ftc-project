package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@TeleOp(name = "CameraTracking_PID")
public class lwndbb extends LinearOpMode {

    private DcMotor cam;

    // геометрия камеры
    final double CAMERA_WIDTH = 640.0;

    // мёртвая зона по пикселям
    final double DEADZONE_PX = 14.0;

    // PID коэффициенты (подбираются вручную)
    final double KP = 0.0025;
    final double KI = 0.00002;
    final double KD = 0.0015;

    // ограничения
    final double MAX_POWER = 0.35;
    final double MAX_INTEGRAL = 300.0;

    // переменные PID
    private double integral = 0.0;
    private double lastError = 0.0;

    private ElapsedTime timer = new ElapsedTime();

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
        timer.reset();

        while (opModeIsActive()) {

            double power = 0.0;
            double dt = timer.seconds();
            timer.reset();

            List<AprilTagDetection> detections = aprilTag.getDetections();

            if (!detections.isEmpty() && dt > 0.0) {

                AprilTagDetection tag = detections.get(0);

                // ошибка: смещение тега от центра экрана
                double error = tag.center.x - (CAMERA_WIDTH / 2.0);

                if (Math.abs(error) < DEADZONE_PX) {
                    error = 0.0;
                }

                // интеграл с ограничением
                integral += error * dt;
                integral = Range.clip(integral, -MAX_INTEGRAL, MAX_INTEGRAL);

                // производная
                double derivative = (error - lastError) / dt;
                lastError = error;

                // PID формула
                power =
                        KP * error +
                                KI * integral +
                                KD * derivative;

                power = Range.clip(power, -MAX_POWER, MAX_POWER);

            } else {
                // если тега нет — всё обнуляем
                integral = 0.0;
                lastError = 0.0;
                power = 0.0;
            }

            cam.setPower(power);

            telemetry.addData("Error", lastError);
            telemetry.addData("Integral", integral);
            telemetry.addData("Power", power);
            telemetry.update();
        }

        visionPortal.close();
    }
}
