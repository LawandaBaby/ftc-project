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

@TeleOp(name = "CameraTracking_PID_SearchFixed")
public class lwndbb extends LinearOpMode {

    private DcMotor cam;

    final double CAMERA_WIDTH = 640.0;
    final double DEADZONE_PX = 14.0;

    // PID
    final double KP = 0.0025;
    final double KI = 0.00002;
    final double KD = 0.0015;

    final double MAX_POWER = 0.35;
    final double MAX_INTEGRAL = 300.0;

    // поиск
    final double SEARCH_TIME = 0.3;     // с
    final double SEARCH_POWER = 0.18;   // фиксированная скорость поиска

    // PID состояние
    private double integral = 0.0;
    private double lastError = 0.0;

    // состояние поиска
    private int lastDirection = 0; // -1 влево, +1 вправо
    private boolean tagWasVisible = false;

    private ElapsedTime loopTimer = new ElapsedTime();
    private ElapsedTime searchTimer = new ElapsedTime();

    @Override
    public void runOpMode() throws InterruptedException {

        cam = hardwareMap.dcMotor.get("cam");
        cam.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        AprilTagProcessor aprilTag = new AprilTagProcessor.Builder().build();
        VisionPortal visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTag)
                .build();

        waitForStart();
        loopTimer.reset();

        while (opModeIsActive()) {

            double dt = loopTimer.seconds();
            loopTimer.reset();

            List<AprilTagDetection> detections = aprilTag.getDetections();
            double power;

            if (!detections.isEmpty() && dt > 0.0) {
                power = trackTag(detections.get(0), dt);
            } else {
                power = handleLostTag();
            }

            cam.setPower(power);

            telemetry.addData("Power", power);
            telemetry.addData("Direction", lastDirection);
            telemetry.addData("Search time", searchTimer.seconds());
            telemetry.update();
        }

        visionPortal.close();
    }

    private double trackTag(AprilTagDetection tag, double dt) {

        double error = tag.center.x - (CAMERA_WIDTH / 2.0);

        if (Math.abs(error) < DEADZONE_PX) {
            error = 0.0;
        }

        // запоминаем направление по ошибке
        if (error != 0.0) {
            lastDirection = error > 0 ? 1 : -1;
        }

        integral += error * dt;
        integral = Range.clip(integral, -MAX_INTEGRAL, MAX_INTEGRAL);

        double derivative = (error - lastError) / dt;
        lastError = error;

        double power = KP * error + KI * integral + KD * derivative;
        power = Range.clip(power, -MAX_POWER, MAX_POWER);

        tagWasVisible = true;
        searchTimer.reset();

        return power;
    }

    private double handleLostTag() {

        integral = 0.0;
        lastError = 0.0;

        if (tagWasVisible && searchTimer.seconds() < SEARCH_TIME && lastDirection != 0) {
            return - lastDirection * SEARCH_POWER;
        }

        tagWasVisible = false;
        return 0.0;
    }
}
