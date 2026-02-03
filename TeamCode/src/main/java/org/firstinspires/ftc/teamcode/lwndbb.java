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

@TeleOp(name = "CameraTracking_PID_Search")
public class lwndbb extends LinearOpMode {

    private DcMotor cam;

    // геометрия камеры
    final double CAMERA_WIDTH = 720.0;

    // мёртвая зона
    final double DEADZONE_PX = 14.0;

    // PID коэффициенты
    final double KP = 0.0025;
    final double KI = 0.0002;
    final double KD = 0.0015;

    // ограничения
    final double MAX_POWER = 0.7;
    final double MAX_INTEGRAL = 300.0;

    // время «памяти» при потере тэга
    final double SEARCH_TIME = 1.0; // с

    // PID состояние
    private double integral = 0.0;
    private double lastError = 0.0;

    // состояние поиска
    private double lastPower = 0.0;
    private boolean tagWasVisible = false;

    private ElapsedTime loopTimer = new ElapsedTime();
    private ElapsedTime searchTimer = new ElapsedTime();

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
        loopTimer.reset();

        while (opModeIsActive()) {

            double power = 0.0;
            double dt = loopTimer.seconds();
            loopTimer.reset();

            List<AprilTagDetection> detections = aprilTag.getDetections();

            if (!detections.isEmpty() && dt > 0.0) {

                // тэг найден
                AprilTagDetection tag = detections.get(0);
                double error = tag.center.x - (CAMERA_WIDTH / 2.0);

                if (Math.abs(error) < DEADZONE_PX) {
                    error = 0.0;
                }

                integral += error * dt;
                integral = Range.clip(integral, -MAX_INTEGRAL, MAX_INTEGRAL);

                double derivative = (error - lastError) / dt;
                lastError = error;

                power = KP * error + KI * integral + KD * derivative;
                power = Range.clip(power, -MAX_POWER, MAX_POWER);

                // запоминаем состояние
                lastPower = power;
                tagWasVisible = true;
                searchTimer.reset();

            } else {

                // тэг потерян
                integral = 0.0;
                lastError = 0.0;

                if (tagWasVisible && searchTimer.seconds() < SEARCH_TIME) {
                    // крутимся в последнем направлении с последней скоростью
                    power = lastPower;
                } else {
                    power = 0.0;
                    tagWasVisible = false;
                }
            }

            cam.setPower(power);

            telemetry.addData("Power", power);
            telemetry.addData("Last power", lastPower);
            telemetry.addData("Search time", searchTimer.seconds());
            telemetry.update();
        }

        visionPortal.close();
    }
}
