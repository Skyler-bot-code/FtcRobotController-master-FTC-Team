package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

@Autonomous(name = "BIOBUZZ: Find and Face Tag", group = "Test")
public class AutoBiobuzzFindTag extends LinearOpMode {
    private static final double SEARCH_POWER = 0.15;
    private static final double SEARCH_TIMEOUT_SECONDS = 6.0;
    private static final double ALIGN_TIMEOUT_SECONDS = 4.0;
    private static final double TURN_GAIN = 0.02;
    private static final double TURN_SIGN = 1.0;
    private static final double MIN_TURN_POWER = 0.10;
    private static final double MAX_TURN_POWER = 0.22;
    private static final double BEARING_TOLERANCE_DEGREES = 2.0;

    private DcMotor frontLeft, frontRight, backLeft, backRight;

    @Override
    public void runOpMode() {
        frontLeft = hardwareMap.get(DcMotor.class, "front_left_drive");
        frontRight = hardwareMap.get(DcMotor.class, "front_right_drive");
        backLeft = hardwareMap.get(DcMotor.class, "back_left_drive");
        backRight = hardwareMap.get(DcMotor.class, "back_right_drive");

        frontLeft.setDirection(DcMotor.Direction.FORWARD);
        frontRight.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.REVERSE);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        AprilTagLibrary.Builder library = new AprilTagLibrary.Builder();
        for (int id = 30; id <= 45; id++) {
            library.addTag(id, "BIOBUZZ " + id, 3.25, DistanceUnit.INCH);
        }

        AprilTagProcessor aprilTag = new AprilTagProcessor.Builder()
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(library.build())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .build();

        VisionPortal.Builder camera = new VisionPortal.Builder();
        camera.setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"));
        camera.addProcessor(aprilTag);
        VisionPortal portal = camera.build();

        try {
            boolean redAlliance = true;

            // INIT 阶段：B 选红方，X 选蓝方。
            while (!isStarted() && !isStopRequested()) {
                if (gamepad1.b) redAlliance = true;
                if (gamepad1.x) redAlliance = false;

                telemetry.addData(
                        "Alliance",
                        redAlliance ? "RED (B)" : "BLUE (X)"
                );
                telemetry.addLine("Camera must face forward.");
                telemetry.addLine("START: search, then turn toward the tag.");
                telemetry.update();
                sleep(50);
            }

            if (isStopRequested()) return;

            // 缓慢旋转，寻找本方标记，最多 6 秒。
            ElapsedTime timer = new ElapsedTime();
            AprilTagDetection target = null;

            while (opModeIsActive()
                    && timer.seconds() < SEARCH_TIMEOUT_SECONDS) {
                target = findTarget(aprilTag, redAlliance, -1);
                if (target != null) break;

                setTurnPower(SEARCH_POWER);
                telemetry.addLine("Searching for AprilTag...");
                telemetry.update();
                sleep(30);
            }

            stopDrive();

            if (target == null || !opModeIsActive()) {
                telemetry.addLine("No matching tag found. Robot stopped.");
                telemetry.update();
                return;
            }

            // 持续跟踪同一个 ID，按方位角修正机器人朝向。
            int targetId = target.id;
            int stableFrames = 0;
            boolean aligned = false;
            timer.reset();

            while (opModeIsActive()
                    && timer.seconds() < ALIGN_TIMEOUT_SECONDS) {
                target = findTarget(aprilTag, redAlliance, targetId);

                if (target == null) break;

                double bearing = target.ftcPose.bearing;

                if (Math.abs(bearing) <= BEARING_TOLERANCE_DEGREES) {
                    stopDrive();
                    stableFrames++;

                    if (stableFrames >= 5) {
                        aligned = true;
                        break;
                    }
                } else {
                    stableFrames = 0;

                    double turn = Range.clip(
                            bearing * TURN_GAIN,
                            -MAX_TURN_POWER,
                            MAX_TURN_POWER
                    );

                    if (Math.abs(turn) < MIN_TURN_POWER) {
                        turn = Math.copySign(MIN_TURN_POWER, turn);
                    }

                    setTurnPower(TURN_SIGN * turn);
                }

                telemetry.addData("Target ID", targetId);
                telemetry.addData("Bearing", "%.1f deg", bearing);
                telemetry.addData(
                        "Range",
                        "%.1f in",
                        target.ftcPose.range
                );
                telemetry.update();
                sleep(30);
            }

            stopDrive();

            telemetry.addData(
                    "Result",
                    aligned ? "Facing tag" : "Stopped without alignment"
            );
            telemetry.addData("Tag ID", targetId);

            if (target != null) {
                telemetry.addData(
                        "Camera-relative range",
                        "%.1f in",
                        target.ftcPose.range
                );
                telemetry.addData(
                        "Camera-relative bearing",
                        "%.1f deg",
                        target.ftcPose.bearing
                );
            }

            telemetry.update();
        } finally {
            stopDrive();
            portal.close();
        }
    }

    private AprilTagDetection findTarget(
            AprilTagProcessor aprilTag,
            boolean redAlliance,
            int requiredId
    ) {
        AprilTagDetection best = null;

        for (AprilTagDetection tag : aprilTag.getDetections()) {
            boolean isRed = tag.id >= 30 && tag.id <= 37;
            boolean isBlue = tag.id >= 38 && tag.id <= 45;

            if (!(redAlliance ? isRed : isBlue)
                    || (requiredId != -1 && tag.id != requiredId)
                    || tag.metadata == null
                    || tag.ftcPose == null) {
                continue;
            }

            if (best == null
                    || Math.abs(tag.ftcPose.bearing)
                    < Math.abs(best.ftcPose.bearing)) {
                best = tag;
            }
        }

        return best;
    }

    private void setTurnPower(double turn) {
        frontLeft.setPower(turn);
        backLeft.setPower(turn);
        frontRight.setPower(-turn);
        backRight.setPower(-turn);
    }

    private void stopDrive() {
        setTurnPower(0);
    }
}