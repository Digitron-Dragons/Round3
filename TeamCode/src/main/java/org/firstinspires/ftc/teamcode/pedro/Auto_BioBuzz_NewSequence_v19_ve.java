package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import static com.pedropathing.api.Paths.*;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.ArrayList;
import java.util.List;

@Autonomous(name = "Auto_BioBuzz_NewSequence_v19_ve", group = "Autonomous")
public class Auto_BioBuzz_NewSequence_v19_ve extends LinearOpMode {

    private Follower follower;
    private DcMotor intake;
    private DcMotorEx launcher;
    private CRServo windmillCR;
    private VoltageSensor voltageSensor;
    private Limelight3A limelight;

    public final double START_RPM = 2700;
    public final double TICKS_PER_REV = 28;

    public final double LAUNCHER_KP = 23.0;
    public final double LAUNCHER_KI = 0.0;
    public final double LAUNCHER_KD = 0.0;
    public final double LAUNCHER_KF = 10.0;

    public final long WINDMILL_DELAY_MS = 1000;
    public final long SHOOT_DURATION_MS = 3000;

    public final double ARRIVE_DISTANCE = 0.6;
    public final double HEADING_TOLERANCE = 1.0;
    public final double FINAL_DRIVE_POWER = 0.08;
    public final double TURN_POWER = 0.08;

    private final Pose startPose   = new Pose(-92.73, 13.05, Math.toRadians(181.41));
    private final Pose gardenPose1 = new Pose(-74.31, 89.52, Math.toRadians(180.99));
    private final Pose gardenPose2 = new Pose(-93.15, 89.55, Math.toRadians(180.92));
    private final Pose shootpose   = new Pose(-79.83, 51.95, Math.toRadians(148.60));
    private final Pose middlePose  = new Pose(-48.521, 54.14, Math.toRadians(181.23));

    private double startVoltage = 0;
    private long autoStartMs = 0;
    private final ArrayList<String> log = new ArrayList<>();

    @Override
    public void runOpMode() {
        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(LAUNCHER_KP, LAUNCHER_KI, LAUNCHER_KD, LAUNCHER_KF));
        launcher.setVelocity(0);

        windmillCR = hardwareMap.get(CRServo.class, "windmillservo");

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.start();

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        startVoltage = voltageSensor.getVoltage();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        waitForStart();
        autoStartMs = System.currentTimeMillis();
        logPose("START");

        // 1. Shoot at start
        shoot(SHOOT_DURATION_MS, START_RPM);
        log("Shoot at start");

        // 2. Collect from garden
        goToPose(gardenPose1, false);
        logPose("Garden 1");
        intake.setPower(1.0);

        goToPose(gardenPose2, false);
        logPose("Garden 2");
        sleepTracked(800, "sleep after Garden 2");
        intake.setPower(0);

        // 3. Go to shoot pose and hold still
        goToPose(startPose, false);
        holdStill(2000);
        logPose("Start Pose");
        sleepTracked(1000, "wait 1s for tag check");

        // 4. Check tags with better telemetry
        boolean tagsVisible = false;
        String seenTags = "none";
        for (int attempt = 0; attempt < 5; attempt++) {
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                List<FiducialResult> tags = result.getFiducialResults();
                if (tags != null && !tags.isEmpty()) {
                    StringBuilder sb = new StringBuilder();
                    for (FiducialResult tag : tags) {
                        int id = tag.getFiducialId();
                        sb.append(id).append(" ");
                        if (id == 38 || id == 39 || id == 40 || id == 41) {
                            tagsVisible = true;
                        }
                    }
                    seenTags = sb.toString().trim();
                    if (tagsVisible) break;
                }
            }
            sleep(200);
        }

        log("Tags 38/39/40/41 visible: " + tagsVisible);
        log("Tags seen: " + seenTags);
        telemetry.addData("Tags seen", seenTags);
        telemetry.addData("Any of 38-41?", tagsVisible);
        telemetry.update();

        if (tagsVisible) {
            log("Tags VISIBLE → shoot, then middle");
            holdStill(300);
            shoot(SHOOT_DURATION_MS, START_RPM);
            log("Shoot at shoot pose");

            goToPose(middlePose, false);
            logPose("Middle Pose");
        } else {
            log("Tags NOT visible → go to middle");
            goToPose(middlePose, false);
            logPose("Middle Pose");
        }

        follower.stop();
        follower.update();
        stopAll();

        double endVoltage = voltageSensor.getVoltage();
        long totalMs = System.currentTimeMillis() - autoStartMs;

        telemetry.clearAll();
        telemetry.addLine("========== AUTO SUMMARY ==========");
        telemetry.addData("Total time", "%.1f s", totalMs / 1000.0);
        telemetry.addData("Voltage used", "%.3f V", startVoltage - endVoltage);
        telemetry.addLine("----------------------------------");
        for (String line : log) telemetry.addLine(line);
        telemetry.addLine("========== END SUMMARY ==========");
        telemetry.update();

        sleep(8000);
        stopAll();
    }

    private void holdStill(long ms) {
        follower.stop();
        follower.update();
        long start = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() - start < ms) {
            follower.update();
            sleep(20);
        }
    }

    private boolean isTagVisible(int tagId) {
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            List<FiducialResult> tags = result.getFiducialResults();
            if (tags != null) {
                for (FiducialResult tag : tags) {
                    if (tag.getFiducialId() == tagId) return true;
                }
            }
        }
        return false;
    }

    private void logPose(String label) {
        Pose p = follower.pose();
        long t = System.currentTimeMillis() - autoStartMs;
        String msg = String.format("[%5.1fs] %-18s  X=%7.2f  Y=%7.2f  H=%6.1f°",
                t / 1000.0, label, p.x(), p.y(), Math.toDegrees(p.heading()));
        log.add(msg);
        telemetry.clearAll();
        telemetry.addLine(msg);
        telemetry.update();
    }

    private void log(String text) {
        long t = System.currentTimeMillis() - autoStartMs;
        String msg = String.format("[%5.1fs] %s", t / 1000.0, text);
        log.add(msg);
        telemetry.addLine(msg);
        telemetry.update();
    }

    private void sleepTracked(long ms, String label) {
        long start = System.currentTimeMillis();
        sleep(ms);
        long actual = System.currentTimeMillis() - start;
        log(label + " (planned " + ms + " ms, actual " + actual + " ms)");
    }

    private void goToPose(Pose target, boolean fineTune) {
        Pose current = follower.pose();
        Path path = line(current, target).linear(current, target);

        follower.follow(path);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
        }
        follower.stop();

        finalDriveTo(target, 600);
        turnToHeading(target.heading(), 400);

        if (fineTune) {
            finalDriveTo(target, 1000);
            turnToHeading(target.heading(), 800);
            sleep(150);
        }
    }

    private void finalDriveTo(Pose target, long maxMs) {
        long start = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() - start < maxMs) {
            Pose current = follower.pose();
            double dx = target.x() - current.x();
            double dy = target.y() - current.y();
            if (Math.hypot(dx, dy) <= ARRIVE_DISTANCE) break;

            double headingRad = current.heading();
            double forward = dx * Math.cos(headingRad) + dy * Math.sin(headingRad);
            double strafe  = -dx * Math.sin(headingRad) + dy * Math.cos(headingRad);
            double mag = Math.hypot(forward, strafe);
            if (mag > 0.01) {
                double power = (Math.hypot(dx, dy) < 0.5) ? FINAL_DRIVE_POWER * 0.4 : FINAL_DRIVE_POWER;
                forward = (forward / mag) * power;
                strafe  = (strafe / mag) * 0.15;
            }
            follower.manual(forward, strafe, 0);
            follower.update();
        }
        follower.stop();
    }

    private void turnToHeading(double targetHeadingRad, long maxMs) {
        long start = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() - start < maxMs) {
            double error = wrapAngle(targetHeadingRad - follower.pose().heading());
            if (Math.abs(Math.toDegrees(error)) < HEADING_TOLERANCE) break;
            follower.manual(0, 0, Math.signum(error) * TURN_POWER);
            follower.update();
        }
        follower.stop();
    }

    private void shoot(long durationMs, double rpm) {
        double tps = rpm * TICKS_PER_REV / 60.0;
        long startMs = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() - startMs < durationMs) {
            long elapsed = System.currentTimeMillis() - startMs;
            launcher.setVelocity(tps);
            if (elapsed >= WINDMILL_DELAY_MS && windmillCR != null) {
                windmillCR.setPower(-0.35);
            }
            follower.update();
        }
        stopAll();
    }

    private double wrapAngle(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }

    private void stopAll() {
        launcher.setVelocity(0);
        if (windmillCR != null) windmillCR.setPower(0);
        intake.setPower(0);
        follower.stop();
    }
}