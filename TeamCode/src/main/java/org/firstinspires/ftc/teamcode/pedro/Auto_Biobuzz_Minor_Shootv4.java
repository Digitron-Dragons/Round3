package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import static com.pedropathing.api.Paths.*;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import java.util.List;

@Autonomous(name = "Auto_BioBuzz_Minor_Shootv4", group = "Autonomous")
public class Auto_Biobuzz_Minor_Shootv4 extends LinearOpMode {

    private Follower follower;
    private DcMotorEx launcher;
    private DcMotor intake;
    private CRServo windmillCR;
    private Limelight3A limelight;

    // ===================== POSES =====================
    private final Pose START_POSE = new Pose(90.84, 89.75, Math.toRadians(89.8));
    private final Pose SHOOT_POSE = new Pose(73.15, 53.59, Math.toRadians(36.64));
    private final Pose PARK_POSE  = new Pose(75.66, 84.35, Math.toRadians(90.0));

    // ===================== SHOOTER SETTINGS =====================
    public final double SHOOT_RPM = 2440;
    public final double TICKS_PER_REV = 28;
    public final double LAUNCHER_P = 26.0;
    public final double LAUNCHER_I = 0.0;
    public final double LAUNCHER_D = 0.0;
    public final double LAUNCHER_F = 13.0;

    public final long SHOOT_DURATION_MS = 3000;
    public final long WINDMILL_DELAY_MS = 1000;
    public final long SCAN_TIMEOUT_MS = 23000;   // 23 seconds of scanning

    // Tags we look for
    private final int[] TARGET_TAGS = {42, 43, 44, 45};

    @Override
    public void runOpMode() {
        // ========== 1. HARDWARE SETUP ==========
        intake = hardwareMap.get(DcMotor.class, "intake");

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(LAUNCHER_P, LAUNCHER_I, LAUNCHER_D, LAUNCHER_F));
        launcher.setVelocity(0);

        try {
            windmillCR = hardwareMap.get(CRServo.class, "windmillservo");
        } catch (Exception e) {
            windmillCR = null;
        }

        // Limelight
        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(0);   // Change if your AprilTag pipeline is different
            limelight.start();
        } catch (Exception e) {
            limelight = null;
        }

        // ========== 2. PEDRO FOLLOWER SETUP ==========
        follower = Constants.create(hardwareMap);
        follower.setPose(START_POSE);

        telemetry.addData("Status", "Ready");
        telemetry.addData("Start", "X=%.2f Y=%.2f H=%.1f", START_POSE.x(), START_POSE.y(), Math.toDegrees(START_POSE.heading()));
        telemetry.update();

        waitForStart();

        // ========== 3. MAIN SEQUENCE ==========
        // Step 1: Drive to shoot pose
        telemetry.addLine("Driving to shoot position...");
        telemetry.update();
        goToPose(SHOOT_POSE);

        // Step 2: Wait up to 23 seconds while constantly checking for tags 42-45
        telemetry.addLine("Scanning for tags (up to 23 sec)...");
        telemetry.update();
        boolean tagSeen = scanForTags(SCAN_TIMEOUT_MS);

        // Step 3: Shoot only if a target tag was seen
        if (tagSeen) {
            telemetry.addLine("Tag seen — Shooting...");
            telemetry.update();
            shoot(SHOOT_DURATION_MS, SHOOT_RPM);
        } else {
            telemetry.addLine("No target tag seen after 23s — skipping shoot");
            telemetry.update();
            sleep(500);
        }

        // Step 4: Drive to park pose
        telemetry.addLine("Driving to park...");
        telemetry.update();
        goToPose(PARK_POSE);

        // ========== 4. CLEANUP ==========
        follower.stop();
        launcher.setVelocity(0);
        if (windmillCR != null) windmillCR.setPower(0);
        intake.setPower(0);
        if (limelight != null) limelight.stop();

        PoseStorage.currentPose = follower.pose();

        telemetry.addLine("Done");
        telemetry.addData("Saved pose", "X=%.2f Y=%.2f H=%.1f",
                follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }

    // ===================== FUNCTIONS =====================

    // Wait up to timeoutMs while constantly checking for target tags.
    // Shows which tags are currently visible.
    // Returns true as soon as any of tags 42, 43, 44, or 45 is seen.
    private boolean scanForTags(long timeoutMs) {
        long startMs = System.currentTimeMillis();
        while (opModeIsActive() && (System.currentTimeMillis() - startMs) < timeoutMs) {
            follower.update();   // keep Pedro alive

            String seenTags = getVisibleTargetTags();
            long elapsed = System.currentTimeMillis() - startMs;
            long remaining = (timeoutMs - elapsed) / 1000;

            telemetry.clearAll();
            telemetry.addData("Scanning", "%d sec remaining", remaining);
            telemetry.addData("Tags seen", seenTags.isEmpty() ? "none" : seenTags);
            telemetry.update();

            if (!seenTags.isEmpty()) {
                telemetry.addLine("Target tag detected!");
                telemetry.update();
                return true;
            }
            sleep(50);   // small delay so we don't spin the loop too hard
        }
        return false;
    }

    // Returns a string of all target tags currently visible (e.g. "42 44")
    // Returns empty string if none of 42-45 are seen.
    private String getVisibleTargetTags() {
        if (limelight == null) return "";

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return "";

        List<FiducialResult> tags = result.getFiducialResults();
        if (tags == null || tags.isEmpty()) return "";

        StringBuilder seen = new StringBuilder();
        for (FiducialResult tag : tags) {
            int id = tag.getFiducialId();
            for (int target : TARGET_TAGS) {
                if (id == target) {
                    if (seen.length() > 0) seen.append(" ");
                    seen.append(id);
                    break;
                }
            }
        }
        return seen.toString();
    }

    // Simple drive to a pose
    private void goToPose(Pose target) {
        Pose current = follower.pose();
        Path path = line(current, target).linear(current, target);

        follower.follow(path);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
        }
        follower.stop();
    }

    // Shoot for the given duration at the given RPM
    // Windmill starts after WINDMILL_DELAY_MS
    private void shoot(long durationMs, double rpm) {
        double tps = rpm * TICKS_PER_REV / 60.0;
        long startMs = System.currentTimeMillis();

        while (opModeIsActive() && System.currentTimeMillis() - startMs < durationMs) {
            long elapsed = System.currentTimeMillis() - startMs;

            launcher.setVelocity(tps);

            if (elapsed >= WINDMILL_DELAY_MS && windmillCR != null) {
                windmillCR.setPower(-0.35);
            }

            intake.setPower(0.25);
            follower.update();
        }

        launcher.setVelocity(0);
        if (windmillCR != null) windmillCR.setPower(0);
        intake.setPower(0);
    }
}