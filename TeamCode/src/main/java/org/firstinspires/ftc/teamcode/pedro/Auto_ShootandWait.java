package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

@Autonomous(name = "Auto_BioBuzz_ShootThenWait", group = "Autonomous")
public class Auto_ShootandWait extends LinearOpMode {

    private Follower follower;
    private DcMotor intake;
    private DcMotorEx launcher;
    private CRServo windmillCR;
    private Servo leftIntake;
    private VoltageSensor voltageSensor;

    public final double START_RPM = 2400;
    public final double TICKS_PER_REV = 28;

    public final double LAUNCHER_KP = 26.0;
    public final double LAUNCHER_KI = 0.0;
    public final double LAUNCHER_KD = 0.0;
    public final double LAUNCHER_KF = 13.0;

    public final long WINDMILL_DELAY_MS = 1000;
    public final long SHOOT_DURATION_MS = 3000;
    public final long TOTAL_AUTO_MS = 30000;

    private final double SERVO_POS_0 = 0.02;

    private final Pose startPose = new Pose(-92.73, 13.05, Math.toRadians(181.41));

    private double startVoltage = 0;
    private long autoStartMs = 0;

    // Frozen RPM after shooting ends
    private double frozenLiveRpm = 0;
    private boolean shootingDone = false;

    @Override
    public void runOpMode() {
        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftIntake = hardwareMap.get(Servo.class, "leftintake");
        leftIntake.setPosition(SERVO_POS_0);

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(LAUNCHER_KP, LAUNCHER_KI, LAUNCHER_KD, LAUNCHER_KF));
        launcher.setVelocity(0);

        windmillCR = hardwareMap.get(CRServo.class, "windmillservo");

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        startVoltage = voltageSensor.getVoltage();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        waitForStart();
        autoStartMs = System.currentTimeMillis();

        // Shoot once and capture the last live RPM
        frozenLiveRpm = shootAndGetLastRpm(SHOOT_DURATION_MS, START_RPM);
        shootingDone = true;

        // Sleep until 30 seconds total
        long elapsed = System.currentTimeMillis() - autoStartMs;
        long remaining = TOTAL_AUTO_MS - elapsed;

        if (remaining > 0) {
            while (opModeIsActive() && System.currentTimeMillis() - autoStartMs < TOTAL_AUTO_MS) {
                telemetry.addData("Status", "Waiting after shoot");
                telemetry.addData("Target RPM", "%.0f", START_RPM);
                telemetry.addData("Live RPM (frozen)", "%.0f", frozenLiveRpm);
                telemetry.addData("Time remaining", "%.1f s",
                        (TOTAL_AUTO_MS - (System.currentTimeMillis() - autoStartMs)) / 1000.0);
                telemetry.update();
                sleep(100);
            }
        }

        stopAll();
        PoseStorage.currentPose = follower.pose();

        telemetry.clearAll();
        telemetry.addLine("Auto finished");
        telemetry.addData("Target RPM", "%.0f", START_RPM);
        telemetry.addData("Final Live RPM (frozen)", "%.0f", frozenLiveRpm);
        telemetry.addData("Start voltage", "%.2f V", startVoltage);
        telemetry.addData("End voltage", "%.2f V", voltageSensor.getVoltage());
        telemetry.update();

        sleep(2000);
        stopAll();
    }

    /**
     * Runs the shoot sequence and returns the last measured live RPM.
     */
    private double shootAndGetLastRpm(long durationMs, double rpm) {
        double tps = rpm * TICKS_PER_REV / 60.0;
        long startMs = System.currentTimeMillis();
        double lastLiveRpm = 0;

        while (opModeIsActive() && System.currentTimeMillis() - startMs < durationMs) {
            long elapsed = System.currentTimeMillis() - startMs;
            launcher.setVelocity(tps);

            if (elapsed >= WINDMILL_DELAY_MS && windmillCR != null) {
                windmillCR.setPower(-0.35);
            }
            intake.setPower(0.25);
            follower.update();

            // Update live RPM continuously while shooting
            lastLiveRpm = launcher.getVelocity() * 60.0 / TICKS_PER_REV;

            telemetry.addData("Status", "Shooting");
            telemetry.addData("Target RPM", "%.0f", rpm);
            telemetry.addData("Live RPM", "%.0f", lastLiveRpm);
            telemetry.addData("Shoot elapsed", "%.1f s", elapsed / 1000.0);
            telemetry.update();
        }

        stopAll();
        return lastLiveRpm;   // freeze this value
    }

    private void stopAll() {
        launcher.setVelocity(0);
        if (windmillCR != null) windmillCR.setPower(0);
        intake.setPower(0);
        follower.stop();
    }
}