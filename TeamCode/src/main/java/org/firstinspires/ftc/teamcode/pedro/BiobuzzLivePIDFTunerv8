
package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;

@TeleOp(name = "BioBuzz Live PIDF Tunerv7", group = "StarterBot")
public class BiobuzzLivePIDFTunerv7 extends OpMode {

    private Follower follower;
    private DcMotorEx launcher;
    private DcMotor intake;
    private CRServo windmillCR;
    private VoltageSensor battery;

    private final Pose START_POSE = new Pose(0, 0, 0);

    private double currentRPM = 2400;
    private final double MAX_RPM = 3000;
    private double currentP = 26.0;
    private double currentI = 0.0;
    private double currentD = 0.0;
    private double currentF = 13.0;

    private double windmillPower = 0.4;
    private final double WINDMILL_MIN = 0.1;
    private final double WINDMILL_MAX = 1.0;
    private final double WINDMILL_STEP = 0.1;

    private long windmillDelayMs = 2000;
    private final long MAX_WINDMILL_DELAY_MS = 6000;
    private final long MIN_WINDMILL_DELAY_MS = 0;
    private long shootStartMs = 0;
    private boolean wasShooting = false;

    private final long INTAKE_AFTER_WINDMILL_MS = 1000;

    private final double TICKS_PER_REV = 28;
    private final double STICK_DEADBAND = 0.08;
    private final double MANUAL_DRIVE_POWER = 0.45;

    // Voltage compensation
    private double nominalVoltage = 12.3;
    private final double NOMINAL_MIN = 11.0;
    private final double NOMINAL_MAX = 14.5;
    private final double NOMINAL_STEP = 0.1;

    private double voltageAtShoot = 0;
    private double compensatedRPMAtShoot = 0;
    private boolean shooterActive = false;

    // Scaling factor
    private double scalingFactor = 0.25;
    private final double SCALING_STEP = 0.01;
    private final double SCALING_MIN = 0.05;
    private final double SCALING_MAX = 1.5;

    // Edge detection
    private boolean leftBumperWasPressed = false;
    private boolean rightBumperWasPressed = false;
    private boolean yWasPressed = false;
    private boolean xWasPressed = false;
    private boolean aWasPressed = false;
    private boolean bWasPressed = false;
    private boolean dpadUpWasPressed = false;
    private boolean dpadDownWasPressed = false;
    private boolean gp2YWasPressed = false;
    private boolean gp2XWasPressed = false;
    private boolean gp2AWasPressed = false;
    private boolean gp2BWasPressed = false;
    private boolean gp2DpadLeftWasPressed = false;
    private boolean gp2DpadRightWasPressed = false;
    private boolean gp2DpadUpWasPressed = false;
    private boolean gp2DpadDownWasPressed = false;
    private boolean dpadLeftWasPressed = false;
    private boolean dpadRightWasPressed = false;
    private boolean gp2LeftBumperWasPressed = false;
    private boolean gp2RightBumperWasPressed = false;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(START_POSE);

        battery = hardwareMap.voltageSensor.iterator().next();

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        applyPIDF();

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        try {
            windmillCR = hardwareMap.get(CRServo.class, "windmillservo");
        } catch (Exception e) {
            windmillCR = null;
        }

        telemetry.addLine("=== BioBuzz Live PIDF Tunerv7 ===");
        telemetry.addLine("Right Trigger = Shooter → Windmill → Intake");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Manual drive
        double forward = -deadband(gamepad1.left_stick_y) * MANUAL_DRIVE_POWER;
        double strafe = deadband(gamepad1.left_stick_x) * MANUAL_DRIVE_POWER;
        double turn = deadband(gamepad1.right_stick_x) * 0.6;

        follower.manual(forward, strafe, turn);
        follower.update();

        // Gamepad 1 controls (RPM, PID)
        if (gamepad1.left_bumper && !leftBumperWasPressed)
            currentRPM = Math.min(MAX_RPM, currentRPM + 10);
        leftBumperWasPressed = gamepad1.left_bumper;

        if (gamepad1.right_bumper && !rightBumperWasPressed)
            currentRPM = Math.max(0, currentRPM - 10);
        rightBumperWasPressed = gamepad1.right_bumper;

        if (gamepad1.y && !yWasPressed) currentP += 1.0;
        yWasPressed = gamepad1.y;

        if (gamepad1.x && !xWasPressed)
            currentP = Math.max(0, currentP - 1.0);
        xWasPressed = gamepad1.x;

        if (gamepad1.a && !aWasPressed) currentI += 1.0;
        aWasPressed = gamepad1.a;

        if (gamepad1.b && !bWasPressed)
            currentI = Math.max(0, currentI - 1.0);
        bWasPressed = gamepad1.b;

        if (gamepad1.dpad_up && !dpadUpWasPressed) currentD += 1.0;
        dpadUpWasPressed = gamepad1.dpad_up;

        if (gamepad1.dpad_down && !dpadDownWasPressed)
            currentD = Math.max(0, currentD - 1.0);
        dpadDownWasPressed = gamepad1.dpad_down;

        if (gamepad1.dpad_left && !dpadLeftWasPressed) currentF += 1.0;
        dpadLeftWasPressed = gamepad1.dpad_left;

        if (gamepad1.dpad_right && !dpadRightWasPressed)
            currentF = Math.max(0, currentF - 1.0);
        dpadRightWasPressed = gamepad1.dpad_right;

        // Gamepad 2 controls
        if (gamepad2.y && !gp2YWasPressed)
            windmillPower = Math.min(WINDMILL_MAX, windmillPower + WINDMILL_STEP);
        gp2YWasPressed = gamepad2.y;

        if (gamepad2.x && !gp2XWasPressed)
            windmillPower = Math.max(WINDMILL_MIN, windmillPower - WINDMILL_STEP);
        gp2XWasPressed = gamepad2.x;

        if (gamepad2.dpad_right && !gp2DpadRightWasPressed) {
            windmillDelayMs = Math.min(MAX_WINDMILL_DELAY_MS, windmillDelayMs + 1000);
        }
        gp2DpadRightWasPressed = gamepad2.dpad_right;

        if (gamepad2.dpad_left && !gp2DpadLeftWasPressed) {
            windmillDelayMs = Math.max(MIN_WINDMILL_DELAY_MS, windmillDelayMs - 1000);
        }
        gp2DpadLeftWasPressed = gamepad2.dpad_left;

        if (gamepad2.dpad_up && !gp2DpadUpWasPressed) currentF += 1.0;
        gp2DpadUpWasPressed = gamepad2.dpad_up;

        if (gamepad2.dpad_down && !gp2DpadDownWasPressed)
            currentF = Math.max(0, currentF - 1.0);
        gp2DpadDownWasPressed = gamepad2.dpad_down;

        if (gamepad2.a && !gp2AWasPressed)
            nominalVoltage = Math.min(NOMINAL_MAX, nominalVoltage + NOMINAL_STEP);
        gp2AWasPressed = gamepad2.a;

        if (gamepad2.b && !gp2BWasPressed)
            nominalVoltage = Math.max(NOMINAL_MIN, nominalVoltage - NOMINAL_STEP);
        gp2BWasPressed = gamepad2.b;

        if (gamepad2.left_bumper && !gp2LeftBumperWasPressed) {
            scalingFactor = Math.max(SCALING_MIN, scalingFactor - SCALING_STEP);
        }
        gp2LeftBumperWasPressed = gamepad2.left_bumper;

        if (gamepad2.right_bumper && !gp2RightBumperWasPressed) {
            scalingFactor = Math.min(SCALING_MAX, scalingFactor + SCALING_STEP);
        }
        gp2RightBumperWasPressed = gamepad2.right_bumper;

        // ---- Shooting sequence ----
        double liveVoltage = battery.getVoltage();
        boolean shooting = gamepad1.right_trigger > 0.3;

        if (shooting) {
            if (!wasShooting) {
                voltageAtShoot = liveVoltage;
                double ratio = nominalVoltage / Math.max(voltageAtShoot, 0.1);
                double multiplier = 1.0 + (ratio - 1.0) * scalingFactor;

                compensatedRPMAtShoot = currentRPM * multiplier;
                compensatedRPMAtShoot = Math.max(0,
                        Math.min(compensatedRPMAtShoot, MAX_RPM + 500));

                shootStartMs = System.currentTimeMillis();
                shooterActive = true;
            }

            applyPIDF();

            double tps = compensatedRPMAtShoot * TICKS_PER_REV / 60.0;
            launcher.setVelocity(tps);

            long elapsed = System.currentTimeMillis() - shootStartMs;

            // Windmill starts after windmillDelayMs
            boolean windmillOn = (windmillCR != null && elapsed >= windmillDelayMs);

            if (windmillCR != null) {
                windmillCR.setPower(windmillOn ? -windmillPower : 0);
            }

            // Intake starts 1 second after windmill
            boolean intakeOn = (elapsed >= windmillDelayMs + INTAKE_AFTER_WINDMILL_MS);

            // FIX: Reversed intake direction
            intake.setPower(intakeOn ? 0.2 : 0);

        } else {
            launcher.setVelocity(0);

            if (windmillCR != null) windmillCR.setPower(0);

            intake.setPower(0);
            shooterActive = false;
        }

        wasShooting = shooting;

        // Telemetry
        double liveRPM = launcher.getVelocity() * 60.0 / TICKS_PER_REV;
        double precompensatedLiveRPM = liveRPM;
        double compensatedLiveRPM = liveRPM *
                ((((nominalVoltage / Math.max(liveVoltage, 0.1)) - 1)
                * scalingFactor) + 1);

        Pose current = follower.pose();

        telemetry.clearAll();
        telemetry.addData("X", "%.2f", current.x());
        telemetry.addData("Y", "%.2f", current.y());
        telemetry.addData("Heading", "%.1f", Math.toDegrees(current.heading()));
        telemetry.addLine("----------------");
        telemetry.addData("Live Voltage", "%.2f V", liveVoltage);
        telemetry.addData("Nominal Voltage", "%.1f V", nominalVoltage);
        telemetry.addData("Set RPM", "%.0f", currentRPM);
        telemetry.addData("Live RPM", "%.0f", liveRPM);
        telemetry.addData("P", "%.1f", currentP);
        telemetry.addData("I", "%.1f", currentI);
        telemetry.addData("D", "%.1f", currentD);
        telemetry.addData("F", "%.1f", currentF);
        telemetry.addData("Windmill Power", "%.1f", windmillPower);
        telemetry.addData("Windmill Delay", "%d s", windmillDelayMs / 1000);
        telemetry.addData("Intake Delay after Windmill", "1 s");
        telemetry.addData("Scaling Factor", "%.2f", scalingFactor);
        telemetry.addData("Intake", intake.getPower() != 0 ? "ON" : "off");
        telemetry.addLine("Right Trigger = Shooter → Windmill → Intake");
        telemetry.addLine("----------------");

        if (shooterActive) {
            telemetry.addLine(">>> SHOOTER ACTIVE <<<");
            telemetry.addData("Voltage at click", "%.2f V", voltageAtShoot);
            telemetry.addData("Compensated RPM", "%.0f", compensatedRPMAtShoot);
        }

        telemetry.update();
    }

    private void applyPIDF() {
        launcher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(currentP, currentI, currentD, currentF)
        );
    }

    private double deadband(double v) {
        return Math.abs(v) < STICK_DEADBAND ? 0 : v;
    }

    @Override
    public void stop() {
        follower.stop();
        launcher.setVelocity(0);

        if (windmillCR != null) windmillCR.setPower(0);

        intake.setPower(0);
    }
}
