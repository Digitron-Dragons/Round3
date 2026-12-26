package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import static com.pedropathing.api.Paths.*;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

@TeleOp(name = "BioBuzzMoveTeleop_v65", group = "StarterBot")
public class BioBuzzMoveTeleop_v65 extends OpMode {

    private Follower follower;
    private DcMotorEx launcher;
    private DcMotor intake;
    private CRServo windmillCR;
    private Servo leftIntake;
    private VoltageSensor voltageSensor;

    private final Pose FALLBACK_START = new Pose(26.21, 87.39, Math.toRadians(86.97));

    private final double HIVE_X = -36.06;//-33.87;
    private final double HIVE_Y = 21.06;//17.85;
   // private final double HIVE_X = -33.87;
   // private final double HIVE_Y = 17.85;

    private final double FIELD_CENTER_X = 0.0;
    private final double FIELD_CENTER_Y = 0.0;

    private final double MIN_DISTANCE = 36.0;   // 3 ft
    private final double MAX_DISTANCE = 72.0;   // 5 ft
    private final double MIN_ANGLE = 120.0;
    private final double MAX_ANGLE = 210.0;

    private final double[] G2_B     = {-82.81, -43.33};
    private final double[] G2_Y     = {-84.67, -15.8};
    private final double[] G2_A     = {-76.03, 74.86};
    private final double[] G2_X     = {-82.43, 55.03};
    private final double[] G2_RB    = {-84.26, 17.52};

    private final double[] G2_DPAD_DOWN  = {82.85, -45.87};
    private final double[] G2_DPAD_UP    = {84.67, -15.8};
    private final double[] G2_DPAD_LEFT  = {76.03, 74.86};
    private final double[] G2_DPAD_RIGHT = {82.43, 55.03};
    private final double[] G2_LB         = {84.26, 17.52};

    private final double G2_B_H     = 226.0;
    private final double G2_Y_H     = 210.60;
    private final double G2_A_H     = 131.90;
    private final double G2_X_H     = 147.20;
    private final double G2_RB_H    = 179.80;
    private final double G2_DPAD_DOWN_H  = 313.6;
    private final double G2_DPAD_UP_H    = 332.2;
    private final double G2_DPAD_LEFT_H  = 41.9;
    private final double G2_DPAD_RIGHT_H = 31.5;
    private final double G2_LB_H         = 358.5;

    private final double[][] ALL_SPOTS = {
            G2_X, G2_Y, G2_A, G2_B, G2_RB,
            G2_DPAD_DOWN, G2_DPAD_UP, G2_DPAD_LEFT, G2_DPAD_RIGHT, G2_LB
    };

    private final double[] ALL_HEADINGS = {
            G2_X_H, G2_Y_H, G2_A_H, G2_B_H, G2_RB_H,
            G2_DPAD_DOWN_H, G2_DPAD_UP_H, G2_DPAD_LEFT_H, G2_DPAD_RIGHT_H, G2_LB_H
    };

    private final double[] ALL_RPMS = {
            2450, 2450, 2490, 2600, 2430,
            2460, 2460, 2490, 2530, 2430
    };

    public final double ARRIVE_DISTANCE = 0.6;
    public final double HEADING_TOLERANCE = 0.4;
    public final double TURN_POWER = 0.25;
    public final double FINAL_DRIVE_POWER = 0.12;

    public final double HOLD_REVERSE_RPM = -400;
    public final double TICKS_PER_REV = 28;

    public final double LAUNCHER_KP = 26.0;
    public final double LAUNCHER_KI = 0.0;
    public final double LAUNCHER_KD = 0.0;
    public final double LAUNCHER_KF = 13.0;

    public final long WINDMILL_DELAY_MS = 1000;
    public final long SHOOT_DURATION_MS = 5000;

    public final double ARM_DOWN = 0.56;
    public final double ARM_UP = 0.02;

    public final double MAX_DRIVE_SPEED = 1.00;
    public final double MAX_STRAFE_SPEED = 0.50;

    public final double SHOOT_INTAKE_POWER = 0.5;
    public final double LEFT_TRIGGER_INTAKE_POWER = 1.0;

    // Voltage compensation defaults (from tuner)
    private final double NOMINAL_VOLTAGE = 12.3;
    private final double SCALING_FACTOR = 0.25;
    private final double MAX_COMPENSATED_RPM = 3500;

    private double[] activeTarget = G2_X;
    private double activeHeadingDeg = G2_X_H;
    private double activeRpm = 2700;          // base RPM before compensation
    private double compensatedRpm = 2700;     // final RPM sent to shooter

    private boolean usingPath = false;
    private boolean finalDrive = false;
    private boolean turning = false;
    private boolean autoShoot = false;
    private boolean manualShoot = false;
    private long shootStartMs = 0;
    private long manualShootStartMs = 0;

    private boolean g1XWas = false;
    private boolean g1AWas = false;
    private boolean g1YWas = false;
    private boolean yButtonActive = false;
    private Pose startPoseUsed;

    private double voltageAtShoot = 0;
    private double baseRpmAtShoot = 0;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        if (PoseStorage.currentPose != null &&
                (Math.abs(PoseStorage.currentPose.x()) > 1 || Math.abs(PoseStorage.currentPose.y()) > 1)) {
            startPoseUsed = PoseStorage.currentPose;
        } else {
            startPoseUsed = FALLBACK_START;
        }

        follower.setPose(startPoseUsed);

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(LAUNCHER_KP, LAUNCHER_KI, LAUNCHER_KD, LAUNCHER_KF));
        launcher.setVelocity(0);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        windmillCR = hardwareMap.get(CRServo.class, "windmillservo");
        leftIntake = hardwareMap.get(Servo.class, "leftintake");
        leftIntake.setPosition(ARM_UP);

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
    }

    @Override
    public void start() {
        follower.setPose(startPoseUsed);
        follower.update();
    }

    @Override
    public void loop() {
        follower.update();
        Pose current = follower.pose();
        double currentHeadingDeg = Math.toDegrees(current.heading());
        double liveVoltage = voltageSensor.getVoltage();

        if (gamepad1.y && !g1YWas) {
            yButtonActive = true;
            goToSafeZoneFromCurrent();
        }
        g1YWas = gamepad1.y;

        if (gamepad1.x && !g1XWas) {
            yButtonActive = false;
            goToNearestSpotFixedHeading();
        }
        g1XWas = gamepad1.x;

        if (gamepad1.a && !g1AWas) {
            yButtonActive = false;
            goToNearestSpotAtan2();
        }
        g1AWas = gamepad1.a;

        if (Math.abs(gamepad1.left_stick_y) > 0.15 ||
                Math.abs(gamepad1.left_stick_x) > 0.15 ||
                Math.abs(gamepad1.right_stick_x) > 0.15) {
            usingPath = false;
            finalDrive = false;
            turning = false;
            autoShoot = false;
            manualShoot = false;
            yButtonActive = false;
            launcher.setVelocity(0);
            if (windmillCR != null) windmillCR.setPower(0);
            intake.setPower(0);
            drive(0, 0, 0);
        }

        double dx = activeTarget[0] - current.x();
        double dy = activeTarget[1] - current.y();
        double distance = Math.hypot(dx, dy);
        double headingErrorDeg = wrapDeg(activeHeadingDeg - currentHeadingDeg);

        if (usingPath) {
            if (!follower.isBusy()) {
                usingPath = false;
                finalDrive = true;
                drive(0, 0, 0);
            }
        } else if (finalDrive) {
            if (distance <= ARRIVE_DISTANCE) {
                finalDrive = false;
                turning = true;
                drive(0, 0, 0);
            } else {
                double headingRad = Math.toRadians(currentHeadingDeg);
                double forward = (dx * Math.cos(headingRad) + dy * Math.sin(headingRad));
                double strafe  = (-dx * Math.sin(headingRad) + dy * Math.cos(headingRad));
                double mag = Math.hypot(forward, strafe);
                if (mag > 0.01) {
                    forward = (forward / mag) * FINAL_DRIVE_POWER;
                    strafe  = (strafe / mag) * 0.35;
                }
                drive(forward, strafe, 0);
            }
        } else if (turning) {
            if (Math.abs(headingErrorDeg) < HEADING_TOLERANCE) {
                turning = false;
                autoShoot = true;
                shootStartMs = System.currentTimeMillis();

                // Y button: base RPM from distance formula
                if (yButtonActive) {
                    double distInches = Math.hypot(current.x() - HIVE_X, current.y() - HIVE_Y);
                    double distFeet = distInches / 12.0;
                    activeRpm = calculateRpmFromDistance(distFeet);
                }

                // Apply voltage compensation at the moment shooting starts
                applyVoltageCompensation(liveVoltage);

                drive(0, 0, 0);
            } else {
                double turn = Math.signum(headingErrorDeg) * TURN_POWER;
                drive(0, 0, turn);
            }
        } else if (!autoShoot && !manualShoot) {
            double rawForward = deadband(gamepad1.left_stick_y);
            double rawStrafe  = deadband(gamepad1.left_stick_x);
            double turn       = -deadband(gamepad1.right_stick_x);
            double forward = -rawForward * MAX_DRIVE_SPEED;
            double strafe  = -rawStrafe  * MAX_STRAFE_SPEED;
            drive(forward, strafe, turn);
        }

        if ((usingPath || finalDrive || turning) && !autoShoot && !manualShoot) {
            double holdTps = HOLD_REVERSE_RPM * TICKS_PER_REV / 60.0;
            launcher.setVelocity(holdTps);
            if (windmillCR != null) windmillCR.setPower(0.15);
            intake.setPower(0);
        }

        if (autoShoot) {
            long elapsed = System.currentTimeMillis() - shootStartMs;
            if (elapsed >= SHOOT_DURATION_MS) {
                autoShoot = false;
                yButtonActive = false;
                launcher.setVelocity(0);
                if (windmillCR != null) windmillCR.setPower(0);
                intake.setPower(0);
            } else {
                double tps = compensatedRpm * TICKS_PER_REV / 60.0;
                launcher.setVelocity(tps);
                if (elapsed >= WINDMILL_DELAY_MS && windmillCR != null) {
                    windmillCR.setPower(-0.4);
                }
                intake.setPower(SHOOT_INTAKE_POWER);
            }
        }

        if (gamepad1.right_trigger > 0.3 && !autoShoot && !usingPath && !finalDrive && !turning) {
            if (!manualShoot) {
                manualShoot = true;
                manualShootStartMs = System.currentTimeMillis();
                activeRpm = 2700;   // base for manual
                applyVoltageCompensation(liveVoltage);
            }
            long elapsed = System.currentTimeMillis() - manualShootStartMs;
            double tps = compensatedRpm * TICKS_PER_REV / 60.0;
            launcher.setVelocity(tps);
            if (elapsed >= WINDMILL_DELAY_MS && windmillCR != null) {
                windmillCR.setPower(-0.3);
            }
            intake.setPower(SHOOT_INTAKE_POWER);
        } else if (manualShoot) {
            manualShoot = false;
            launcher.setVelocity(0);
            if (windmillCR != null) windmillCR.setPower(0);
            intake.setPower(0);
        }

        if (!autoShoot && !manualShoot && !usingPath && !finalDrive && !turning) {
            if (gamepad1.dpad_down) {
                intake.setPower(-1.0);
                if (windmillCR != null) windmillCR.setPower(0.30);
            } else if (gamepad1.left_trigger > 0.3) {
                intake.setPower(LEFT_TRIGGER_INTAKE_POWER);
                if (windmillCR != null) windmillCR.setPower(0);
            } else {
                intake.setPower(0);
                if (windmillCR != null) windmillCR.setPower(0);
            }
        }

        if (gamepad1.left_bumper) {
            leftIntake.setPosition(ARM_DOWN);
        } else {
            leftIntake.setPosition(ARM_UP);
        }

        // Distances + voltage telemetry
        boolean inZone = isInSafeZone(current.x(), current.y());
        double currentToHiveDist = Math.hypot(current.x() - HIVE_X, current.y() - HIVE_Y);
        double currentToFieldCenter = Math.hypot(current.x() - FIELD_CENTER_X, current.y() - FIELD_CENTER_Y);
        double hiveToTargetDist = Math.hypot(activeTarget[0] - HIVE_X, activeTarget[1] - HIVE_Y);

        telemetry.addLine("=== DISTANCES ===");
        telemetry.addData("Current to Field Center", "%.2f in", currentToFieldCenter);
        telemetry.addData("Current to Hive", "%.2f in", currentToHiveDist);
        telemetry.addData("Hive to Target", "%.2f in", hiveToTargetDist);
        telemetry.addData("In safe zone", inZone ? "YES" : "NO");
        telemetry.addLine("--------------------------");

        telemetry.addLine("=== VOLTAGE COMPENSATION ===");
        telemetry.addData("Live Voltage", "%.2f V", liveVoltage);
        telemetry.addData("Nominal Voltage", "%.1f V", NOMINAL_VOLTAGE);
        telemetry.addData("Scaling Factor", "%.2f", SCALING_FACTOR);
        telemetry.addData("Base RPM", "%.0f", activeRpm);
        telemetry.addData("Compensated RPM", "%.0f", compensatedRpm);
        if (autoShoot || manualShoot) {
            telemetry.addData("Voltage at shoot start", "%.2f V", voltageAtShoot);
            telemetry.addData("Base RPM at shoot", "%.0f", baseRpmAtShoot);
        }
        telemetry.addLine("--------------------------");

        boolean showDetail = usingPath || finalDrive || turning || autoShoot || manualShoot;
        if (showDetail) {
            double liveRpm = launcher.getVelocity() * 60.0 / TICKS_PER_REV;

            telemetry.addLine("--- EXPECTED ---");
            telemetry.addData("Target X", "%.2f", activeTarget[0]);
            telemetry.addData("Target Y", "%.2f", activeTarget[1]);
            telemetry.addData("Target Heading", "%.1f", activeHeadingDeg);
            telemetry.addData("Target RPM (compensated)", "%.0f", compensatedRpm);

            telemetry.addLine("--- ACTUAL ---");
            telemetry.addData("Actual X", "%.2f", current.x());
            telemetry.addData("Actual Y", "%.2f", current.y());
            telemetry.addData("Actual Heading", "%.1f", currentHeadingDeg);
            telemetry.addData("Actual RPM", "%.0f", liveRpm);
        } else {
            telemetry.addData("X", "%.2f", current.x());
            telemetry.addData("Y", "%.2f", current.y());
            telemetry.addData("Heading", "%.1f", currentHeadingDeg);
        }

        telemetry.addData("Phase", usingPath ? "PATH" : (finalDrive ? "FINAL" : (turning ? "TURN" : (autoShoot ? "AUTO SHOOT" : (manualShoot ? "MANUAL SHOOT" : "idle")))));
        telemetry.addData("Live RPM", "%.0f", launcher.getVelocity() * 60.0 / TICKS_PER_REV);
        telemetry.addData("Y RPM mode", yButtonActive ? "ON" : "off");
        telemetry.update();
    }

    // Apply voltage compensation: compensated = base * (1 + (nominal/live - 1) * scaling)
    private void applyVoltageCompensation(double liveVoltage) {
        voltageAtShoot = liveVoltage;
        baseRpmAtShoot = activeRpm;

        double ratio = NOMINAL_VOLTAGE / Math.max(liveVoltage, 0.1);
        double multiplier = 1.0 + (ratio - 1.0) * SCALING_FACTOR;
        compensatedRpm = activeRpm * multiplier;

        // Clamp
        if (compensatedRpm < 1800) compensatedRpm = 1800;
        if (compensatedRpm > MAX_COMPENSATED_RPM) compensatedRpm = MAX_COMPENSATED_RPM;
    }

    // RPM = 43x² - 172x + 2529  (x in feet)
    private double calculateRpmFromDistance(double xFeet) {
        double rpm = 43.0 * xFeet * xFeet - 172.0 * xFeet + 2529.0;
        if (rpm < 2000) rpm = 2000;
        if (rpm > 3500) rpm = 3500;
        return rpm;
    }

    private void goToSafeZoneFromCurrent() {
        Pose current = follower.pose();
        double currentDist = Math.hypot(current.x() - HIVE_X, current.y() - HIVE_Y);

        double[] target;
        if (currentDist >= MIN_DISTANCE && currentDist <= MAX_DISTANCE) {
            target = new double[]{current.x(), current.y()};
        } else {
            target = nearestPointInSafeZone(current.x(), current.y());
        }

        activeTarget = target;

        double rawHeading = headingToward(target[0], target[1], HIVE_X, HIVE_Y);
        activeHeadingDeg = (rawHeading + 180) % 360;

        startPathFromCurrent(activeTarget, activeHeadingDeg);
    }

    private boolean isInSafeZone(double robotX, double robotY) {
        double dx = robotX - HIVE_X;
        double dy = robotY - HIVE_Y;
        double dist = Math.hypot(dx, dy);
        double angle = Math.toDegrees(Math.atan2(dy, dx));
        if (angle < 0) angle += 360;

        return dist >= MIN_DISTANCE && dist <= MAX_DISTANCE
                && angle >= MIN_ANGLE && angle <= MAX_ANGLE;
    }

    private double[] nearestPointInSafeZone(double robotX, double robotY) {
        double dx = robotX - HIVE_X;
        double dy = robotY - HIVE_Y;
        double dist = Math.hypot(dx, dy);
        double angle = Math.toDegrees(Math.atan2(dy, dx));
        if (angle < 0) angle += 360;

        if (dist < 0.1) dist = 0.1;

        double clampedDist = Math.max(MIN_DISTANCE, Math.min(MAX_DISTANCE, dist));
        double clampedAngle = Math.max(MIN_ANGLE, Math.min(MAX_ANGLE, angle));

        double rad = Math.toRadians(clampedAngle);
        double newX = HIVE_X + clampedDist * Math.cos(rad);
        double newY = HIVE_Y + clampedDist * Math.sin(rad);

        return new double[]{newX, newY};
    }

    private void goToNearestSpotFixedHeading() {
        Pose current = follower.pose();
        int nearest = findNearestSpot(current.x(), current.y());
        activeTarget = ALL_SPOTS[nearest];
        activeHeadingDeg = ALL_HEADINGS[nearest];
        activeRpm = ALL_RPMS[nearest];
        startPathFromCurrent(activeTarget, activeHeadingDeg);
    }

    private void goToNearestSpotAtan2() {
        Pose current = follower.pose();
        int nearest = findNearestSpot(current.x(), current.y());
        activeTarget = ALL_SPOTS[nearest];
        activeRpm = ALL_RPMS[nearest];

        double rawHeading = headingToward(activeTarget[0], activeTarget[1], HIVE_X, HIVE_Y);
        activeHeadingDeg = (rawHeading + 180) % 360;

        startPathFromCurrent(activeTarget, activeHeadingDeg);
    }

    private int findNearestSpot(double x, double y) {
        int best = 0;
        double bestDist = Double.MAX_VALUE;
        for (int i = 0; i < ALL_SPOTS.length; i++) {
            double d = Math.hypot(ALL_SPOTS[i][0] - x, ALL_SPOTS[i][1] - y);
            if (d < bestDist) {
                bestDist = d;
                best = i;
            }
        }
        return best;
    }

    private void startPathFromCurrent(double[] target, double headingDeg) {
        Pose current = follower.pose();
        double dist = Math.hypot(target[0] - current.x(), target[1] - current.y());

        if (dist < 0.5) {
            usingPath = false;
            finalDrive = false;
            turning = true;
            autoShoot = false;
            manualShoot = false;
            activeTarget = target;
            activeHeadingDeg = headingDeg;
            drive(0, 0, 0);
            return;
        }

        Pose end = new Pose(target[0], target[1], Math.toRadians(headingDeg));
        Path path = line(current, end).linear(current, end);

        usingPath = true;
        finalDrive = false;
        turning = false;
        autoShoot = false;
        manualShoot = false;
        launcher.setVelocity(0);
        if (windmillCR != null) windmillCR.setPower(0);
        intake.setPower(0);
        follower.follow(path);
    }

    private double headingToward(double fromX, double fromY, double toX, double toY) {
        double dx = toX - fromX;
        double dy = toY - fromY;
        double radians = Math.atan2(dy, dx);
        double degrees = Math.toDegrees(radians);
        if (degrees < 0) degrees += 360;
        return degrees;
    }

    private void drive(double forward, double strafe, double turn) {
        follower.manual(forward, strafe, turn);
    }

    private double deadband(double v) {
        return Math.abs(v) < 0.08 ? 0 : v;
    }

    private double wrapDeg(double d) {
        while (d > 180) d -= 360;
        while (d < -180) d += 360;
        return d;
    }

    @Override
    public void stop() {
        follower.stop();
        intake.setPower(0);
        launcher.setVelocity(0);
        if (windmillCR != null) windmillCR.setPower(0);
    }
}