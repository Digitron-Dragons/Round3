package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

@TeleOp(name = "BioBuzz Voltage RPM Test", group = "StarterBot")
public class BioBuzzVoltagerpmtest extends OpMode {

    private DcMotorEx launcher;
    private DcMotor intake;
    private CRServo windmillCR;

    private VoltageSensor battery;

    // ---- Tunables ----
    public final double TARGET_RPM = 2750;
    public final double TICKS_PER_REV = 28;
    public final double TARGET_TPS = TARGET_RPM * TICKS_PER_REV / 60.0;

    public final double INTAKE_POWER = 1.0;
    public final double WINDMILL_POWER = -0.30;

    private boolean shooterOn = false;

    @Override
    public void init() {
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        intake = hardwareMap.get(DcMotor.class, "intake");
        windmillCR = hardwareMap.get(CRServo.class, "windmillservo"); // change name if different

        battery = hardwareMap.voltageSensor.iterator().next(); // Control Hub voltage

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("Ready");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Right Bumper = shooter + windmill + intake
        if (gamepad1.right_bumper) {
            shooterOn = true;
        }

        // Optional: Left Bumper turns everything off
        if (gamepad1.left_bumper) {
            shooterOn = false;
        }

        // Apply powers
        if (shooterOn) {
            launcher.setVelocity(TARGET_TPS);
            intake.setPower(INTAKE_POWER);
            if (windmillCR != null) windmillCR.setPower(WINDMILL_POWER);
        } else {
            launcher.setVelocity(0);
            intake.setPower(0);
            if (windmillCR != null) windmillCR.setPower(0);
        }

        // ---- Telemetry ----
        double voltage = battery.getVoltage();
        double liveRpm = launcher.getVelocity() * 60.0 / TICKS_PER_REV;

        telemetry.addData("Battery Voltage", "%.2f V", voltage);
        telemetry.addData("Target RPM", "%.0f", TARGET_RPM);
        telemetry.addData("Live RPM", "%.0f", liveRpm);
        telemetry.addData("Shooter", shooterOn ? "ON" : "OFF");
        telemetry.addData("Intake", intake.getPower() > 0 ? "ON" : "off");
        telemetry.addData("Windmill", (windmillCR != null && windmillCR.getPower() != 0) ? "ON" : "off");
        telemetry.update();
    }

    @Override
    public void stop() {
        launcher.setVelocity(0);
        intake.setPower(0);
        if (windmillCR != null) windmillCR.setPower(0);
    }
}