package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "FindHeading_A_Button", group = "Test")
public class FindHeading_A_Button extends OpMode {

    private Follower follower;

    // ===== Spot under the hive edge =====
    private final double HIVE_EDGE_X = -33.87;
    private final double HIVE_EDGE_Y = 17.85;
    // =====================================

    private double calculatedHeading = 0;
    private boolean hasCalculated = false;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
    }

    @Override
    public void loop() {
        follower.update();

        // Press A to calculate the heading
        if (gamepad1.a) {
            Pose current = follower.pose();
            calculatedHeading = headingToward(current.x(), current.y(), HIVE_EDGE_X, HIVE_EDGE_Y);
            hasCalculated = true;
        }

        Pose current = follower.pose();

        telemetry.addLine("=== Find Heading with A Button ===");
        telemetry.addData("Robot X", "%.2f", current.x());
        telemetry.addData("Robot Y", "%.2f", current.y());
        telemetry.addData("Current heading", "%.1f°", Math.toDegrees(current.heading()));
        telemetry.addLine("----------------------------------");
        if (hasCalculated) {
            telemetry.addData("Needed heading (atan2)", "%.1f°", calculatedHeading);
        } else {
            telemetry.addLine("Press A to calculate heading");
        }
        telemetry.addData("Hive edge X", HIVE_EDGE_X);
        telemetry.addData("Hive edge Y", HIVE_EDGE_Y);
        telemetry.update();
    }

    // atan2 is used here
    public static double headingToward(double currentX, double currentY,
                                       double targetX, double targetY) {
        double dx = targetX - currentX;
        double dy = targetY - currentY;
        double radians = Math.atan2(dy, dx);
        double degrees = Math.toDegrees(radians);
        if (degrees < 0) degrees += 360;
        return degrees;
    }
}