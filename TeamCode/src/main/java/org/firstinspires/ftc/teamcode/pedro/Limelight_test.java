package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import java.util.List;

@Autonomous(name = "Limelight Tag Check 30s", group = "Test")
public class Limelight_test extends LinearOpMode {

    private Limelight3A limelight;

    @Override
    public void runOpMode() {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);   // change if your pipeline is different
        limelight.start();

        telemetry.addLine("Limelight Tag Check ready");
        telemetry.addLine("Will run for 30 seconds after start");
        telemetry.update();

        waitForStart();

        long startTime = System.currentTimeMillis();
        long duration = 30000;   // 30 seconds

        while (opModeIsActive() && System.currentTimeMillis() - startTime < duration) {
            LLResult result = limelight.getLatestResult();
            long elapsed = System.currentTimeMillis() - startTime;
            long remaining = duration - elapsed;

            telemetry.addData("Time remaining", "%.1f s", remaining / 1000.0);

            if (result != null && result.isValid()) {
                List<FiducialResult> tags = result.getFiducialResults();

                if (tags != null && !tags.isEmpty()) {
                    telemetry.addData("Tags visible", tags.size());
                    telemetry.addLine("-----");

                    for (FiducialResult tag : tags) {
                        telemetry.addData("Tag ID", tag.getFiducialId());
                        telemetry.addData("  tx", "%.1f", tag.getTargetXDegrees());
                        telemetry.addData("  ty", "%.1f", tag.getTargetYDegrees());
                        telemetry.addData("  ta", "%.2f", tag.getTargetArea());
                        telemetry.addLine("-----");
                    }
                } else {
                    telemetry.addData("Tags visible", 0);
                    telemetry.addLine("No tags detected");
                }
            } else {
                telemetry.addLine("Limelight result invalid or null");
            }

            telemetry.update();
            sleep(50);   // small delay so it doesn't spam too hard
        }

        limelight.stop();

        telemetry.clearAll();
        telemetry.addLine("30-second tag check finished");
        telemetry.update();
        sleep(2000);
    }
}