package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

public class Limelight {
    private final Limelight3A limelight;

    public Limelight(HardwareMap hwMap) {
        limelight = hwMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);

        limelight.start();
    }

    public void switchRed() {
        limelight.pipelineSwitch(1);
    }

    public void switchBlue() {
        limelight.pipelineSwitch(0);
    }

    public boolean hasTarget() {
        LLResult result = limelight.getLatestResult();
        return (result != null && result.isValid());
    }

    public double getTx() {
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            return result.getTx();
        }
        return 0;
    }

    public void limetelemetry(Telemetry telemetry) {
        LLResult llResult = limelight.getLatestResult();

        if (llResult != null && llResult.isValid()) {
            telemetry.addData("Limelight Target", "LOCKED");
            telemetry.addData("TX", llResult.getTx());
            telemetry.addData("TY", llResult.getTy());
        } else {
            telemetry.addData("Limelight Target", "LOST");
        }
    }
}