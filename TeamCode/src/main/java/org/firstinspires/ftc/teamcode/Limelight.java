/* package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.HardwareMap;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

public class Limelight {
    private Limelight3A limelight;
}

public Limelight(HardwareMap hwMap) {
    limelight = hwMap.get(Limelight3A.class, "limelight");
    limelight.pipelineSwitch(0);

    limelight.start();
}

public void switchRed() {
    limelight.pipelineSwitch(1);
}

public void switchBlue() {
    limelight.pipelineSwitch();
}

public boolean hasTarget() {
    LLResult result = limelight.getLatestResult();
    return (result != null && result.isValid());
}

public doubel getTx() {
    LLResult result = limelight.getLatestResult();

} */