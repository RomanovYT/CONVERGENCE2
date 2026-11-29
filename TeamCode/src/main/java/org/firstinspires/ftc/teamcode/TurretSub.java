package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import java.util.List;

public class TurretSub {
    private Limelight3A limelight;
    private Servo turret;

    private double turretPosition = 0.5;
    private static final double TURRET_MIN = 0.1;
    private static final double TURRET_MAX = 0.9;
    private static final double TURRET_KP = 0.003;

    public void init (HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.start();

        turret = hardwareMap.get(Servo.class, "turretServo");
        turretPosition = 0.5;
        turret.setPosition(turretPosition);
    }

    public void update(boolean manualOverride, double manualInput) {
        if (manualOverride) {
            if (Math.abs(manualInput) > 0.1) {
                turretPosition += manualInput * 0.01;
                turretPosition = Math.max(TURRET_MIN, Math.min(TURRET_MAX, turretPosition));
                turret.setPosition(turretPosition);
            }
        } else {
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                double tx = result.getTx();
                turretPosition -= tx * TURRET_KP;
                turretPosition = Math.max(TURRET_MIN, Math.min(TURRET_MAX, turretPosition));
                turret.setPosition(turretPosition);
            }
        }
    }

    public boolean hasTarget() {
        LLResult result = limelight.getLatestResult();
        return result != null && result.isValid();
    }

    public double getTargetTx() {
        LLResult result = limelight.getLatestResult();
        return (result != null && result.isValid()) ? result.getTx() : 0.0;
    }

    public double getCurrentPosition() {
        return turretPosition;
    }

    public double getDistance() {
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            List<FiducialResult> fiducials = result.getFiducialResults();
            if (!fiducials.isEmpty()) {
                Pose3D camPose = fiducials.get(0).getCameraPoseTargetSpace();
                double x = camPose.getPosition().x;
                double z = camPose.getPosition().z;
                return Math.hypot(x, z) * 39.3701;
            }
        }
        return -1.0;
    }

    /** Straight-line (horizontal) range in inches from the camera to one specific AprilTag, or -1 if it isn't in view. */
    public double getRangeToTag(int tagId) {
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            for (FiducialResult fiducial : result.getFiducialResults()) {
                if (fiducial.getFiducialId() == tagId) {
                    Pose3D camPose = fiducial.getCameraPoseTargetSpace();
                    return Math.hypot(camPose.getPosition().x, camPose.getPosition().z) * 39.3701;
                }
            }
        }
        return -1.0;
    }
}
