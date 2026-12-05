package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.util.IncrementNumber;

import java.util.List;

public class TurretSub {
    private Limelight3A limelight;
    private Servo turret;

    private double turretPosition = 0.5;
    private static final double TURRET_MIN = 0.1;
    private static final double TURRET_MAX = 0.9;
    private static final double TURRET_KP = 0.003;

    // Deadband and Latching variables
    private static final double DEADBAND = 0.5; // degrees
    private int lockedTagId = -1; // -1 means no tag currently locked


    public void init (HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(1);
        limelight.start();

        turret = hardwareMap.get(Servo.class, "turretServo");
        turretPosition = 1.0;
        turret.setPosition(turretPosition);
        lockedTagId = -1;
    }

    public void initLimelight(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(1);
        limelight.start();
        lockedTagId = -1;
    }

    public void update(boolean manualOverride, double manualInput) {
        if (manualOverride) {
            lockedTagId = -1; // Reset lock when using manual override
            if (Math.abs(manualInput) > 0.1) {
                turretPosition += manualInput * 0.01;
            }
        } else {
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                List<FiducialResult> fiducials = result.getFiducialResults();
                if (!fiducials.isEmpty()) {
                    FiducialResult targetFiducial = null;

                    // 1. Check if our currently locked tag is still visible in the frame
                    if (lockedTagId != -1) {
                        for (FiducialResult f : fiducials) {
                            if (f.getFiducialId() == lockedTagId) {
                                targetFiducial = f;
                                break;
                            }
                        }
                    }

                    // 2. If the locked tag is gone (or we didn't have one), latch onto the first available tag
                    if (targetFiducial == null) {
                        targetFiducial = fiducials.get(0);
                        lockedTagId = targetFiducial.getFiducialId();
                    }

                    // 3. Apply tracking logic with deadband on the latched tag's horizontal offset
                    double tx = targetFiducial.getTargetXDegrees();
                    if (Math.abs(tx) > DEADBAND) {
                        turretPosition -= tx * TURRET_KP;
                    }
                } else {
                    // No tags visible at all, release the lock
                    lockedTagId = -1;
                }
            } else {
                // Invalid result, release the lock
                lockedTagId = -1;
            }
        }

        // Clamp position within safe bounds
        turretPosition = Math.max(TURRET_MIN, Math.min(TURRET_MAX, turretPosition));

        // ALWAYS command the servo position every loop cycle
        turret.setPosition(turretPosition);
    }

    public boolean hasTarget() {
        return lockedTagId != -1;
    }

    public double getTargetTx() {
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid() && lockedTagId != -1) {
            for (FiducialResult f : result.getFiducialResults()) {
                if (f.getFiducialId() == lockedTagId) {
                    return f.getTargetXDegrees();
                }
            }
        }
        return 0.0;
    }

    public double getCurrentPosition() {
        return turretPosition;
    }

    public double getDistance() {
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid() && lockedTagId != -1) {
            for (FiducialResult f : result.getFiducialResults()) {
                if (f.getFiducialId() == lockedTagId) {
                    Pose3D camPose = f.getCameraPoseTargetSpace();
                    double x = camPose.getPosition().x;
                    double z = camPose.getPosition().z;
                    return Math.hypot(x, z) * 39.3701;
                }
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