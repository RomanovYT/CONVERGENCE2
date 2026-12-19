package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.autonomous.AutoRoutes;
import org.firstinspires.ftc.teamcode.util.IncrementNumber;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;

import java.util.List;

public class TurretSub {
    private Limelight3A limelight;
    private Servo turret;

    private double turretPosition = 0.79;
    private static final double TURRET_MIN = 0.1;
    private static final double TURRET_MAX = 0.9;
    private static final double TURRET_KP = 0.003;

    // Deadband and Latching variables
    private static final double DEADBAND = 0.5; // degrees
    private int lockedTagId = -1; // -1 means no tag currently locked
    private int currentPipeline = 1;

    public static int getPipelineForAlliance(AutoRoutes.Alliance alliance) {
        return (alliance == AutoRoutes.Alliance.RED) ? 2 : 1;
    }

    public void init (HardwareMap hardwareMap) {
        init(hardwareMap, getPipelineForAlliance(OpModeStorage.alliance));
    }

    public void init (HardwareMap hardwareMap, int pipeline) {
        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            currentPipeline = pipeline;
            limelight.pipelineSwitch(pipeline);
            limelight.start();
        } catch (Exception e) {
            limelight = null;
        }

        try {
            turret = hardwareMap.get(Servo.class, "turretServo");
            turretPosition = 0.79;
        } catch (Exception e) {
            turret = null;
        }
    }

    public void initLimelight(HardwareMap hardwareMap) {
        initLimelight(hardwareMap, getPipelineForAlliance(OpModeStorage.alliance));
    }

    public void initLimelight(HardwareMap hardwareMap, int pipeline) {
        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            currentPipeline = pipeline;
            limelight.pipelineSwitch(pipeline);
            limelight.start();
        } catch (Exception e) {
            limelight = null;
        }
    }

    public void setPipeline(int pipeline) {
        currentPipeline = pipeline;
        if (limelight != null) {
            limelight.pipelineSwitch(pipeline);
        }
    }

    public int getPipeline() {
        return currentPipeline;
    }

    public void update(boolean manualOverride, double manualInput) {
        if (manualOverride) {
            lockedTagId = -1; // Reset lock when using manual override
            if (Math.abs(manualInput) > 0.1) {
                turretPosition += manualInput * 0.01;
            }
        } else {
            if (limelight != null) {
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
            } else {
                lockedTagId = -1;
            }
        }

        // Clamp position within safe bounds
        turretPosition = Math.max(TURRET_MIN, Math.min(TURRET_MAX, turretPosition));

        // ALWAYS command the servo position every loop cycle
        if (turret != null) {
            turret.setPosition(turretPosition);
        }
    }

    public boolean hasTarget() {
        return lockedTagId != -1;
    }

    public double getTargetTx() {
        if (limelight == null) return 0.0;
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

    public void setPosition(double position) {
        turretPosition = Math.max(TURRET_MIN, Math.min(TURRET_MAX, position));
        if (turret != null) {
            turret.setPosition(turretPosition);
        }
    }

    public double getDistance() {
        if (limelight == null) return -1.0;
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
        if (limelight == null) return -1.0;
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