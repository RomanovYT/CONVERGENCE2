package org.firstinspires.ftc.teamcode.subsystems;

import android.graphics.Color;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.SwitchableLight;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.LinkedList;
import java.util.Queue;

public class ElementQueueSub {
    public enum ElementType {
        NECTAR,
        POLLEN
    }

    private NormalizedColorSensor colorSensor;
    private DigitalChannel beamBreak;

    private final Queue<ElementType> elementQueue = new LinkedList<>();

    private boolean wasElementAtIntake = false;
    private boolean wasBeamBroken = false;
    private int beamPassCount = 0;

    private static final double INTAKE_DETECT_DISTANCE_CM = 6.0;
    private static final float YELLOW_HUE_MIN = 35.0f;
    private static final float YELLOW_HUE_MAX = 85.0f;

    public void init(HardwareMap hardwareMap) {
        colorSensor = hardwareMap.get(NormalizedColorSensor.class, "intkaeColor");
        if (colorSensor instanceof SwitchableLight) {
            ((SwitchableLight) colorSensor).enableLight(true);
        }
        beamBreak = hardwareMap.get(DigitalChannel.class, "chamberBeam");
        beamBreak.setMode(DigitalChannel.Mode.INPUT);
    }

    public void update() {
        boolean isElementAtIntake = checkElementPresent();
        ElementType detectedType = classifyElementColor();

        if (isElementAtIntake && !wasElementAtIntake && detectedType != null) {
            elementQueue.add(detectedType);
        }

        wasElementAtIntake = isElementAtIntake && (detectedType != null || wasElementAtIntake);
        if (!isElementAtIntake) {
            wasElementAtIntake = false;
        }

        boolean isBeamBroken = beamBreak.getState();

        if (wasBeamBroken && !isBeamBroken) {
            beamPassCount++;
            if (!elementQueue.isEmpty()) {
                elementQueue.poll();
            }
        }
        wasBeamBroken = isBeamBroken;
    }

    private boolean checkElementPresent() {
        if (colorSensor instanceof DistanceSensor) {
            double distCm = ((DistanceSensor) colorSensor).getDistance(DistanceUnit.CM);
            return distCm < INTAKE_DETECT_DISTANCE_CM;
        }
        return colorSensor.getNormalizedColors().alpha > 0.05f;
    }

    private ElementType classifyElementColor() {
        NormalizedRGBA colors = colorSensor.getNormalizedColors();
        float[] hsv = new float[3];
        Color.colorToHSV(colors.toColor(), hsv);

        float hue = hsv[0];
        float saturation = hsv[1];

        if (saturation < 0.035f) {
            return null;
        }

        if (hue >= YELLOW_HUE_MIN && hue <= YELLOW_HUE_MAX) {
            return  ElementType.POLLEN;
        }

        if (hue <= 25.0f || hue >= 330.0f || (hue >= 180.0f && hue <= 270.0f)) {
            return ElementType.NECTAR;
        }
        return null;
    }

    public ElementType getNextElement() {
        return elementQueue.isEmpty() ? ElementType.NECTAR : elementQueue.peek();
    }

    public boolean isPollenNext() {
        return getNextElement() == ElementType.POLLEN;
    }

    /** Total beam events (an element leaving the chamber) since init. Counts even when the queue is empty, e.g. preloads. */
    public int getBeamPassCount() {
        return beamPassCount;
    }

    public int getQueueSize() {
        return elementQueue.size();
    }

    public void clearQueue() {
        elementQueue.clear();
    }

    public String getDebugString() {
        NormalizedRGBA colors = colorSensor.getNormalizedColors();
        float[] hsv = new float[3];
        Color.colorToHSV(colors.toColor(), hsv);
        double distCm = (colorSensor instanceof DistanceSensor)
                ? ((DistanceSensor) colorSensor).getDistance(DistanceUnit.CM) : -1.0;
        return String.format("Hue: %.1f | Dist: %.1fcm | BeamBroken: %b | Queue(%d): %s",
                hsv[0], distCm, beamBreak.getState(), elementQueue.size(), elementQueue.toString());
    }
}
