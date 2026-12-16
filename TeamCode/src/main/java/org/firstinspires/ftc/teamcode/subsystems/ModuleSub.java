package org.firstinspires.ftc.teamcode.subsystems;

import android.graphics.Color;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.commands.standard.LynxSetModuleLEDPatternCommand;
import com.qualcomm.robotcore.hardware.Blinker;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collection;
import java.util.List;
import java.util.concurrent.TimeUnit;

public class ModuleSub {
    private List<LynxModule> allHubs;
    private boolean initialized = false;
    private int currentColor;
    private boolean isFlashing;

    public void init(HardwareMap hardwareMap) {
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            hub.setConstant(Color.MAGENTA);
            currentColor = Color.MAGENTA;
        }
        initialized = true;
    }
    // EVERY LOOP IN THE CODE NEEDS TO CLEAR THE CACHE
    // IF THE CACHE ISN'T CLEARED, THE CODE WILL ACCESS THE OLD SENSOR VALUES
    public void clearCache() {
        if (!initialized) {
            return;
        }
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
    }
    public void setLedColor(int color) {
        for (LynxModule hub : allHubs) {
            hub.setConstant(color);
            currentColor = color;
            setFlash(isFlashing);
        }
    }
    public void setFlash(boolean flash) {
        isFlashing = flash;
        if (flash) {
            if (currentColor == Color.RED) {
                Collection<Blinker.Step> pattern = new ArrayList<>();
                pattern.add(new LynxModule.Step(currentColor, 500, TimeUnit.MILLISECONDS));
                pattern.add(new LynxModule.Step(Color.MAGENTA, 500, TimeUnit.MILLISECONDS));
                for (LynxModule hub : allHubs) {
                    hub.setPattern(pattern);
                }
                return;
            }
            Collection<Blinker.Step> pattern = new ArrayList<>();
            pattern.add(new LynxModule.Step(currentColor, 500, TimeUnit.MILLISECONDS));
            pattern.add(new LynxModule.Step(Color.BLACK, 500, TimeUnit.MILLISECONDS));
            for (LynxModule hub : allHubs) {
                hub.setPattern(pattern);
            }
        }
        else {
            for (LynxModule hub : allHubs) {
                hub.setConstant(currentColor);
            }
        }

    }
}
