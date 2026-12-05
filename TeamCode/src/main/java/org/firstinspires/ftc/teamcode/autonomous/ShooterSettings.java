package org.firstinspires.ftc.teamcode.autonomous;

public class ShooterSettings {
    private static final LUTPoint[] nectarLUT = {
            // Example Distances
            new LUTPoint(36.0, -1000.0), // 3 Feet
            new LUTPoint(60.0, -1200.0), // 5 Feet
            new LUTPoint(84.0, -1400.0), // 7 Feet
            new LUTPoint(108.0, -1600.0), // 9 Feet
            new LUTPoint(132.0, -1800.0), // 11 Feet
    };
    private static final LUTPoint[] pollenLUT = {
            // Example Distances
            new LUTPoint(36.0, -800.0), // 3 Feet
            new LUTPoint(60.0, -1000.0), // 5 Feet
            new LUTPoint(84.0, -1200.0), // 7 Feet
            new LUTPoint(108.0, -1400.0), // 9 Feet
            new LUTPoint(132.0, -1600.0), // 11 Feet
    };
    public double rpm;

    public ShooterSettings(double rpm) {
        this.rpm = rpm;
    }

    public static ShooterSettings getNectarSettings(double distance) {
        return interpolateLUT(distance, nectarLUT);
    }

    public static ShooterSettings getPollenSettings(double distance) {
        return interpolateLUT(distance, pollenLUT);
    }

    private static ShooterSettings interpolateLUT(double distance, LUTPoint[] lut) {
        if (distance <= lut[0].distance) {
            return new ShooterSettings(lut[0].rpm);
        }

        if (distance >= lut[lut.length - 1].distance) {
            return new ShooterSettings(lut[lut.length - 1].rpm);
        }

        for (int i = 0; i < lut.length - 1; i++) {
            if (distance >= lut[i].distance && distance <= lut[i + 1].distance) {
                LUTPoint p1 = lut[i];
                LUTPoint p2 = lut[i + 1];

                double t = (distance - p1.distance) / (p2.distance - p1.distance);
                double interpolatedRPM = p1.rpm + t * (p2.rpm - p1.rpm);

                return new ShooterSettings(interpolatedRPM);
            }
        }
        return new ShooterSettings(lut[0].rpm);
    }
}
