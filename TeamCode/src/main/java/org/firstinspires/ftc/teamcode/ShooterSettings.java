/* package org.firstinspires.ftc.teamcode;

public class ShooterSettings {
    private static final LUTPoint[] nectarLUT = {
            // Example Distances
            new LUTPoint(36.0, -1000.0, 0.90), // 3 Feet
            new LUTPoint(60.0, -1200.0, 0.92), // 5 Feet
            new LUTPoint(84.0, -1400.0, 0.95), // 7 Feet
            new LUTPoint(108.0, -1600.0, 0.98), // 9 Feet
            new LUTPoint(132.0, -1800.0, 1.0), // 11 Feet
    };
    private static final LUTPoint[] pollenLUT = {
            // Example Distances
            new LUTPoint(36.0, -800.0, 0.85), // 3 Feet
            new LUTPoint(60.0, -1000.0, 0.88), // 5 Feet
            new LUTPoint(84.0, -1200.0, 0.91), // 7 Feet
            new LUTPoint(108.0, -1400.0, 0.94), // 9 Feet
            new LUTPoint(132.0, -1600.0, 0.97), // 11 Feet
    };
    public double rpm;
    public double hoodAngle;

    public ShooterSettings(double rpm, double hoodAngle) {
        this.rpm = rpm;
        this.hoodAngle = hoodAngle;
    }

    public static ShooterSettings getNectarSettings(double distance) {
        return interpolateLUT(distance, nectarLUT);
    }

    public static ShooterSettings getPollenSettings(double distance) {
        return interpolateLUT(distance, pollenLUT);
    }

    private static ShooterSettings interpolateLUT(double distance, LUTPoint[] lut) {
        if (distance <= lut[0].distance) {
            return new ShooterSettings(lut[0].rpm, lut[0].hoodAngle);
        }

        if (distance >= lut[lut.length - 1].distance) {
            return new ShooterSettings(lut[lut.length - 1].rpm, lut[lut.length - 1].hoodAngle);
        }

        for (int i = 0; i < lut.length - 1; i++) {
            if (distance >= lut[i].distance && distance <= lut[i + 1].distance) {
                LUTPoint p1 = lut[i];
                LUTPoint p2 = lut[i + 1];

                double t = (distance - p1.distance) / (p2.distance - p1.distance);
                double interpolatedRPM = p1.rpm + t * (p2.rpm - p1.rpm);
                double interpolatedAngle = p1.hoodAngle + t * (p2.hoodAngle - p1.hoodAngle);

                return new ShooterSettings(interpolatedRPM, interpolatedAngle);
            }
        }
        return new ShooterSettings(lut[0].rpm, lut[0].hoodAngle);
    }
}
*/
