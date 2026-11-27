package org.firstinspires.ftc.teamcode.AI;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
public class DataLogger {
    private FileWriter writer;
    public void startLogging(String filename) {
        try {
            String path = "/sdcard/FIRST/java/src/" + filename + ".csv";
            File file = new File(path);
            if (file.getParentFile() != null) {
                file.getParentFile().mkdirs();
            }
            writer = new FileWriter(path, true);
        } catch (IOException e) {
            e.printStackTrace();
        }
    }
    public void logStep(Tensor stateVector, double drive, double strafe, double turn, double intake) {
        if (writer == null || stateVector == null) {
            return;
        }
        try {
            StringBuilder row = new StringBuilder();
            for (int i = 0; i < stateVector.getHeight(); i++) {
                row.append(stateVector.get(i, 0, 0)).append(",");
            }
            row.append(drive).append(",");
            row.append(strafe).append(",");
            row.append(turn).append(",");
            row.append(intake).append("\n");
            writer.write(row.toString());
            writer.flush();
        } catch (IOException e) {
            e.printStackTrace();
        }
    }
    public void stopLogging() {
        try {
            if (writer != null) {
                writer.flush();
                writer.close();
                writer = null;
            }
        } catch (IOException e) {
            e.printStackTrace();
        }
    }
}
