package org.firstinspires.ftc.teamcode.AI;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Locale;
import java.util.function.LongSupplier;

/**
 * Records (state, action) rows to a CSV, one new file per run.
 *
 * File name:  <name>_<yyyyMMdd_HHmmss>.csv  (a _2, _3... suffix if that name is already taken).
 * The file is created on the first row or marker, so a run that logs nothing leaves no file.
 *
 * Layout:
 *   # lines     metadata (session id, start time, layout) and, in the middle, event markers;
 *               read with  pandas.read_csv(path, comment='#')  or numpy.loadtxt (skips '#')
 *   header      session_id,t_ms,<state features...>,drive,strafe,turn,intake,shooter_on
 *   rows        session_id = the run's start time in epoch seconds (same on every row of a file,
 *               unique per run, so files can be concatenated); t_ms = milliseconds since logging
 *               started (monotonic, unaffected by the controller's clock)
 *   last line   "# end rows=<n> duration_ms=<ms>". A file without it ended uncleanly
 *               (crash or power loss), and its data rows are still valid.
 */
public class DataLogger {
    public static final String DEFAULT_DIR = "/sdcard/FIRST/java/src/";
    private static final String[] OUTPUT_NAMES = {"drive", "strafe", "turn", "intake", "shooter_on"};

    private final LongSupplier wallClockMillis;
    private final LongSupplier nanoClock;

    private File dir;
    private String baseName;
    private long sessionStartMillis;
    private long sessionStartNanos;
    private boolean sessionActive = false;
    private boolean openFailed = false;
    private final Map<String, String> metadata = new LinkedHashMap<>();
    private FileWriter writer;
    private File file;
    private long rows = 0;

    public DataLogger() {
        this(System::currentTimeMillis, System::nanoTime);
    }

    public DataLogger(LongSupplier wallClockMillis, LongSupplier nanoClock) {
        this.wallClockMillis = wallClockMillis;
        this.nanoClock = nanoClock;
    }

    public void startLogging(String filename) {
        startLogging(new File(DEFAULT_DIR), filename);
    }

    /** Begins a session. Nothing touches the disk until the first logStep/logMarker. */
    public void startLogging(File dir, String filename) {
        stopLogging();
        this.dir = dir;
        this.baseName = filename;
        this.sessionStartMillis = wallClockMillis.getAsLong();
        this.sessionStartNanos = nanoClock.getAsLong();
        this.sessionActive = true;
        this.openFailed = false;
        this.rows = 0;
        this.metadata.clear();
    }

    /**
     * Adds a "# key=value" line to the file's header. Call it after startLogging and before the first
     * row or marker (the header is written then); later calls write the line where the file is.
     */
    public void putMetadata(String key, String value) {
        String clean = (key + "=" + value).replace('\n', ' ').replace('\r', ' ');
        if (writer != null) {
            try {
                writer.write("# meta " + clean + "\n");
                writer.flush();
            } catch (IOException e) {
                e.printStackTrace();
            }
        } else {
            metadata.put(key, clean.substring(key.length() + 1));
        }
    }

    /** The file being written, or null until the first row. */
    public File getFile() {
        return file;
    }

    public void logStep(Tensor stateVector, double drive, double strafe, double turn, double intake, boolean shooterOn) {
        if (stateVector == null || !ensureOpen()) {
            return;
        }
        try {
            StringBuilder row = new StringBuilder();
            row.append(sessionStartMillis / 1000).append(",");
            row.append(elapsedMillis()).append(",");
            for (int i = 0; i < stateVector.getHeight(); i++) {
                row.append(stateVector.get(i, 0, 0)).append(",");
            }
            row.append(drive).append(",");
            row.append(strafe).append(",");
            row.append(turn).append(",");
            row.append(intake).append(",");
            row.append(shooterOn ? 1 : 0).append("\n");
            writer.write(row.toString());
            writer.flush();
            rows++;
        } catch (IOException e) {
            e.printStackTrace();
        }
    }

    /** Writes an event line (e.g. "opmode_start") at the current time. It starts with '#', so data readers skip it. */
    public void logMarker(String label) {
        if (!ensureOpen()) {
            return;
        }
        try {
            String clean = label == null ? "" : label.replace('\n', ' ').replace('\r', ' ');
            writer.write("# marker t_ms=" + elapsedMillis() + " " + clean + "\n");
            writer.flush();
        } catch (IOException e) {
            e.printStackTrace();
        }
    }

    public void stopLogging() {
        try {
            if (writer != null) {
                writer.write("# end rows=" + rows + " duration_ms=" + elapsedMillis() + "\n");
                writer.flush();
                writer.close();
            }
        } catch (IOException e) {
            e.printStackTrace();
        }
        writer = null;
        sessionActive = false;
    }

    private long elapsedMillis() {
        return (nanoClock.getAsLong() - sessionStartNanos) / 1_000_000L;
    }

    private boolean ensureOpen() {
        if (writer != null) {
            return true;
        }
        if (!sessionActive || openFailed) {
            return false;
        }
        try {
            dir.mkdirs();
            file = uniqueFile();
            writer = new FileWriter(file, false);
            writer.write("# session_id=" + (sessionStartMillis / 1000) + "\n");
            writer.write("# started=" + new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss", Locale.US).format(new Date(sessionStartMillis)) + "\n");
            writer.write("# source=" + baseName + "\n");
            writer.write("# state_vector_size=" + StateVectorizer.VECTOR_SIZE + "\n");
            for (Map.Entry<String, String> m : metadata.entrySet()) {
                writer.write("# " + m.getKey() + "=" + m.getValue() + "\n");
            }
            writer.write("# read with pandas.read_csv(path, comment='#'); lines starting with # are metadata and markers\n");
            writer.write(buildHeader() + "\n");
            writer.flush();
            return true;
        } catch (IOException e) {
            openFailed = true;   // report once, then stop trying instead of failing on every loop
            e.printStackTrace();
            writer = null;
            return false;
        }
    }

    private File uniqueFile() {
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date(sessionStartMillis));
        File candidate = new File(dir, baseName + "_" + stamp + ".csv");
        for (int n = 2; candidate.exists(); n++) {
            candidate = new File(dir, baseName + "_" + stamp + "_" + n + ".csv");
        }
        return candidate;
    }

    static String buildHeader() {
        StringBuilder header = new StringBuilder("session_id,t_ms,");
        for (String name : StateVectorizer.FEATURE_NAMES) {
            header.append(name).append(",");
        }
        for (int i = 0; i < OUTPUT_NAMES.length; i++) {
            header.append(OUTPUT_NAMES[i]);
            if (i < OUTPUT_NAMES.length - 1) {
                header.append(",");
            }
        }
        return header.toString();
    }
}
