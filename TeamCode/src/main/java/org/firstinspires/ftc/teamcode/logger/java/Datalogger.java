package org.firstinspires.ftc.teamcode.logger.java;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.RobotLog;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.text.DecimalFormat;
import java.text.DecimalFormatSymbols;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

/**
 * Writes a CSV data log that you can browse and download from the logger web UI ("Logs").
 * Based on the FTC SDK's Datalogger sample.
 *
 * <pre>
 * Datalogger datalog = new Datalogger("target", "position", "power");
 * waitForStart();
 * while (opModeIsActive()) {
 *     datalog.log(target, pos, power);   // one row, values in the same order as the fields
 * }
 * </pre>
 *
 * Or set values by name, from anywhere in your code, and write a row when you're ready:
 * <pre>
 * datalog.set("position", pos);
 * datalog.set("state", "LIFTING");        // text works too
 * datalog.writeLine();
 * </pre>
 *
 * Files are written to {@code /sdcard/FIRST/Datalogs/<name>_<date>_<time>.csv}; the name is
 * the running OpMode's class name unless you choose one with {@link #setName}. Every OpMode run
 * gets its own file. It works the same in an OpMode or in any other class (a subsystem, say).
 * <ul>
 *   <li>The first column, {@code Time}, is seconds since the first row (see {@link #resetTime()}).</li>
 *   <li>Values set with {@link #set} are kept until changed, so each row repeats the latest value.</li>
 *   <li>Fields can be added with {@link #set} until the first row is written; after that the
 *       columns are fixed and new names are ignored (with a warning in the robot log).</li>
 *   <li>The file is created on the first row (so INIT-only runs leave nothing behind) and closed
 *       automatically when the OpMode stops.</li>
 *   <li>If the file can't be created, the OpMode keeps running; see {@link #getError()}.</li>
 * </ul>
 */
public class Datalogger implements AutoCloseable {
    private static final String TAG = "Datalogger";

    /** File name prefix chosen with setName(), or null for the running OpMode's class name. */
    private String name = null;

    /** Column name -> latest value, in column order (Time is added in front when writing). */
    private final Map<String, Object> values = new LinkedHashMap<>();
    private final Set<String> warnedFields = new HashSet<>();

    private final DecimalFormat numberFormat =
            new DecimalFormat("0.######", DecimalFormatSymbols.getInstance(Locale.US));
    private final DecimalFormat timeFormat =
            new DecimalFormat("0.000", DecimalFormatSymbols.getInstance(Locale.US));

    private BufferedWriter writer = null;
    private File file = null;
    private String error = null;
    private boolean closed = false;
    private long startNanos = -1;

    /**
     * Creates a data log with these columns (a {@code Time} column is added in front).
     * The file is named after the running OpMode; see {@link #setName} to choose a name.
     *
     * @param fields Column names, in order. More can be added with {@link #set} before the first row.
     */
    public Datalogger(String... fields) {
        for (String f : fields) {
            if (f == null || f.trim().isEmpty()) throw new IllegalArgumentException("Datalogger field names can't be empty");
            if ("Time".equals(f)) throw new IllegalArgumentException("\"Time\" is added automatically; pick another field name");
            values.put(f, null);
        }
        OpModeControl.closeOnStop(this);
    }

    /**
     * Names the file instead of using the OpMode's class name: "armTuning" gives
     * {@code armTuning_2026-12-03_14-05-09.csv}. Call it before the first row is written
     * (later calls are ignored), e.g. {@code new Datalogger("target", "position").setName("armTuning")}.
     */
    public synchronized Datalogger setName(String name) {
        if (writer != null || file != null) {
            RobotLog.ww(TAG, "setName(\"%s\") ignored: the file was already created", name);
            return this;
        }
        String safe = name == null ? "" : FileSystemUtilities.sanitize(name.trim());
        this.name = safe.isEmpty() ? null : safe; // empty / null: back to the OpMode's name
        return this;
    }

    /**
     * Sets a field's value for the next row (and later rows, until it is changed).
     * Numbers, booleans and text are all fine; null leaves the cell empty.
     */
    public synchronized Datalogger set(String field, Object value) {
        if (field == null) return this;
        if (values.containsKey(field)) {
            values.put(field, value);
        } else if (writer == null && !"Time".equals(field)) {
            values.put(field, value); // header not written yet: add a column
        } else if (warnedFields.add(field)) {
            RobotLog.ww(TAG, "Ignoring field \"%s\": the columns of %s were fixed when the first row was written",
                    field, file != null ? file.getName() : "this Datalogger");
        }
        return this;
    }

    /**
     * Writes one row with {@code values} in the same order as the fields.
     *
     * @throws IllegalArgumentException if the number of values doesn't match the number of fields.
     */
    public synchronized void log(Object... rowValues) {
        if (rowValues.length != values.size()) {
            throw new IllegalArgumentException("Datalogger.log got " + rowValues.length
                    + " values for " + values.size() + " fields " + values.keySet());
        }
        int i = 0;
        for (Map.Entry<String, Object> e : values.entrySet()) e.setValue(rowValues[i++]);
        writeLine();
    }

    /** Writes one row with the current values. */
    public synchronized void writeLine() {
        if (closed || error != null) return;
        if (writer == null && !open()) return;

        long now = System.nanoTime();
        if (startNanos < 0) startNanos = now;

        StringBuilder sb = new StringBuilder();
        sb.append(timeFormat.format((now - startNanos) / 1e9));
        for (Object v : values.values()) {
            sb.append(',').append(cell(v));
        }
        writeRaw(sb.append('\n').toString());
    }

    /** Restarts the Time column at 0 on the next row (e.g. right after waitForStart()). */
    public synchronized void resetTime() {
        startNanos = -1;
    }

    /** The CSV file, or null before the first row is written. */
    public synchronized File getFile() {
        return file;
    }

    /** Why the file couldn't be created or written, or null if all is well. */
    public synchronized String getError() {
        return error;
    }

    /** Closes the file. Called automatically when the OpMode stops. */
    @Override
    public synchronized void close() {
        closed = true;
        try {
            if (writer != null) writer.close();
        } catch (IOException ignored) { }
        writer = null;
    }

    // ---- internals ----

    private boolean open() {
        try {
            File dir = FileSystemUtilities.getDatalogDir();
            // Looked up now rather than in the constructor: a Datalogger made as an OpMode field
            // is created before INIT, when the OpMode isn't known yet.
            String name = this.name != null ? this.name : defaultName();
            String stamp = new SimpleDateFormat("yyyy-MM-dd_HH-mm-ss", Locale.US).format(new Date());
            File f = new File(dir, name + "_" + stamp + ".csv");
            for (int n = 2; f.exists(); n++) f = new File(dir, name + "_" + stamp + "_" + n + ".csv");
            writer = new BufferedWriter(new OutputStreamWriter(new FileOutputStream(f), StandardCharsets.UTF_8));
            file = f;

            List<String> header = new ArrayList<>();
            header.add("Time");
            header.addAll(values.keySet());
            StringBuilder sb = new StringBuilder();
            for (int i = 0; i < header.size(); i++) {
                if (i > 0) sb.append(',');
                sb.append(escape(header.get(i)));
            }
            writeRaw(sb.append('\n').toString());
            return error == null;
        } catch (IOException | RuntimeException e) {
            fail("Datalogger failed to start: " + e);
            return false;
        }
    }

    private void writeRaw(String s) {
        try {
            writer.write(s);
            writer.flush(); // keep the file complete for downloads while the OpMode runs
        } catch (IOException e) {
            fail("Datalogger write failed: " + e);
        }
    }

    private void fail(String message) {
        error = message;
        RobotLog.ee(TAG, message);
        OpMode opMode = OpModeControl.activeUserOpMode();
        if (opMode != null && opMode.telemetry != null) {
            try { opMode.telemetry.log().add(message); } catch (Throwable ignored) { }
        }
        close();
    }

    /** The running OpMode's class name, or "Datalog" outside an OpMode. */
    private static String defaultName() {
        OpMode opMode = OpModeControl.activeUserOpMode();
        String n = opMode != null ? FileSystemUtilities.sanitize(opMode.getClass().getSimpleName()) : "";
        return n.isEmpty() ? "Datalog" : n;
    }

    private String cell(Object v) {
        if (v == null) return "";
        if (v instanceof Double || v instanceof Float) {
            double d = ((Number) v).doubleValue();
            if (Double.isNaN(d) || Double.isInfinite(d)) return String.valueOf(d);
            return numberFormat.format(d);
        }
        return escape(String.valueOf(v));
    }

    private static String escape(String s) {
        if (s.indexOf(',') < 0 && s.indexOf('"') < 0 && s.indexOf('\n') < 0 && s.indexOf('\r') < 0) return s;
        return '"' + s.replace("\"", "\"\"") + '"';
    }
}
