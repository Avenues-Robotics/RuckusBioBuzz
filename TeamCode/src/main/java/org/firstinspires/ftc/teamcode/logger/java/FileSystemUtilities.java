package org.firstinspires.ftc.teamcode.logger.java;

import android.content.Context;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;

/** Filesystem layout utilities for FTC Logger. */
public final class FileSystemUtilities {

    private FileSystemUtilities() { }

    /** Graph root: <external files>/ftc-logger */
    public static File getRootDir(Context context) {
        File base = context.getExternalFilesDir(null);
        if (base == null) base = context.getFilesDir();
        File root = new File(base, "ftc-logger");
        //noinspection ResultOfMethodCallIgnored
        root.mkdirs();
        return root;
    }

    /** Ensures opmode folder exists. */
    public static File getOpModeDir(Context context, String opModeName) {
        File dir = new File(getRootDir(context), sanitize(opModeName));
        //noinspection ResultOfMethodCallIgnored
        dir.mkdirs();
        return dir;
    }

    /**
     * Datalog folder: /sdcard/FIRST/Datalogs
     *
     * The same folder the FTC SDK's Datalogger sample uses (Android Studio version), so files it
     * writes show up in the web UI too, and files can also be pulled over USB / adb.
     */
    public static File getDatalogDir() {
        File dir = new File(AppUtil.FIRST_FOLDER, "Datalogs");
        //noinspection ResultOfMethodCallIgnored
        dir.mkdirs();
        return dir;
    }

    public static String sanitize(String name) {
        if (name == null) return "UnknownOpMode";
        // Keep it filesystem safe
        return name.replaceAll("[^A-Za-z0-9._-]+", "_");
    }
}
