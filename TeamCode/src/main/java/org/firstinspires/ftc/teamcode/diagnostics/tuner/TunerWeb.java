package org.firstinspires.ftc.teamcode.diagnostics.tuner;

import android.content.Context;

import com.qualcomm.robotcore.util.RobotLog;
import com.qualcomm.robotcore.util.WebHandlerManager;

import org.firstinspires.ftc.ftccommon.external.WebHandlerRegistrar;
import org.firstinspires.ftc.robotcore.internal.webserver.WebHandler;

import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ConcurrentLinkedQueue;

import fi.iki.elonen.NanoHTTPD;

public class TunerWeb {
    public static final ConcurrentLinkedQueue<Map<String, String>> commands = new ConcurrentLinkedQueue<>();
    public static volatile String state = "{\"live\":false}";
    public static volatile String recordingCsv = "";
    public static volatile String shotsCsv = "";
    public static volatile long lastPublishMs;
    public static volatile long lastClientMs;

    public static boolean live() {
        return System.currentTimeMillis() - lastPublishMs < 1500;
    }

    @WebHandlerRegistrar
    public static void attachWebServer(Context context, WebHandlerManager manager) {
        try {
            manager.register("/tuner", page());
            manager.register("/tuner/", page());
            manager.register("/tuner/state", json(() -> live() ? state : "{\"live\":false,\"message\":\"Start the Mechanism Tuner v2 OpMode.\"}"));
            manager.register("/tuner/cmd", session -> {
                lastClientMs = System.currentTimeMillis();
                Map<String, String> c = params(session);
                commands.add(c);
                return NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.OK, "application/json", "{\"ok\":true,\"live\":" + live() + "}");
            });
            manager.register("/tuner/rec.csv", text(() -> recordingCsv));
            manager.register("/tuner/shots.csv", text(() -> shotsCsv));
        } catch (RuntimeException e) {
            RobotLog.ee("Tuner", e, "could not register /tuner");
        }
    }

    interface Body {
        String get();
    }

    private static WebHandler page() {
        return session -> NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.OK, "text/html", load("tuner.html"));
    }

    private static WebHandler json(Body body) {
        return session -> {
            lastClientMs = System.currentTimeMillis();
            return NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.OK, "application/json", body.get());
        };
    }

    private static WebHandler text(Body body) {
        return session -> NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.OK, "text/csv", body.get());
    }

    private static Map<String, String> params(NanoHTTPD.IHTTPSession session) {
        Map<String, String> out = new HashMap<>();
        for (Map.Entry<String, List<String>> e : session.getParameters().entrySet()) {
            if (!e.getValue().isEmpty()) out.put(e.getKey(), e.getValue().get(0));
        }
        return out;
    }

    private static String load(String name) {
        try (InputStream in = TunerWeb.class.getResourceAsStream(name)) {
            if (in == null) return "<h1>" + name + " is not in the APK</h1>";
            ByteArrayOutputStream out = new ByteArrayOutputStream();
            byte[] buffer = new byte[8192];
            int n;
            while ((n = in.read(buffer)) != -1) out.write(buffer, 0, n);
            return out.toString("UTF-8");
        } catch (Exception e) {
            return "<h1>could not load " + name + "</h1>";
        }
    }
}
