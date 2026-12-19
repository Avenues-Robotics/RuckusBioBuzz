package org.firstinspires.ftc.teamcode.diagnostics.podlab;

import android.content.Context;

import com.qualcomm.robotcore.util.RobotLog;
import com.qualcomm.robotcore.util.WebHandlerManager;

import org.firstinspires.ftc.ftccommon.external.WebHandlerRegistrar;
import org.firstinspires.ftc.robotcore.internal.webserver.WebHandler;

import java.util.HashMap;
import java.util.List;
import java.util.Map;

import fi.iki.elonen.NanoHTTPD;

public class PodLabWeb {
    private PodLabWeb() {
    }

    @WebHandlerRegistrar
    public static void attachWebServer(Context context, WebHandlerManager manager) {
        try {
            manager.register("/podlab/state", new WebHandler() {
                @Override
                public NanoHTTPD.Response getResponse(NanoHTTPD.IHTTPSession session) {
                    return text("application/json", PodLab.stateJson);
                }
            });
            manager.register("/podlab/cmd", new WebHandler() {
                @Override
                public NanoHTTPD.Response getResponse(NanoHTTPD.IHTTPSession session) {
                    Map<String, String> c = new HashMap<>();
                    for (Map.Entry<String, List<String>> e : session.getParameters().entrySet()) {
                        if (!e.getValue().isEmpty()) c.put(e.getKey(), e.getValue().get(0));
                    }
                    PodLab.commands.add(c);
                    return text("application/json", "{\"queued\":true}");
                }
            });
            manager.register("/podlab/rec.csv", new WebHandler() {
                @Override
                public NanoHTTPD.Response getResponse(NanoHTTPD.IHTTPSession session) {
                    PodLab.Recorder r = PodLab.lastRecorder;
                    return text("text/csv", r == null ? "" : r.csv());
                }
            });
        } catch (RuntimeException e) {
            RobotLog.ee("PodLab", e, "Failed to register /podlab");
        }
    }

    private static NanoHTTPD.Response text(String mime, String body) {
        NanoHTTPD.Response r = NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.OK, mime, body);
        r.addHeader("Access-Control-Allow-Origin", "*");
        r.addHeader("Cache-Control", "no-store");
        return r;
    }
}
