# FTC Logger

FTC Logger lets you graph values from within an OpMode and write CSV data logs on the Robot Controller, and provides a built-in web UI to explore plots, statistics, and run data, and to download your logs.

![FTC Logger preview](logger-preview.png)

## What it does
- Writes graph runs as JSONL files under:
  `.../ftc-logger/<OpMode>/<RunNumber>.jsonl`
- Writes data logs as CSV files under `/sdcard/FIRST/Datalogs/` with `Datalogger`
- Exposes a lightweight HTTP API on the RC web server at `/logger/api/*`
- Serves a web UI at `/logger` for plotting and inspecting graph runs, and for browsing and downloading data logs
- Lets you view and edit `public static` variables of `@Configurable` classes live from the web UI
- Lets you INIT / start / stop OpModes from the browser, with live telemetry and a live plot of the running OpMode's log

## How to add to your Robot Controller
1) **[Download logger.zip](https://github.com/Avenues-Robotics/ftc-logger/releases/latest/download/logger.zip)** and unzip it. You'll get a folder named `logger`.
   (Don't use GitHub's green "Code → Download ZIP" button: that folder is named `ftc-logger-main` and won't compile until you rename it.)
2) Drag the `logger` folder into `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` (in Android Studio, that's the `teamcode` package). `dev-tools` and `demoOpModes` are optional and can be deleted. That's all: no Gradle or other setup is needed.
3) Follow the instructions below to use it in an OpMode

## How to use in an OpMode
Graph from the same object you already use for telemetry:

1) Create a `LoggerTelemetry`: `LoggerTelemetry telemetry = new LoggerTelemetry(this);`
2) Each loop, add values to the graph: `telemetry.addGraph("test encoder", pos, "test power", testPower);`
3) Call `telemetry.update()` as usual. It sends telemetry to the Driver Station **and** writes one graph row. Time (in seconds) is added for you.

`LoggerTelemetry` is regular telemetry plus `addGraph`. Regular telemetry calls like `addData`, `addLine`, `log()`, etc. are unaffected.

### Example OpMode
This assumes you have a motor and encoder plugged into your Robot Controller and named `testMotor` in your configuration. It's the same as `demoOpModes/LoggerDemoOneMotor.java`.

```java
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.logger.java.LoggerTelemetry;

@TeleOp(name = "Sample Logger Op Mode", group = "Logger")
public class SampleLoggerOpMode extends LinearOpMode {
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor testMotor = null;
    private double testPower = 1.0;

    @Override
    public void runOpMode() throws InterruptedException {
        testMotor = hardwareMap.get(DcMotor.class, "testMotor");

        // Replaces the OpMode's telemetry for this method: same calls, plus addGraph().
        LoggerTelemetry telemetry = new LoggerTelemetry(this);

        waitForStart();
        runtime.reset();

        while (opModeIsActive() && runtime.seconds() < 5.0) {
            testMotor.setPower(testPower);
            testPower -= 0.01;

            int pos = testMotor.getCurrentPosition();

            telemetry.addData("Motor encoder", pos);                            // Driver Station
            telemetry.addGraph("test encoder", pos, "test power", testPower);   // graph: name, value pairs
            telemetry.update();                                                 // sends both
        }
    }
}
```

### Details
- `addGraph` can be called several times before `update()`; all values go into the same row. Reusing a name replaces its value.
- Graph time starts at 0 on the first row. `resetGraphTime()` restarts it (for example, right after `waitForStart()` if you graphed during INIT).
- The graph file is created on the first graph row (OpModes that never graph don't leave empty runs) and closed automatically when the OpMode stops.
- If the graph file can't be created, a message is added to the Driver Station telemetry log and the OpMode keeps running.
- To also send telemetry to FTC Dashboard, wrap it: `new LoggerTelemetry(new MultipleTelemetry(telemetry, dashboard.getTelemetry()), hardwareMap.appContext, "MyOpMode")`.

### Advanced: writing graphs directly with `GraphWriter`
`LoggerTelemetry` writes through `GraphWriter` (called `LogWriter` in earlier versions). Use `GraphWriter` yourself if you need to control the timestamps (your own clock, or milliseconds/nanoseconds), or graph without telemetry:

```java
import org.firstinspires.ftc.teamcode.logger.java.GraphWriter;

GraphWriter graph = new GraphWriter(hardwareMap.appContext, getClass().getSimpleName());
if (!graph.isReady()) {
    telemetry.addData("Graph writer failed to start", graph.getInitError());
}
// ...each loop: time first, then name, value pairs
graph.logMilliseconds(runtime.milliseconds(), "test encoder", pos, "test power", testPower);
// ...when done
graph.close();
```

## Data logs (CSV files)
Graphs are for plotting numbers in the browser. When you want a file to open in a spreadsheet, or to log text such as a state machine's state, use `Datalogger`. It is based on the FTC SDK's [Datalogging sample](https://github.com/FIRST-Tech-Challenge/WikiSupport/tree/master/SampleOpModes/Datalogging). The newest file appears under **Logs** in the web UI (bottom of the second column); **View/Manage Log Files** lists them all, to download or delete.

```java
import org.firstinspires.ftc.teamcode.logger.java.Datalogger;

Datalogger datalog = new Datalogger("State", "Target", "Position", "Power");
waitForStart();
datalog.resetTime(); // optional: Time starts at 0 at START instead of at the first row
while (opModeIsActive()) {
    // ...
    datalog.log(state, target, pos, power); // one row, values in the same order as the fields
}
```

Or set values by name, from anywhere in your code, and write a row when you're ready:

```java
datalog.set("State", "LIFTING");
datalog.set("Position", pos);
datalog.writeLine();
```

- Files are written to `/sdcard/FIRST/Datalogs/<OpMode>_<date>_<time>.csv`, a new file for every run, named after the running OpMode. To choose the name yourself, add `setName`: `new Datalogger("Target", "Position").setName("armTuning")`.
- The first column, `Time`, is seconds since the first row. `resetTime()` restarts it at 0.
- Values can be numbers, booleans, or text. Values set with `set()` are kept until you change them, so each row repeats the latest value.
- Fields can be added with `set()` until the first row is written. After that the columns are fixed.
- The file is created on the first row and closed automatically when the OpMode stops. If it can't be created, the OpMode keeps running, a message is added to the Driver Station telemetry log, and `getError()` says why.
- It works the same anywhere: in the OpMode, as a field, or inside a subsystem class. Nothing needs to be passed in.
- The Logs section also lists `.csv` and `.txt` files from other code that writes to `/sdcard/FIRST/Datalogs`, such as the FTC Datalogger sample.

See `demoOpModes/DataloggerDemoNoHardware.java` for a complete example.

## Configurable variables
Mark any class in TeamCode with `@Configurable` and its `public static` (non-final) fields show up in the **Configurable** panel. Values can be edited from the browser while the robot is running.

```java
import org.firstinspires.ftc.teamcode.logger.java.Configurable;

@Configurable
@TeleOp(name = "Arm Tuner")
public class ArmTuner extends LinearOpMode {
    public static double kP = 0.01;
    public static int targetPosition = 500;
    public static boolean useFeedforward = true;
    // ...
}
```

- The class that matches the currently selected OpMode (by class name, the same name used for its graph folder) is listed first and expanded; other classes are collapsed. Nested classes (e.g. `ArmTuner.Params`) are grouped with their outer OpMode.
- Supported types: `int`, `long`, `short`, `byte`, `double`, `float`, `boolean` (and boxed versions), `String`, and enums. `final` fields and other types are not shown.
- Type a value and press Enter (or click away) to send it. A green border means it was applied; red means it was rejected (hover for the reason). Esc reverts.
- Changes take effect the next time your code reads the field, so read the field inside your loop for live tuning. Values are not saved: they reset to the defaults in your code when the Robot Controller app restarts.
- Click ↺ next to a value to reset it to the value in your code. It only appears when the value has been changed.
- The panel reloads the current values automatically when an OpMode is initialized or stops, and when the robot reconnects (for example after installing a new build, so new `@Configurable` classes show up).
- Classes are found by scanning the installed TeamCode APK, so this works for code built with Android Studio (not OnBot Java).

## Viewing graphs and logs
- Connect to the Robot Controller WiFi, then open a browser to `http://192.168.43.1:8080/logger`
- In **Graphs**, select an OpMode and choose from its runs. **Manage Graphs** lets you rename or delete graph runs.
- **Logs** shows the most recent data log file. **View/Manage Log Files** opens all of them, in a collapsible group per OpMode, newest first. Click the download arrow to save one, or ✕ to delete it. The list refreshes while an OpMode runs and when it stops.

## Running OpModes from the web UI
The **Robot** panel in the top left works like the Driver Station:
- Pick an OpMode (Autonomous and TeleOp are grouped), then press **INIT**.
- While initialized, **▶** (start) and **■** (stop) appear side by side.
- While running, only **■** is shown.
- Press **Space** at any time while an OpMode is initialized or running to stop it (e-stop). It works wherever the keyboard focus is.

The panel follows changes made from the Driver Station as well.

### Live plot
While an OpMode is initialized or running, the plot follows the graph file it is writing and updates about four times a second. The **Live** button in the plot toolbar turns this on or off; its dot pulses red while following.
- The time axis starts as a 30-second window and auto-scales once the run goes past 30 s.
- Zoom or pan to freeze the view; press **Extents** to resume auto-scaling.
- The OpMode and Run pickers are greyed out while an OpMode is initialized or running; stop it to pick a different graph.
- When the run ends, the last rows are fetched and the stats and table are refreshed.

The OpMode's graph is found automatically: it is the newest `.jsonl` file written since INIT, in any OpMode folder.

### Telemetry
The Telemetry panel shows exactly what the Driver Station shows for the current OpMode: `addData` items, `addLine` lines, `Func` values, number formatting, separators, and the `telemetry.log()` lines (below the dashed divider). After the OpMode stops, its last telemetry stays visible, dimmed.

Telemetry is read from the SDK's own telemetry object, so it works without any changes to your OpMode, including when you wrap `telemetry` (for example with FTC Dashboard's `MultipleTelemetry`). HTML-formatted telemetry (`DisplayFormat.HTML`) is detected from the content and rendered with a safe subset of tags.

> Safety: the robot will move when you press ▶. Keep a Driver Station connected so you can stop it, because the Driver Station's emergency stop still applies.


## Dev tools
The `dev-tools` folder contains a lightweight local server, a fake robot, and a sample graph file so you can iterate on the UI without deploying to a Robot Controller.

- Location: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/logger/dev-tools`
- UI assets: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/logger/web`
- `logger-dev-server.py`: serves the local UI and can proxy the API or serve fake data
- `build-web-assets.py`: compiles `web/*` into `java/WebAssets.java` (see below)
- `0001.jsonl`: sample graph file used by the dev server

### Editing the web UI
The robot serves the web UI from `java/WebAssets.java`, a generated file that contains `web/index.html`, `web/style.css`, `web/app.js` and `web/logo.png`. That's what lets teams install the logger by copying one folder, with no Gradle changes. Don't edit `WebAssets.java` by hand: edit the files in `web`, then regenerate it before building for the robot or committing:

```bash
python3 TeamCode/src/main/java/org/firstinspires/ftc/teamcode/logger/dev-tools/build-web-assets.py
```

The dev server always serves `web` directly, and prints a warning in its terminal when `WebAssets.java` is out of date. `build-web-assets.py --check` exits with an error when it's out of date (useful in CI or a pre-commit hook).

### Run with fake data
```bash
python3 TeamCode/src/main/java/org/firstinspires/ftc/teamcode/logger/dev-tools/logger-dev-server.py --fake
```
Then open `http://127.0.0.1:8000/`. The UI is served from the `web` folder next to `dev-tools`, so this works from any directory (pass `--root PATH` to serve a different copy).

### Fake robot
With `--fake`, the **Robot** panel drives a simulated robot:

| OpMode | Type | Behavior |
| --- | --- | --- |
| Auto Example | Autonomous | Arm simulation; ends on its own after 5 s |
| Arm PID Test | TeleOp | Arm simulation; runs until stopped |
| Logger Demo No Hardware | TeleOp | Noisy `x`/`y` data like the demo OpMode; ends after 10 s |

The fake OpModes also send telemetry (status, arm position, power, gains, and log lines), so the Telemetry panel and live plot can be tried without a robot.

- INIT takes a moment to apply, as on a real robot.
- Each INIT creates a new run file (`0002.jsonl`, `0003.jsonl`, ...) under the `DEV_TEST` OpMode, and START fills it. The plot follows it live.
- The arm simulation reads the fake Configurable values every tick: `ArmConstants.kP`, `kD` and `maxPower`, plus `DEV_TEST.targetPosition` and `mode` (`IDLE` cuts power). Change them in the Configurable panel and the next run, or the current one, reflects it.
- Each run also writes a CSV data log to `Datalogs/` (next to the script), which shows up in the **Logs** section.
- On startup, sample log files dated today, yesterday and earlier (plus a `.txt` like the FTC Datalogger sample writes) are added to `Datalogs/` so the Logs list has something to show. They're regenerated with fresh dates on every start; your own runs are left alone.
- New runs are written next to the script by default. Use `--fake-dir PATH` to keep them somewhere else, or delete them from **Manage Graphs** and **Logs**.

### Run while connected to the Robot Controller WiFi
```bash
python3 TeamCode/src/main/java/org/firstinspires/ftc/teamcode/logger/dev-tools/logger-dev-server.py
```
Then open `http://127.0.0.1:8000/`. API calls are proxied to `http://192.168.43.1:8080`; pass `--robot URL` to use a different address.

## License
MIT License. See the repository `LICENSE` file for details.
