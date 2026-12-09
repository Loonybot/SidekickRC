/// Sidekick state maintained across op modes and captures.
///
/// Copyright James Goossen.
package com.loonybot.sidekick;

import android.content.Context;
import android.os.Environment;
import android.util.Log;

import androidx.annotation.NonNull;

import com.google.gson.Gson;
import com.qualcomm.ftccommon.FtcEventLoop;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.ftccommon.external.OnCreate;
import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.Quaternion;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import org.json.JSONObject;
import org.objenesis.Objenesis;
import org.objenesis.ObjenesisStd;

import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.lang.reflect.Constructor;
import java.lang.reflect.Field;
import java.lang.reflect.InvocationTargetException;
import java.util.Calendar;
import java.util.HashMap;
import java.util.HashSet;
import java.util.IllegalFormatException;
import java.util.LinkedList;
import java.util.Locale;
import java.util.Objects;
import java.util.Properties;
import java.util.Set;
import java.util.concurrent.CountDownLatch;
import java.util.function.BiFunction;

import fi.iki.elonen.NanoWSD;

/// OpMode notification types.
enum OpModeNotification { PRE_INIT, PRE_START, POST_STOP }
enum ApiRequestedState { NOT_CALLED, ENABLED, DISABLED }

/// Core Sidekick class whose single instantiation persists for the duration of the robot being
/// powered on. Multiple captures may be instantiated in that time.
public class Sidekick implements OpModeManagerNotifier.Notifications {
    /// Package-private class for storing the serializer and its default object.
    static class SerializerInfo<T> {
        Class<? extends T> klass; // Class type that the serializer applies to
        int identifier; // Identifier of this serializer; increments on every one, starts from zero
        Sk.Serializer<T> serializer; // Serializer for this type
        Object[] prototypeOutput; // Serialized sample that gives us the output object types
        String format; // Format describing parameter names and units, e.g., "x=in, y=in, heading=rad"
        SerializerInfo(Class<? extends T> klass, int identifier, Sk.Serializer<T> serializer, Object[] prototypeOutput, String format) {
            this.klass = klass;
            this.identifier = identifier;
            this.serializer = serializer;
            this.prototypeOutput = prototypeOutput;
            this.format = format;
        }

        Object[] serialize(Object value) {
            return serializer.serialize(klass.cast(value));
        }
    }

    // Sidekick uses threads with these names:
    final static String SAMPLE_WORKER_THREAD_NAME = "Sidekick Sample Worker";
    final static String FILE_WORKER_THREAD_NAME = "Sidekick File Worker";
    final static String GAMEPAD_WORKER_THREAD_NAME = "Sidekick Gamepad Worker";
    final static String VIDEO_CAPTURE_THREAD_NAME = "Sidekick Video Capture";

    /// Structure to track non-Sidekick threads that the user has registered.
    static class ThreadRegister {
        int tid; // Linux TID
        String name; // Thread name
        ThreadRegister(int tid, String name) {
            this.tid = tid;
            this.name = name;
        }
    }

    // Run status:
    static ApiRequestedState apiRequestedState = ApiRequestedState.NOT_CALLED; // Was Sk.enable()/disable() called?
    static boolean isInitialized = false; // True if Sidekick has been initialized
    static CountDownLatch primingDoneSignal = new CountDownLatch(1); // Signals when the FileWorker primes are done

    // True constants:
    final static int WEB_SOCKET_PORT = 9090; // Port for the Sidekick web listener
    final static String TAG = "Sidekick"; // Identifier for Logcat error logging
    final static long MIN_STORAGE_MBS = 64; // Always try to keep this many megabytes free in "/sdcard"
    @SuppressWarnings("deprecation")
    final static String SD_CARD_PATH = Environment.getExternalStorageDirectory().getAbsolutePath(); // AKA '/sdcard' sans trailing slash
    final static String SUBDIRECTORY = SD_CARD_PATH + "/sidekick"; // Subdirectory for all captures
    final static String TEMP_LOGCAT_FILE = SUBDIRECTORY + "/logcat.temporary";
    final static boolean isPC = !"The Android Project".equals(System.getProperty("java.vm.name"))
            && !Objects.requireNonNull(System.getProperty("java.runtime.name")).contains("Android");
    final static String FLOODGATE_SENSOR = "floodgateSensor"; // Name of goBilda sensor to measure current draw of entire robot
    static final int INVALID_YEAR_THRESHOLD = 2000; // Cutoff year for deeming the year to be invalid

    // Effective constants:
    final static Sidekick instance = new Sidekick(); // Singleton
    final static Gson gson = new Gson(); // For creating JSON files
    final static Objenesis objenesis = new ObjenesisStd(); // ByteBuddy requirement
    final static Object sidekickLock = new Object(); // Master thread lock for Sidekick

    // Persisted state:
    static boolean isEnabled = true; // True if Sidekick has been enabled by the user
    static boolean nextBootEnabled = true; // True if Sidekick will be enabled on the next boot
    String appBuildTime = ""; // Build time of the currently running app (persisted via properties)
    int buildRuns; // Number of opModes run with the current build of the app
    int matchesToday = 0; // Number of matches played today (persisted via properties)
    int epochCaptureCount = 0; // Number of captures done with an epoch timestamp

    // Run-time state:
    FtcEventLoop eventLoop; // For creating our own HardwareMap and controlling opModes
    SampleWorker sampleWorker; // Periodic thread for periodic work
    GamepadWorker gamepadWorker; // Period thread for recording gamepad input
    FileWorker fileWorker; // File writing thread
    boolean oneTimeOpModeInitializationDone; // True if we've done one-time opMode initialization
    boolean isDefaultOpMode; // True if the default opMode is active
    BiFunction<Integer, Object, Object> emulatorCallback; // Emulator enlightenment callback, if any
    ProxyBuilder proxyBuilder; // Byte Buddy proxy builder
    String lastLogcatTime; // Time that the last logcat was saved (null if none saved yet)
    HashMap<Class<?>, SerializerInfo<?>> serializersMap = new HashMap<>(); // Map of serializers for custom types
    LinkedList<SerializerInfo<?>> serializersList = new LinkedList<>(); // List of all serializers
    Set<Integer> suppressedIssues = new HashSet<>(); // Issue codes that the user wants suppressed
    OpModeNotification expectedNotification = OpModeNotification.PRE_INIT; // The expected next OpMode notification
    HashMap<Thread, ThreadRegister> threadRegistry = new HashMap<>(); // Registered threads
    String captureName = ""; // Name specified by the user for the current capture; includes ".sidekick"
    int retentionDays = 7; // Default retention period, in days
    String[] userSetSamplers = null; // If non-null, the user has specified a set of sampler IDs to query

    final private NanoWSD server = new NanoWSD(WEB_SOCKET_PORT) {
        @Override protected WebSocket openWebSocket(IHTTPSession handshake) {
            return new Socket(handshake);
        }
    };

    /// Output Logcat messages in a consistent and safe way with varargs.
    static String safeFormat(String format, Object... args) {
        try { return String.format(format, args); } catch (IllegalFormatException ignored) { return format; }
    }
    static void logE(String format, Object... args) { // Error
        Log.e(TAG, safeFormat(format, args));
    }
    static void logE(Throwable t, String format, Object... args) {
        Log.e(TAG, safeFormat(format, args), t);
    }
    static void logW(String format, Object... args) { // Warning
        Log.w(TAG, safeFormat(format, args));
    }
    static void logI(String format, Object... args) { // Info
        Log.i(TAG, safeFormat(format, args));
    }

    /// Return true if the fully specified class name is present.
    static boolean usesClass(@SuppressWarnings("SameParameterValue") String className) {
        try {
            Class.forName(className);
            return true;
        } catch (ClassNotFoundException ignored) {
            return false;
        }
    }

    /// Reflection helper to instantiate a class that has a protected or private constructor
    /// for the specified argument.
    public static <T> T instantiateObject(Class<T> klass, Class<?> argType, Object arg) {
        try {
            Constructor<T> constructor = klass.getDeclaredConstructor(argType);
            constructor.setAccessible(true);
            return constructor.newInstance(arg);
        } catch (NoSuchMethodException | InvocationTargetException | InstantiationException | IllegalAccessException e) {
            Sidekick.logE("Failed to instantiate object of class %s", klass.getName());
            return null;
        } 
    }

    /// Reflection helper to get a field value; works on fields of superclasses. Null on failure.
    static <T> T getInstanceField(Object instance, String fieldName, Class<T> fieldType) {
        if (instance == null)
            return null;
        Class<?> currentClass = instance.getClass();
        while (currentClass != null) {
            try {
                Field field = currentClass.getDeclaredField(fieldName);
                field.setAccessible(true);
                Object value = field.get(instance);
                return fieldType.cast(value);
            } catch (NoSuchFieldException ignored) {
                currentClass = currentClass.getSuperclass();
            } catch (IllegalAccessException e) {
                return null;
            }
        }
        return null; // not found anywhere
    }

    /// Reflection helper to get a static field value from a named class. Returns defaultValue on failure.
    @SuppressWarnings("SameParameterValue")
    static <T> T getStaticField(String className, String fieldName, Class<T> fieldType, T defaultValue) {
        try {
            Class<?> klass = Class.forName(className);
            Field field = klass.getDeclaredField(fieldName);
            field.setAccessible(true);
            Object value = field.get(null);
            return fieldType.cast(value);
        } catch (ClassNotFoundException | NoSuchFieldException | IllegalAccessException ignored) {
            return defaultValue;
        }
    }

    /// Set the API-invoked enable/disable state.
    @SuppressWarnings("BooleanMethodIsAlwaysInverted")
    static boolean setApiRequestedState(ApiRequestedState state) {
        synchronized (sidekickLock) {
            // The API can run only if it hasn't initialized yet:
            if (isInitialized) {
                return false;
            }
            apiRequestedState = state;
            return true;
        }
    }

    /// API to register an object serializer.
    <T> void registerSerializer(@NonNull T sample, @NonNull String format, @NonNull Sk.Serializer<T> serializer) {
        synchronized(sidekickLock) {
            @SuppressWarnings("unchecked") // Valid cast from sample.getClass() to Class<? extends T>
            Class<? extends T> klass = (Class<? extends T>) sample.getClass();
            if (!serializersMap.containsKey(klass)) {
                Object[] prototypeOutput;
                // Call the user's serializer to generate a sample object that we'll use for type
                // information. We may be calling from @OnCreate and really don't want to crash
                // as that would cause an endless cycle of reboots:
                try {
                    prototypeOutput = serializer.serialize(sample);
                } catch (Exception e) {
                    logE("registerSerializer(): %s serializer crashed with exception: %s",
                            klass.getName(), e.getMessage());
                    return; // ===> Fail without registering the serializer
                }
                int identifier = serializersMap.size();
                SerializerInfo<?> serializerInfo
                        = new SerializerInfo<>(klass, identifier, serializer, prototypeOutput, format);
                serializersMap.put(klass, serializerInfo);
                serializersList.add(serializerInfo);
            }
        }
    }

    /// API to set the list of samplers to be sampled and recorded into captures.
    void setSamplers(String... ids) {
        synchronized(sidekickLock) {
            userSetSamplers = ids;
            Realtime.forceActiveSamplerUpdate();
        }
    }

    /// API to set the retention period for automatic Sidekick capture data, in days.
    boolean setRetentionDays(int days) {
        synchronized (sidekickLock) {
            // The API can run only if it hasn't initialized yet:
            if (isInitialized) {
                return false;
            }
            retentionDays = Math.max(days, 1);
            return true;
        }
    }

    /// API for the user to register issue codes that they'd like to suppress.
    void suppressIssues(int... issueCodes) {
        synchronized(sidekickLock) {
            for (int issueCode: issueCodes) {
                suppressedIssues.add(issueCode);
            }
        }
    }

    /// API to register a thread with the thread registry. NOTE: This can't take a thread as an
    /// argument because we can only query the Linux TID from the current thread.
    void beginThread(String threadName) {
        synchronized(sidekickLock) {
            Thread thread = Thread.currentThread();
            ThreadRegister register = new ThreadRegister(android.os.Process.myTid(), threadName);
            threadRegistry.put(thread, register);
            if (Capture.instance != null) {
                Capture.instance.registerThreadTransition(thread, register, true);
            }
        }
    }

    /// API to unregister a thread from the thread registry.
    void endThread() {
        synchronized(sidekickLock) {
            Thread thread = Thread.currentThread();
            ThreadRegister register = threadRegistry.get(thread);
            if (register != null) {
                if (Capture.instance != null) {
                    Capture.instance.registerThreadTransition(thread, register, false);
                }
                threadRegistry.remove(thread);
            }
        }
    }

    /// Private API to set the capture's file name.
    void setCaptureName(String name) {
        // Verify that the name ends in ".sidekick":
        if (!name.endsWith(".sidekick")) {
            name += ".sidekick";
        }
        captureName = name;
    }

    /// Get today's calendar date as a string in "MM-dd" format.
    static String dateToday() {
        Calendar calendar = Calendar.getInstance();
        int month = calendar.get(Calendar.MONTH) + 1; // Calendar.MONTH is zero-based
        int day = calendar.get(Calendar.DAY_OF_MONTH);
        return String.format(Locale.US, "%02d-%02d", month, day);
    }

    /// Save persisted property state.
    void saveProperties() {
        assert(Thread.holdsLock(sidekickLock));
        Properties props = new Properties();
        props.setProperty("nextBootEnabled", String.valueOf(nextBootEnabled));
        props.setProperty("appBuildTime", appBuildTime);
        props.setProperty("buildRuns", String.valueOf(buildRuns));
        props.setProperty("matchesToday", String.valueOf(matchesToday));
        props.setProperty("dateToday", dateToday());
        props.setProperty("epochCaptureCount", String.valueOf(epochCaptureCount));

        try (FileOutputStream out = new FileOutputStream(SUBDIRECTORY + "/sidekick.properties")) {
            props.store(out, "Sidekick State");
        } catch (IOException ignored) {
            logE("Couldn't save properties");
        }
    }

    /// Load persisted property state.
    void loadProperties() {
        assert(Thread.holdsLock(sidekickLock));
        // Load all our persisted state from the last boot (if it exists):
        String lastAppBuildTime = "";
        Properties props = new Properties();
        try (FileInputStream in = new FileInputStream(SUBDIRECTORY + "/sidekick.properties")) {
            props.load(in);
            nextBootEnabled = Boolean.parseBoolean(props.getProperty("nextBootEnabled", "true"));
            isEnabled = nextBootEnabled;
            buildRuns = Integer.parseInt(props.getProperty("buildRuns", "0"));
            matchesToday = Integer.parseInt(props.getProperty("matchesToday", "0"));
            epochCaptureCount = Integer.parseInt(props.getProperty("epochCaptureCount", "0"));
            lastAppBuildTime = props.getProperty("appBuildTime", "");
        } catch (IOException ignored) {}

        // Determine the build time from the app's BuildConfig file:
        //    public static final boolean DEBUG = Boolean.parseBoolean("true")
        //    public static final String LIBRARY_PACKAGE_NAME = "com.qualcomm.ftcrobotcontroller"
        //    public static final String BUILD_TYPE = "debug"
        //    public static final String APP_BUILD_TIME = "2026-02-04T19:00:19.296-0800"
        //
        // If the app's build time has changed, reset the run number:
        appBuildTime = getStaticField("com.qualcomm.ftcrobotcontroller.BuildConfig",
                "APP_BUILD_TIME", String.class, "");
        if (!lastAppBuildTime.equals(appBuildTime)) {
            buildRuns = 0;
        }

        // If today is no longer today, restart the match count:
        if (!dateToday().equals(props.getProperty("dateToday", ""))) {
            matchesToday = 0;
        }
    }

    /// Increment the number of matches played today.
    int incrementMatchCount() {
        synchronized(sidekickLock) {
            matchesToday++;
            saveProperties();
            return matchesToday;
        }
    }

    /// Increment the number of captures done with an epoch timestamp.
    int incrementEpochCaptureCount() {
        synchronized(sidekickLock) {
            epochCaptureCount++;
            saveProperties();
            return epochCaptureCount;
        }
    }

    /// Register a listener so that we can hook opMode notifications. This is the second method
    /// the system calls, after onCreate.
    @OnCreate public static void onCreate(Context context) {
        logI(">>> onCreate #1");
        synchronized(sidekickLock) {
            instance.loadProperties();

            // If Sk.enable()/disable() has been called, that overrides our saved enable setting:
            if (apiRequestedState != ApiRequestedState.NOT_CALLED) {
                isEnabled = (apiRequestedState == ApiRequestedState.ENABLED);
                // Save the API preference for the next boot, too:
                if (isEnabled != nextBootEnabled) {
                    nextBootEnabled = isEnabled;
                    instance.saveProperties();
                }
            }

            // If Sidekick isn't enabled, don't do anything else!
            if (!isEnabled)
                return; // ====>

            // On every boot, ensure that the Sidekick subdirectory exists and is clean:
            FileWorker.cleanupCaptureSubdirectory();

            try {
                instance.server.start();
            } catch (IOException e) {
                // I hit this error after a spontaneous connection loss. FTC Dashboard's
                // connection worked, but not Sidekick's websocket connection, as a result of
                // this problem. Should retry multiple times? Need more data.
                logE("Couldn't start server, exception: " + e.getMessage());
            }

            // Now that we have the context, prepare our builder:
            instance.proxyBuilder = new ProxyBuilder(context);

            // Start the worker threads:
            instance.fileWorker = new FileWorker(instance.proxyBuilder);
            instance.sampleWorker = new SampleWorker();
            instance.gamepadWorker = new GamepadWorker();
            isInitialized = true;
        }
    }

    /// Initialize Sidekick. This is the first method to be called at startup.
    @OnCreateEventLoop @SuppressWarnings("unused") public static void onCreateEventLoop(Context context, FtcEventLoop eventLoop) {
        logI(">>> onCreateEventLoop #2");

        // Register listeners for opMode notifications that come back to this Sidekick class:
        eventLoop.getOpModeManager().registerListener(instance);

        // Remember the OpModeManager for later:
        instance.eventLoop = eventLoop;
    }

    /// Register a special opMode to provide a UI means of enabling or disabling Sidekick on
    /// the next boot. This is the third notification method that the system calls on boot,
    /// after onCreateEventLoop.
    @OpModeRegistrar @SuppressWarnings("unused") public static void registerOpMode(OpModeManager manager) {
        // Don't enable the UI if the user has already called enable() or disable():
        if (apiRequestedState != ApiRequestedState.NOT_CALLED)
            return; // ====>

        manager.register(
                new OpModeMeta.Builder()
                        .setName("Enable/Disable Sidekick")
                        .setFlavor(OpModeMeta.Flavor.TELEOP)
                        .setSource(OpModeMeta.Source.EXTERNAL_LIBRARY)
                        .setGroup("Utility")
                        .build(),
                new LinearOpMode() {
                    @Override
                    public void runOpMode() {
                        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);
                        String enabled = "<span style='background: #206040'>enabled</span>";
                        String disabled = "<span style='background: #823232'>disabled</span>";
                        String currentState = isEnabled ? enabled : disabled;
                        String nextState = nextBootEnabled ? enabled : disabled;
                        String toggleState = nextBootEnabled ? "disabled" : "enabled";

                        String message = "<h2>Sidekick Setting</h2>" + "Sidekick is currently " +
                            currentState;
                        if (isEnabled != nextBootEnabled) {
                            message += ", but will be " + nextState + " on the next restart";
                        }
                        message += ".\n\nPress ▶ to toggle it to " + toggleState + " on the next " +
                                "restart, or ■ to leave it as is.";

                        telemetry.addLine(message);
                        telemetry.update();

                        waitForStart();
                        if (!isStopRequested()) {
                            // The user pressed start, so toggle the state:
                            nextBootEnabled = !nextBootEnabled;
                            instance.saveProperties();

                            telemetry.addLine("Sidekick will be " + toggleState + " on the next boot.");
                            telemetry.update();
                            while (!isStopRequested()) {
                                sleep(25);
                            }
                        }
                    }
                });
    }

    /// Initialization hook for the emulator; it's dynamically called via reflection.
    @SuppressWarnings("unused")
    public static Sidekick emulatorInitialization(BiFunction<Integer, Object, Object> callback, Context context, FtcEventLoop eventLoop) {
        onCreate(context);
        onCreateEventLoop(context, eventLoop);
        instance.emulatorCallback = callback;
        return instance;
    }

    /// One-time initialization we do in preparation for the first opMode.
    void oneTimeOpModeInitialization() {
        // Register default serializers:
        registerSerializer(
                // Record canonically in inches and radians; app will convert to preferred units:
                new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.RADIANS, 0),
                "x=in, y=in, heading=rad",
                x -> new Double[] {
                        x.getX(DistanceUnit.INCH),
                        x.getY(DistanceUnit.INCH),
                        x.getHeading(AngleUnit.RADIANS)
                });
        registerSerializer(
                // Record canonically in inches and radians; app will convert to preferred units:
                new Position(DistanceUnit.INCH, 0, 0, 0, 0),
                "x=in, y=in, z=in",
                x -> new Double[] {
                        DistanceUnit.INCH.fromUnit(x.unit, x.x),
                        DistanceUnit.INCH.fromUnit(x.unit, x.y),
                        DistanceUnit.INCH.fromUnit(x.unit, x.z),
                });
        registerSerializer(
                // Record canonically in degrees and radians; app will convert to preferred units:
                new YawPitchRollAngles(AngleUnit.RADIANS, 0, 0, 0, 0),
                "yaw=rad, pitch=rad, roll=rad",
                x -> new Double[] {
                        x.getYaw(AngleUnit.RADIANS),
                        x.getPitch(AngleUnit.RADIANS),
                        x.getRoll(AngleUnit.RADIANS)
                });
        registerSerializer(
                new Pose3D(new Position(DistanceUnit.INCH, 0, 0, 0, 0),
                           new YawPitchRollAngles(AngleUnit.RADIANS, 0, 0, 0, 0)),
                "x=in, y=in, z=in, yaw=rad, pitch=rad, roll=rad",
                x -> new Object[] {
                        DistanceUnit.INCH.fromUnit(x.getPosition().unit, x.getPosition().x),
                        DistanceUnit.INCH.fromUnit(x.getPosition().unit, x.getPosition().y),
                        DistanceUnit.INCH.fromUnit(x.getPosition().unit, x.getPosition().z),
                        x.getOrientation().getYaw(AngleUnit.RADIANS),
                        x.getOrientation().getPitch(AngleUnit.RADIANS),
                        x.getOrientation().getRoll(AngleUnit.RADIANS)
                });
        registerSerializer(
                Quaternion.identityQuaternion(),
                "w=, x=, y=, z=",
                x -> new Float[] {
                        x.w, x.x, x.y, x.z
                });

        JSONObject emptyJson = new JSONObject();
        LLStatus llStatus = instantiateObject(LLStatus.class, JSONObject.class, emptyJson);
        if (llStatus != null) {
            registerSerializer(
                    llStatus,
                    "name=, cpu=%, fps=, ram=%, temp=C, pipelineType=",
                    x -> new Object[] {
                            x.getName(),
                            x.getCpu(),
                            x.getFps(),
                            x.getRam(),
                            x.getTemp(),
                            x.getPipelineType(),
                    });
        }
        LLResult llResult = instantiateObject(LLResult.class, JSONObject.class, emptyJson);
        if (llResult != null) {
            registerSerializer(
                    llResult,
                    "valid=, staleness=ms, parseLatency=ms, tx=deg, ty=deg, txnc=deg, tync=deg, " +
                            "ta=%, focusMetric=, botpose=, botpose_MT2=, stddevMt1=, stddevMt2=, " +
                            "botposeTagCount=, botposeSpan=m, botposeAvgDist=m, botposeAvgArea=, " +
                            "captureLatency=ms, targetingLatency=ms, timestamp=, pythonOutput=, " +
                            "barcodeResults.size()=, classifierResults.size()=, " +
                            "detectorResults.size()=, fiducialResults.size()=, colorResults.size()=",
                    // We serialize only the sizes of the lists here because Sidekick doesn't deal
                    // well with encoding arrays within an object.
                    x -> new Object[] {
                            x.isValid(),
                            x.getStaleness(),
                            x.getParseLatency(),
                            x.getTx(),
                            x.getTy(),
                            x.getTxNC(),
                            x.getTyNC(),
                            x.getTa(),
                            x.getFocusMetric(),
                            x.getBotpose(),
                            x.getBotpose_MT2(),
                            x.getStddevMt1(),
                            x.getStddevMt2(),
                            x.getBotposeTagCount(),
                            x.getBotposeSpan(),
                            x.getBotposeAvgDist(),
                            x.getBotposeAvgArea(),
                            x.getCaptureLatency(),
                            x.getTargetingLatency(),
                            x.getTimestamp(),
                            x.getPythonOutput(),
                            x.getBarcodeResults().size(),
                            x.getClassifierResults().size(),
                            x.getDetectorResults().size(),
                            x.getFiducialResults().size(),
                            x.getColorResults().size()
                    });
            }
        LLResultTypes.FiducialResult fiducial = instantiateObject(
                LLResultTypes.FiducialResult.class, JSONObject.class, emptyJson);
        if (fiducial != null) {
            registerSerializer(
                    fiducial,
                    "fiducialId=, family=, skew=, cameraPoseTargetSpace=, " +
                            "robotPoseFieldSpace=, robotPoseTargetSpace=, targetPoseCameraSpace=, " +
                            "targetPoseRobotSpace=, ta=%, txp=pixels, typ=pixels, tx=deg, ty=deg, " +
                            "tx_nocross=deg, ty_nocross=deg",
                    x -> new Object[]{
                            x.getFiducialId(),
                            x.getFamily(),
                            x.getSkew(),
                            x.getCameraPoseTargetSpace(),
                            x.getRobotPoseFieldSpace(),
                            x.getRobotPoseTargetSpace(),
                            x.getTargetPoseCameraSpace(),
                            x.getTargetPoseRobotSpace(),
                            x.getTargetArea(),
                            x.getTargetXPixels(),
                            x.getTargetYPixels(),
                            x.getTargetXDegrees(),
                            x.getTargetYDegrees(),
                            x.getTargetXDegreesNoCrosshair(),
                            x.getTargetYDegreesNoCrosshair()
                    });
        }
        LLResultTypes.BarcodeResult barcode = instantiateObject(
                LLResultTypes.BarcodeResult.class, JSONObject.class, emptyJson);
        if (barcode != null) {
            registerSerializer(
                    barcode,
                    "family=, data=, txp=pixels, typ=pixels, tx=deg, ty=deg, " +
                            "tx_nocross=, ty_nocross=, ta=",
                    x -> new Object[]{
                            x.getFamily(),
                            x.getData(),
                            x.getTargetXPixels(),
                            x.getTargetYPixels(),
                            x.getTargetXDegrees(),
                            x.getTargetYDegrees(),
                            x.getTargetXDegreesNoCrosshair(),
                            x.getTargetYDegreesNoCrosshair(),
                            x.getTargetArea()
                    });
        }
        LLResultTypes.ClassifierResult classifier = instantiateObject(
                LLResultTypes.ClassifierResult.class, JSONObject.class, emptyJson);
        if (classifier != null) {
            registerSerializer(
                    classifier,
                    "className=, classId=, confidence=",
                    x -> new Object[]{
                            x.getClassName(),
                            x.getClassId(),
                            x.getConfidence(),
                    });
        }
        LLResultTypes.DetectorResult detector = instantiateObject(
                LLResultTypes.DetectorResult.class, JSONObject.class, emptyJson);
        if (detector != null) {
            registerSerializer(
                    detector,
                    "className=, classId=, confidence=, ta=%, txp=pixels, typ=pixels, " +
                    "tx=deg, ty=deg, tx_nocross=deg, ty_nocross=deg",
                    x -> new Object[]{
                            x.getClassName(),
                            x.getClassId(),
                            x.getConfidence(),
                            x.getTargetArea(),
                            x.getTargetXPixels(),
                            x.getTargetYPixels(),
                            x.getTargetXDegrees(),
                            x.getTargetYDegrees(),
                            x.getTargetXDegreesNoCrosshair(),
                            x.getTargetYDegreesNoCrosshair()
                    });
        }
        LLResultTypes.ColorResult color = instantiateObject(
                LLResultTypes.ColorResult.class, JSONObject.class, emptyJson);
        if (color != null) {
            registerSerializer(
                    color,
                    "ta=%, txp=pixels, typ=pixels, " +
                            "tx=deg, ty=deg, tx_nocross=deg, ty_nocross=deg",
                    x -> new Object[]{
                            x.getTargetArea(),
                            x.getTargetXPixels(),
                            x.getTargetYPixels(),
                            x.getTargetXDegrees(),
                            x.getTargetYDegrees(),
                            x.getTargetXDegreesNoCrosshair(),
                            x.getTargetYDegreesNoCrosshair()
                    });
        }
    }

    /// Callback courtesy of [OpModeManagerNotifier.Notifications]: the user likely just pressed
    /// Init on their chosen opMode.
    @Override public void onOpModePreInit(OpMode opMode) {
        assert(isEnabled);
        Capture capture = null; // Capture if running a user opMode; null otherwise
        HardwareMap originalHardwareMap = opMode.hardwareMap;
        synchronized(sidekickLock) {
            if (expectedNotification != OpModeNotification.PRE_INIT) {
                logE("onOpModePreInit() called when expecting %s", expectedNotification);
                return; // ====>
            }
            expectedNotification = OpModeNotification.PRE_START; // Next expected notification

            // Ignore notifications about the default opMode:
            isDefaultOpMode = (opMode instanceof OpModeManagerImpl.DefaultOpMode);
            if (!isDefaultOpMode) {
                // Increment the run number and save the updated properties:
                buildRuns++;
                saveProperties();

                // Now do some deferred one-time initialization when starting the first opMode:
                if (!oneTimeOpModeInitializationDone) {
                    oneTimeOpModeInitialization();
                }
                oneTimeOpModeInitializationDone = true;

                // Before wrapping any objects, ensure that priming is complete:
                try {
                    primingDoneSignal.await();
                } catch (InterruptedException ignored) {}

                // Create the capture:
                capture = new Capture(instance, opMode, eventLoop.getOpModeManager());
            }
        }

        // Now that we're no longer holding the Sidekick lock, notify the worker threads:
        sampleWorker.initializeNewOpMode(originalHardwareMap, capture);
        gamepadWorker.initializeNewOpMode(eventLoop, capture);
    }

    /// Callback courtesy of [OpModeManagerNotifier.Notifications]: the user has just pressed
    /// Start on the active opMode.
    @Override public void onOpModePreStart(OpMode opMode) {
        assert(isEnabled);
        synchronized(sidekickLock) {
            if (expectedNotification != OpModeNotification.PRE_START) {
                return; // ====>
            }
            expectedNotification = OpModeNotification.POST_STOP; // Next expected notification

            if ((!isDefaultOpMode) && (isEnabled)) {
                // Mark the start time for this capture:
                Capture.instance.markStartTime();
            }
        }
    }

    /// Callback courtesy of [OpModeManagerNotifier.Notifications]: the opMode is done, likely
    /// because the user has pressed Stop.
    @Override public void onOpModePostStop(OpMode opMode) {
        assert(isEnabled);
        synchronized(sidekickLock) {
            // The system sometimes calls onOpModePostStop() multiple times; we only act on the
            // first call and ignore the others:
            if (expectedNotification == OpModeNotification.PRE_INIT) {
                return; // ====>
            }
            expectedNotification = OpModeNotification.PRE_INIT; // Next expected notification

            if (!isDefaultOpMode) {
                Capture.instance.endCapture(Capture.LOGCAT_OP_MODE_STOP);
            }
        }
    }
}
