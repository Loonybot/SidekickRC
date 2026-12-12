/// Sidekick capture logic.
///
/// Copyright James Goossen.
package com.loonybot.sidekick;

import static java.lang.System.nanoTime;

import android.os.StatFs;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;

import com.google.blocks.ftcrobotcontroller.runtime.BlocksOpMode;
import com.qualcomm.ftccommon.FtcEventLoopHandler;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxAnalogInputController;
import com.qualcomm.hardware.lynx.LynxController;
import com.qualcomm.hardware.lynx.LynxDcMotorController;
import com.qualcomm.hardware.lynx.LynxDigitalChannelController;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.commands.core.LynxGetBulkInputDataResponse;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.AnalogInputController;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorController;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorImpl;
import com.qualcomm.robotcore.hardware.DcMotorImplEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.DigitalChannelController;
import com.qualcomm.robotcore.hardware.DigitalChannelImpl;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.I2cDevice;
import com.qualcomm.robotcore.hardware.I2cDeviceSynch;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.LED;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.OpticalDistanceSensor;
import com.qualcomm.robotcore.hardware.PWMOutput;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoController;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.hardware.TouchSensorMultiplexer;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.configuration.LynxConstants;
import com.qualcomm.robotcore.hardware.configuration.annotations.AnalogSensorType;
import com.qualcomm.robotcore.hardware.configuration.annotations.DigitalIoDeviceType;
import com.qualcomm.robotcore.hardware.configuration.annotations.I2cDeviceType;
import com.qualcomm.robotcore.hardware.configuration.annotations.ServoType;
import com.qualcomm.robotcore.robocol.RobocolParsable;
import com.qualcomm.robotcore.util.SerialNumber;
import com.qualcomm.robotcore.util.ThreadPool;

import org.firstinspires.ftc.robotcore.external.Func;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.internal.opmode.TelemetryImpl;
import org.firstinspires.ftc.robotcore.internal.opmode.TelemetryInternal;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.inspection.InspectionState;
import org.json.JSONObject;

import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.PrintWriter;
import java.io.RandomAccessFile;
import java.io.StringWriter;
import java.lang.annotation.Annotation;
import java.lang.annotation.Repeatable;
import java.lang.reflect.Array;
import java.lang.reflect.Field;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;
import java.lang.reflect.Modifier;
import java.lang.reflect.ParameterizedType;
import java.lang.reflect.Type;
import java.net.InetAddress;
import java.nio.ByteBuffer;
import java.nio.CharBuffer;
import java.nio.IntBuffer;
import java.nio.channels.FileChannel;
import java.nio.charset.Charset;
import java.nio.charset.CharsetEncoder;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Date;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedList;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.Consumer;

/// The sidekick file is created almost entirely by continuous in-order appending. However, when
/// reading the file, parts of it have to be processed out-of-order from the writes. Sections are
/// partitions of the file that are indexed in the file header for this purpose.
@SuppressWarnings({"unused"})
class Section {
    // Constants describing the various sections. They won't be recorded in this order,
    // but *will* be uploaded in this order.
    static final byte METADATA           =  0; // String tokens, dynamic descriptors, manifest, etc.
    static final byte ARCHIVE            =  1; // Archive records, usually the biggest section
    static final byte LOGCAT             =  2; // Logcat section, if any
    static final byte RESERVED5          =  3;
    static final byte RESERVED4          =  4;
    static final byte RESERVED3          =  5;
    static final byte RESERVED2          =  6;
    static final byte RESERVED1          =  7;
    // ---------------------------------------
    static final byte COUNT              =  8; // Reserve for this many sections in file header

    // Actual section record:
    int offset; // Offset from file start to the section, in bytes
    int size; // Size of the section, in bytes

    Section(int offset, int size) {
        this.offset = offset;
        this.size = size;
    }
}

/// Structure for the capture's header information.
class Header {
    final static int SIZE = 256; // Byte size of the file header

    // Raw contents:
    byte[] bytes = new byte[SIZE]; /// Raw byte contents of the header
    int magic; /// Unique signature for all Sidekick files; value is [Signature#FILE_HEADER]
    long libraryVersion; /// Library version number that created this file
    long requiredAppVersion; /// Minimum app version required to read this file
    boolean majorError; /// True if there was a major error and the file can't be loaded
    long startUnixTimeMs; /// Unix time when the capture started, in milliseconds
    Section[] sections = new Section[Section.COUNT]; /// Sections of the file
    // Byte total: 28+8*8=92

    /// Read the header sections, for purposes of transmitting to the PC. Returns null if invalid.
    /// Could have been a constructor but needs to return failure.
    static Header read(File file) {
        Header header = new Header();
        try (RandomAccessFile randomAccessFile = new RandomAccessFile(file, "r")) {
            randomAccessFile.readFully(header.bytes, 0, SIZE);
        } catch (IOException e) {
            Sidekick.logE("Couldn't read header for capture " + file.getAbsolutePath());
            return null;
        }
        ByteBuffer buffer = ByteBuffer.wrap(header.bytes);
        header.magic = buffer.getInt();
        header.libraryVersion = buffer.getLong();
        header.requiredAppVersion = buffer.getLong();
        header.majorError = buffer.getInt() != 0;
        header.startUnixTimeMs = buffer.getLong();
        for (int i = 0; i < Section.COUNT; i++) {
            header.sections[i] = new Section(buffer.getInt(), buffer.getInt());
        }
        return (header.magic == Signature.FILE_HEADER) ? header : null;
    }

    /// Create the capture header that will go at the beginning of the file.
    static ByteBuffer create(boolean majorError, long startUnixTimeMs, Section[] sections) {
        ByteBuffer buffer = ByteBuffer.allocate(Header.SIZE);
        buffer.putInt(Signature.FILE_HEADER);
        buffer.putLong(Capture.LIBRARY_VERSION);
        buffer.putLong(Capture.FILE_MIN_APP_VERSION);
        buffer.putInt(majorError ? 1 : 0);
        buffer.putLong(startUnixTimeMs);
        for (Section section: sections) {
            buffer.putInt(section.offset);
            buffer.putInt(section.size);
        }
        // Pad the buffer with zeroes until it's full:
        for (int i = buffer.position(); i < Header.SIZE; i++) {
            buffer.put((byte) 0);
        }
        buffer.flip();
        return buffer;
    }
}

/// Signatures demarcate various parts of the file for additional file integrity validation.
/// Their values are chosen randomly.
class Signature {
    static final int FILE_HEADER            = 0x0BAD6005; // "BadGoos"
    static final int ARCHIVE_RECORDS        = 0xA3F7C2D8;
    static final int LOGCAT                 = 0x2E9F3D7A;
    static final int MANIFEST               = 0x7A3D9F2E;
    static final int STRING_TOKENS          = 0xF7A9B2E1;
    static final int DYNAMIC_DESCRIPTORS    = 0x5E4F3A9B;
    static final int DEVICE_DESCRIPTORS     = 0x9B3A4F5E;
    static final int THREAD_DESCRIPTORS     = 0x1A2B3C4D;
    static final int SERIALIZER_DESCRIPTORS = 0x4D3C2B1A;
    static final int SAMPLER_DESCRIPTORS    = 0xDEADBEEF;
    static final int CONFIGURATION          = 0xC0FFEE00;
}

/// Every serialized argument and return value has a parameter type to represent how it is
/// encoded. A parameter can have multiple types associated with it, as with ARRAY_PREFIX
/// and BEGIN_OBJECT/END_OBJECT which are compound formats.
class ParamType {
    static final byte VOID = 'v'; // For return values only
    static final byte ARRAY_PREFIX = 'a'; // Prefix denoting an array; the array type immediately follows
    static final byte LIST_PREFIX = 'l'; // Prefix denoting a list; the list type immediately follows
    static final byte BEGIN_OBJECT = '<'; // Begin bracket for a serialized object; the serializer index immediately follows
    static final byte END_OBJECT = '>'; // End bracket for serialized objects
    static final byte OBJECT_TO_STRING = 't'; // For unrecognized object types, use toString()
    static final byte STRING = 's'; // Inline string
    static final byte STRING_NO_QUOTES = 'S'; // Inline string without quotes
    static final byte INTEGER = 'i'; // Signed 32-bit integer
    static final byte FLOAT = 'f'; // 32-bit float
    static final byte BOOLEAN = 'b'; // 1 byte for booleans
    static final byte ENUM = 'e'; // Tokenized enum string
}

/// IDs of reserved archive record types.
@SuppressWarnings({"unused"})
class RecordId {
    // Records without timestamps:
    static final int CHANGE_THREAD                         = 1; /// Record to denote thread changes
    static final int NOP4                                  = 2; /// No-op record with 4 bytes of data
    static final int BEGIN_BONUS                           = 3;
    static final int END_BONUS                             = 4;

    // All other records have timestamps:
    static final int END_ARCHIVE                           = 10;
    static final int TELEMETRY_SET_CAPTION                 = 11;
    static final int TELEMETRY_SET_RETAINED                = 12;
    static final int TELEMETRY_REMOVE_ITEM                 = 13;
    static final int TELEMETRY_CLEAR                       = 14;
    static final int TELEMETRY_CLEAR_ALL                   = 15;
    static final int TELEMETRY_SPEAK                       = 16;
    static final int TELEMETRY_UPDATE                      = 17;
    static final int TELEMETRY_ADD_LINE                    = 18;
    static final int TELEMETRY_REMOVE_LINE                 = 19;
    static final int TELEMETRY_SET_AUTO_CLEAR              = 20;
    static final int TELEMETRY_SET_ITEM_SEPARATOR          = 21;
    static final int TELEMETRY_SET_CAPTION_VALUE_SEPARATOR = 22;
    static final int TELEMETRY_SET_DISPLAY_FORMAT          = 23;
    static final int TELEMETRY_SET_MS_TRANSMISSION_INTERVAL= 24;
    static final int LOG_SET_CAPACITY                      = 25;
    static final int LOG_SET_DISPLAY_ORDER                 = 26;
    static final int LOG_ADD_STRING                        = 27;
    static final int LOG_CLEAR                             = 28;
    static final int GAMEPAD1_DATA                         = 29;
    static final int GAMEPAD2_DATA                         = 30;
    static final int GRAPHICS                              = 31;
    static final int NOTE_STRING                           = 32;
    static final int LOOP                                  = 33;
    static final int SAMPLER_VALUES                        = 34;
    static final int MODULE0_BULK_DATA                     = 35;
    static final int MODULE1_BULK_DATA                     = 36;
    static final int MODULE2_BULK_DATA                     = 37;
    static final int MODULE3_BULK_DATA                     = 38;
    static final int PINPOINT_BULK_DATA                    = 39;
    static final int UNHANDLED_EXCEPTION                   = 40;
    static final int GLOBAL_MESSAGE                        = 41;
    static final int CREATE_STOPWATCH                      = 42;
    static final int STOPWATCH_START                       = 43;
    static final int STOPWATCH_STOP                        = 44;
    static final int BEGIN_NO_MOVEMENT                     = 45;
    static final int END_NO_MOVEMENT                       = 46;
    static final int ROBOT_POSE                            = 47;
    static final int CAMERA_INFORMATION                    = 48;
    static final int HEARTBEAT                             = 49;

    // Meta data:
    static final int FIRST_DYNAMIC = 100; // First dynamic record ID
    static final int LAST_DYNAMIC = 0xffff; // Max unsigned short
}

/// Identifier of the varargs record type. These are added to [Capture.DynamicDescriptor#recordId].
class VarargsType {
    static final byte NOTE = 0; /// [Sk#note]
    static final byte ALERT = 1; /// [Sk#alert]
    static final byte REQUIRE = 2; /// [Sk#require]
    static final byte LOG_ADD = 3; /// [Telemetry.Log#add]
    static final byte TELEMETRY_ADD_DATA = 4; /// [Telemetry#addData]
    static final byte TELEMETRY_SET_VALUE = 5; /// [Telemetry.Item#setValue]
    // --------------------------
    static final byte COUNT = 6;
}

/// Flags combined with [VarargsType].
@SuppressWarnings("unused")
class VarargsFlags {
    static final byte ADD_DATA_WITH_FORMAT       = (byte) 0x80; // TELEMETRY_ADD_DATA record has a format string field
    static final byte ADD_DATA_WITH_LINE_ID      = 0x40; // TELEMETRY_ADD_DATA has a line ID parent field
    static final byte ADD_DATA_COUNT_MASK        = 0xf;  // Maximum of 15 args
    static final byte SET_VALUE_WITH_FORMAT      = (byte) 0x80; // TELEMETRY_SET_VALUE record has a format string field
    static final byte SET_VALUE_PRODUCER_UPDATE  = 0x40; // TELEMETRY_SET_VALUE generated by a consumer update
    static final byte SET_VALUE_COUNT_MASK       = 0xf;  // Maximum of 15 args
}

/// Canvas flags.
class CanvasFlags {
    static final int INFERRED = 0x1; // Canvas call is inferred from a Dashboard queue
}

/// Bus types.
enum BusType {
    I2C,
    MOTOR,
    SERVO,
    ANALOG,
    DIGITAL,
    OTHER // Can be presumed to be an ethernet device
}

/// Child identifiers.
enum ChildId {
    NONE,
    LL_RESULT, // LLResult
    LL_STATUS, // LLResult
    SERVO_CONTROLLER, // ServoController
}

/// Information about the Lynx module, for storing in the manifest.
class LynxJson {
    String name; // Name of the Lynx module
    int address; // Port address, for correlating to the configuration JSON
    String firmwareVersionString; // Firmware version string
    public LynxJson(String name, int address, String firmwareVersionString) {
        this.name = name;
        this.address = address;
        this.firmwareVersionString = firmwareVersionString;
    }
}

/// The manifest contains metadata describing the state of the capture and is saved in
/// JSON format in the capture file.
@SuppressWarnings({"unused"})
class ManifestJson {
    public String platform = "RC"; // "MRC" for Mobile Robot Controller
    public String sdkVersion = AppUtil.getSdkVersionString(); // "9.0.1"
    public String osVersion = LynxConstants.getControlHubOsVersion(); // "1.1.3"
    public int pid = android.os.Process.myPid(); // Linux process ID of the FTC app
    public String deviceModel = android.os.Build.MODEL; // Model of the Robot Controller
    public int availableProcessors = Runtime.getRuntime().availableProcessors(); // Count of CPU cores
    public long freeStorageSpace = new StatFs(Sidekick.SD_CARD_PATH).getAvailableBytes(); // Free space on the SD card, in bytes
    public boolean isBlocksOpMode; // True if recorded from BlocksOpMode
    public boolean isLinearOpMode; // True if LinearOpMode was used
    public boolean isCompliantRobotName; // True if the Robot Controller name is compliant
    public boolean usesCamera; // True using a Limelight, webcam or built-in camera
    public int[] suppressedIssues = new int[0]; // Array of issue codes to disable
    public LynxJson[] lynxes; // Lynx module information, indexed by LynxModuleInfo.id
    public int pinpointDeviceVersion; // GoBilda Pinpoint device version; 0 if not present
    public long initUnixTimeMs; // Unix time when Init was pressed, in milliseconds
    public long initNanoTime; // Nano time when Init was pressed
    public long startNanoTime; // Nano time when Start was pressed
    public long endNanoTime; // Nano time when Stop was pressed
    public String opModeName = ""; // "Group: Friendly name"
    public String opModeClass = ""; // "CompetitionTeleOp"
    public String buildTime = Sidekick.instance.appBuildTime; // "2026-02-04T19:00:19.296-0800"
    public int buildRuns = Sidekick.instance.buildRuns; // Count of op modes run on this build
    public boolean[] gamepadIsPs4 = new boolean[2]; // False if gamepad is Xbox-compatible, true if PS4
    public boolean isExcessive; // True if the accumulated capture size was truncated
    public int fieldCoordinateSpace; /// [FieldCoordinateSpace] preferred field coordinate space
    public String[] limelightPipelines = new String[10]; // Limelight pipeline descriptors
    public boolean usesPedroPathing = Sidekick.usesClass("com.pedropathing.api.Path");
}

/// Structure to describe a captured thread.
class ThreadDescriptor {
    int descriptorIndex; // Index into threadDescriptorList
    String name; // Thread name
    int priority; // Java thread priority
    int tid; // Linux TID, 0 if unknown
    boolean isNew; // True if the thread was created after the opMode started
    int jiffyStart; // Jiffy count at the start of the capture; -1 if unknown
    int jiffyDuration; // Jiffies consumed during the capture; -1 if unknown (e.g., we don't have the TID)

    ThreadDescriptor(int descriptorIndex, String name, int priority, int tid, boolean isNew) {
        this.descriptorIndex = descriptorIndex;
        this.name = name;
        this.priority = priority;
        this.tid = tid;
        this.isNew = isNew;
        this.jiffyStart = (isNew) ? 0 : -1;
        this.jiffyDuration = -1;
    }
}

/// We accumulate one instance of this class for every Lynx module used. Used to track its state.
class LynxModuleState {
    final Object bulkCachingLock; // Lynx module's lock for bulk caching
    LynxModule.BulkData lastBulkData; // Most recent bulk data
    LynxModule module; // SDK object
    int id;

    LynxModuleState(@NonNull Object bulkCachingLock) {
        this.bulkCachingLock = bulkCachingLock;
    }
}

/// One instance of this class is kept for every unique [HardwareDevice] class used and tracks
/// the wrapping data for serialization.
class DeviceClassInfo {
    int deviceId; /// Unique ID for this device class; index into [Capture#deviceClassArray]
    int maxInstances; // Maximum count of devices expected to use this class
    BusType busType; // Bus type for this device class
    Class<?> originalClass; // Original device class type
    List<String> deviceNames = new LinkedList<>(); // Names of instances of this class; index by instance ID
    List<HardwareDevice> proxyInstances = new LinkedList<>(); // Proxy instances for this class; index by instance ID
    HashMap<Method, Capture.DynamicDescriptor> descriptorMap = new HashMap<>(); // Dynamic method descriptors
    boolean isBulkReader; // True if this device is on a Lynx module that supports bulk reads
    boolean isPinpoint; /// True if the associated driver is [GoBildaPinpointDriver]
    boolean isLimelight; /// True if the associated driver is [Limelight3A]
}

/// Principal class responsible for creating the capture.
@SuppressWarnings({"ReassignedVariable", "ResultOfMethodCallIgnored"})
class Capture {
    /// Track state for the beginNoMovement/endNoMovement() APIs.
    static class NoMovement {
        int activeCount = 0; // Count of active no-movement brackets
        IMU imu; // IMU reference for no-movement bracket
        double rateTolerance; // Maximum rotation rate tolerance, degrees/s
        float maxRate; // Maximum rate seen so far, degrees/s

        // Return the current maximum rotation rate of all three dimensions.
        float getImuMaxRate() {
            if (imu == null) {
                return 0;
            } else {
                AngularVelocity velocity = imu.getRobotAngularVelocity(AngleUnit.DEGREES);
                return Math.max(Math.abs(velocity.xRotationRate),
                       Math.max(Math.abs(velocity.yRotationRate),
                                Math.abs(velocity.zRotationRate)));
            }
        }
    }

    /// Descriptor for dynamic device API records and varargs records like [Sk#note]. This is not
    /// a static class as it needs to refer to the Capture object for the likes of
    /// [Capture#putFloatObject] et al.
    class DynamicDescriptor {
        String methodName; // Name of the method, empty for data record descriptors
        int deviceId; /// IDs the associated device, index into [Capture#deviceClassArray], not used for data record descriptors
        ChildId childId = ChildId.NONE; // If not NONE, this method *is* a child class of the associated type
        ChildId wrapId; // If not NONE, this method *returns* a child class of the associated type
        int maxInstances; // Maximum number of instances associated with this record
        int recordLength; // Length, in bytes, of the arguments for each SDK call
        List<Consumer<Object>> paramPutters; // Consumers for serializing every argument
        Consumer<Object> resultPutter; // Consumer for serializing the return value
        int interceptorFlags; /// Flags indicating special handling by interceptor [Interceptor.Flags]
        LynxModuleState lynxState; // If a Lynx bulk reader, this is the associated state

        int recordId; /// Base 16-bit identifier of this record type ([RecordId] for fixed definition records)
        byte[] formatBuffer; /// Array of [ParamType]; the formats of the arguments (and return value, if present)
        int formatIndex; /// Current parsing index into [formatBuffer]

        /// Constructor for varargs calls such as [Sk#note], [Telemetry#addLine], etc.
        DynamicDescriptor(SchemaKey schemaKey, int argCount) {
            methodName = ""; // Not used for varargs records; this indicates the record's type
            maxInstances = VarargsType.COUNT; // Reserve a slot for each possible type of varargs record

            recordId = nextDynamicId;
            nextDynamicId += maxInstances;
            if (recordId > (RecordId.LAST_DYNAMIC + 1)) {
                majorError("Device ID overflow");
            }

            // Remember the representation of all the argument types:
            formatBuffer = schemaKey.format;

            // Create a 'putter' for every argument from the 'formatBuffer':
            paramPutters = new ArrayList<>(argCount);
            for (int i = 0; i < argCount; i++) {
                paramPutters.add(nextParamPutter()); // Updates recordLength and formatIndex
            }

            // Cache the resulting descriptor:
            varargsDescriptors.put(schemaKey, this);
            allocatedDescriptors.add(this);
        }

        /// Constructor for hand-coded wrappers.
        DynamicDescriptor(DeviceClassInfo classInfo, String method, SchemaKey schemaKey) {
            deviceId = classInfo.deviceId;
            maxInstances = classInfo.maxInstances;
            methodName = method;
            recordId = nextDynamicId;
            nextDynamicId += classInfo.maxInstances;
            if (recordId > (RecordId.LAST_DYNAMIC + 1)) {
                majorError("Device ID overflow");
            }
            formatBuffer = schemaKey.format;
            allocatedDescriptors.add(this);
            // No need to generate putters or cache the descriptor as the caller will handle that.
        }

        /// Constructor for device calls wrapped via Byte Buddy.
        DynamicDescriptor(Interceptor.Context context, Method method) {
            DeviceClassInfo classInfo = context.classInfo;
            deviceId = classInfo.deviceId;
            maxInstances = classInfo.maxInstances;
            childId = context.childId;
            methodName = method.getName();
            recordId = nextDynamicId;
            nextDynamicId += classInfo.maxInstances;
            if (recordId > (RecordId.LAST_DYNAMIC + 1)) {
                majorError("Device ID overflow");
            }

            // Combine the argument and return types into a single array of parameter types:
            Type[] parameterTypes = method.getGenericParameterTypes();
            int parameterCount = parameterTypes.length;
            Type[] allParameters = Arrays.copyOf(parameterTypes, parameterCount + 1);
            allParameters[parameterCount] = method.getGenericReturnType();

            // Encode a representation of all the argument types:
            SchemaKey argsKey = getSchemaKey(allParameters, true, 0);
            formatBuffer = argsKey.format;

            // Create a 'putter' for every argument plus the return value from the 'formatBuffer':
            paramPutters = new ArrayList<>(parameterCount);
            for (int i = 0; i < parameterCount; i++) {
                paramPutters.add(nextParamPutter()); // Updates recordLength and formatIndex
            }
            resultPutter = nextParamPutter();

            // Store the resulting descriptor:
            allocatedDescriptors.add(this);

            if ((context.classInfo.isBulkReader) && (BULK_READER_METHODS.contains(methodName))) {
                prepareForLynxBulkReads(context);
            } else if (context.classInfo.isPinpoint) {
                if (methodName.equals("setBulkReadScope")) {
                    pinpointSetBulkReadScope = true;
                }
                if (methodName.equals("update")) {
                    if (parameterCount == 0) {
                        /// [GoBildaPinpointDriver#update()] case:
                        interceptorFlags |= Interceptor.Flags.PINPOINT_BULK_READ;
                    } else {
                        /// [GoBildaPinpointDriver#update(GoBildaPinpointDriver.ReadData)] case:
                        interceptorFlags |= Interceptor.Flags.PINPOINT_STATUS_UPDATE;
                    }
                }
            }

            // If the method returns a class that we special-case, mark it as such:
            ChildId proxyId = childIds.get(method.getReturnType());
            if (proxyId != null) {
                interceptorFlags |= Interceptor.Flags.WRAP_CHILD;
                wrapId = proxyId;
            }
        }

        /// Setup for tracking Lynx module bulk reads incurred by the associated object.
        void prepareForLynxBulkReads(Interceptor.Context context) {
            // We need access to the LynxModule associated with the HardwareDevice object so that
            // we can grovel its bulk read data. We could parse the device's 'getConnectionInfo()'
            // string to attain the module address, and then compare that to each Lynx module's
            // 'getConnectionInfo' string (where we retrieve the modules via HardwareMap.getAll()).
            // However, it's faster and more straightforward to use Reflection to retrieve each
            // device's controller directly from the object.
            LynxController lynxController = null;
            Object deviceObject = context.originalObject;
            Class<?> deviceClass = deviceObject.getClass();

            if (AnalogInput.class.isAssignableFrom(deviceClass)) {
                AnalogInput analogInput = (AnalogInput) deviceObject;
                AnalogInputController analogInputController
                        = Sidekick.getInstanceField(analogInput, "controller", AnalogInputController.class);
                if (analogInputController != null) {
                    if (LynxAnalogInputController.class.isAssignableFrom(analogInputController.getClass())) {
                        lynxController = (LynxAnalogInputController) analogInputController;
                    }
                }
            } else if (DigitalChannelImpl.class.isAssignableFrom(deviceClass)) {
                DigitalChannelImpl digitalChannel = (DigitalChannelImpl) deviceObject;
                DigitalChannelController digitalChannelController
                        = Sidekick.getInstanceField(digitalChannel, "controller", DigitalChannelController.class);
                if (digitalChannelController != null) {
                    if (LynxDigitalChannelController.class.isAssignableFrom(digitalChannelController.getClass())) {
                        lynxController = (LynxDigitalChannelController) digitalChannelController;
                    }
                }
            } else if (DcMotorImpl.class.isAssignableFrom(deviceClass)) {
                DcMotorImpl dcMotor = (DcMotorImpl) deviceObject;
                DcMotorController dcMotorController = dcMotor.getController();
                if (dcMotorController != null) {
                    if (LynxDcMotorController.class.isAssignableFrom(dcMotorController.getClass())) {
                        lynxController = (LynxDcMotorController) dcMotorController;
                    }
                }
            }

            LynxModule lynxModule = Sidekick.getInstanceField(lynxController, "module", LynxModule.class);
            if (lynxModule == null) {
                minorError("Bulk read Lynx module");
                return; // ====>
            }

            lynxState = lynxModuleMap.get(lynxModule);
            if (lynxState != null) { // The error is already marked if 'lynxModuleMap' is incomplete
                interceptorFlags |= Interceptor.Flags.LYNX_BULK_READ;
            }
        }

        /// This is another argument consumer similar to [Capture#putIntegerObject], et al., except
        /// that it comes bundled with additional state to handle the complexity of serializing oan
        /// list or an array.
        class ListArrayPutter {
            static final int MAX_ARRAY_SIZE = 250; // The count fits into an unsigned byte

            Consumer<Object> paramPutter; // 'putter' for the type of the array's elements
            int argSize; // The byte size of an element of the array

            // Take a 'putter' for the array's elements.
            ListArrayPutter(Consumer<Object> paramPutter, int argSize) {
                this.paramPutter = paramPutter;
                this.argSize = argSize;
            }

            // Serialize an array by writing its size and then putting each element.
            void putArray(Object array) {
                int count = Math.min(Array.getLength(array), MAX_ARRAY_SIZE);
                chunk.put((byte) count); // This doesn't need to check chunkRemaining; already done
                for (int i = 0; i < count; i++) {
                    // To reduce fragmentation and also avoid the problem of count * argSize >
                    // CHUNK_SIZE, we check the space on every loop:
                    if ((chunkRemaining -= argSize) < 0) {
                        nextChunk();
                    }
                    paramPutter.accept(Array.get(array, i));
                }
            }

            // Serialize a list by writing its size and then putting each element.
            void putList(Object list) {
                int count = Math.min(((List<?>) list).size(), MAX_ARRAY_SIZE);
                chunk.put((byte) count); // This doesn't need to check chunkRemaining; already done
                for (int i = 0; i < count; i++) {
                    // To reduce fragmentation and also avoid the problem of count * argSize >
                    // CHUNK_SIZE, we check the space on every loop:
                    if ((chunkRemaining -= argSize) < 0) {
                        nextChunk();
                    }
                    paramPutter.accept(((List<?>) list).get(i));
                }
            }
        }

        /// This is another argument consumer similar to [Capture#putIntegerObject], et al., except
        /// that it comes bundled with additional state to handle the complexity of serializing a
        /// class object.
        class ObjectPutter {
            final Sidekick.SerializerInfo<?> serializerInfo;
            final List<Consumer<Object>> putters;

            /// Create the putters for the fields of an object.
            ObjectPutter(Sidekick.SerializerInfo<?> serializerInfo) {
                int argCount = serializerInfo.prototypeOutput.length;
                this.serializerInfo = serializerInfo;
                this.putters = new ArrayList<>(argCount);
                for (int i = 0; i < argCount; i++) {
                    putters.add(nextParamPutter());
                }
            }

            /// Serialize an object (as opposed to a primitive type).
            void putObject(Object arg) {
                byte isNonNull;
                Object[] values;

                // Records of the same type always have to be the same length, regardless of
                // where an object is null or not. So if an object is null, we fill it out
                // with fake values.
                if (arg == null) {
                    isNonNull = 0;
                    values = serializerInfo.prototypeOutput; // Fake values
                } else {
                    isNonNull = 1;
                    values = serializerInfo.serialize(arg);
                }
                chunk.put(isNonNull); // One byte to indicate whether it's null or not
                for (int i = 0; i < putters.size(); i++) {
                    putters.get(i).accept(values[i]);
                }
            }
        }

        /// Adds to [DynamicDescriptor#recordLength] on every invocation.
        Consumer<Object> nextParamPutter() {
            byte paramType = formatBuffer[formatIndex++];
            switch (paramType) {
                case ParamType.INTEGER: recordLength += 4; return Capture.this::putIntegerObject;
                case ParamType.FLOAT: recordLength += 4; return Capture.this::putFloatObject;
                case ParamType.BOOLEAN: recordLength += 1; return Capture.this::putBooleanObject;
                case ParamType.ENUM: recordLength += 2; return Capture.this::putEnumObject;
                case ParamType.OBJECT_TO_STRING: return Capture.this::putToStringObject;
                case ParamType.STRING: return Capture.this::putStringObject; // String does its own length check
                case ParamType.STRING_NO_QUOTES: return Capture.this::putStringObject;
                case ParamType.VOID: return Capture.this::putVoidObject;

                case ParamType.LIST_PREFIX:
                case ParamType.ARRAY_PREFIX:
                    int arrayStartLength = ++recordLength; // Reserve a byte for the array size
                    Consumer<Object> paramPutter = nextParamPutter(); // Increments recordLength
                    int argLength = recordLength - arrayStartLength;
                    recordLength = arrayStartLength;
                    if (paramType == ParamType.LIST_PREFIX) {
                        return new ListArrayPutter(paramPutter, argLength)::putList;
                    } else {
                        return new ListArrayPutter(paramPutter, argLength)::putArray;
                    }

                case ParamType.BEGIN_OBJECT:
                    int serializerIndex = formatBuffer[formatIndex++];
                    Sidekick.SerializerInfo<?> serializerInfo = sidekick.serializersList.get(serializerIndex);
                    assert (serializerInfo != null);
                    DynamicDescriptor.ObjectPutter objectPutter = new DynamicDescriptor.ObjectPutter(serializerInfo);
                    recordLength++; // Reserve the null-object indicator byte
                    assert(formatBuffer[formatIndex] == ParamType.END_OBJECT);
                    formatIndex++;
                    return objectPutter::putObject;
            }
            return null;
        }
    }

    /// Version numbers are 64-bit values encoded as major.minor.patch:
    @SuppressWarnings("SameParameterValue")
    static long createVersion(int major, int minor, int patch) {
        return ((long) major << 32) | ( (long) minor << 16) | patch;
    }

    /// Get the 64-bit library version number from the built Version file, if it exists:
    static long getLibraryVersion() {
        // Version is built by Gradle in all flavors except for the emulator:
        String versionString = Sidekick.getStaticField("com.loonybot.sidekick.BuildConfig",
                "LIBRARY_VERSION", String.class, "1.2.3");

        String[] parts = versionString.split("\\.");
        if (parts.length != 3) {
            Sidekick.logE("Invalid library version format: " + versionString);
            return createVersion(0, 0, 0); 
        }
        int major = Integer.parseInt(parts[0].replaceAll("^[^0-9]+", "")); // Ignore "lib-v" text
        int minor = Integer.parseInt(parts[1]);
        int patch = Integer.parseInt(parts[2]);
        return createVersion(major, minor, patch);
    }

    // This library's current version number is:
    final static long LIBRARY_VERSION = getLibraryVersion();

    // To load a file created by this library, the app has to have at least this version number:
    final static long FILE_MIN_APP_VERSION = createVersion(0, 0, 1);

    // To communicate via sockets with this library, the app needs this version number or better:
    final static long SOCKET_MIN_APP_VERSION = createVersion(0, 0, 1);

    // Strings that are recorded in Logcat to mark opMode state changes:
    final static String LOGCAT_OP_MODE_INIT = "The op mode initializes here";
    final static String LOGCAT_OP_MODE_START = "The op mode starts here";
    final static String LOGCAT_OP_MODE_STOP = "The op mode stops here";
    final static String LOGCAT_OP_MODE_TIME_LIMIT = LOGCAT_OP_MODE_STOP + " (2 minute time limit)";
    final static String LOGCAT_OP_MODE_EXCESSIVE_SIZE = LOGCAT_OP_MODE_STOP + " (excessive size)";

    // Constants:
    final static boolean DEBUG = true; // Enable debug code
    final static long OP_MODE_TIME_LIMIT_NANOS = 121*1000*1000*1000L; // 121 seconds
    final static int TICK_SHIFT = 8; // Downshift nanoTime() by this many bits to encode time ticks
    final static int TICK_MASK = 0xffffff; // Mask to extract time ticks from nanoTime() after shift
    final static byte NULL_TERMINATOR = 0; // We null-terminate all strings in the archive
    final static byte NULL_STRING_MARKER = (byte) 0x80; // Byte encoding to represent null strings
    final static int DEFAULT_MAX_STRING_BYTES = 512; // Standard strings are truncated to this length, in bytes
    final static int MAX_STRING_BYTES = 16*1024; // Some strings can be as long as this, in bytes
    final static int STRING_TOKEN_LAST_ALLOCATABLE_ID = Short.MAX_VALUE; // Max string token ID
    final static int BULK_DATA_BYTE_COUNT = 34; // The system's bulk data payload is 34 bytes
    final static int MAX_LYNX_COUNT = 4; // Maximum number of Lynx modules for bulk reads
    final static HashSet<String> BULK_READER_METHODS = // Methods that can do Lynx module bulk reads
            new HashSet<>(Arrays.asList("getCurrentPosition", "isBusy", "getVelocity", "isOverCurrent", "getVoltage", "getState"));
    final Object sidekickLock = Sidekick.sidekickLock; // Master synchronization object, same lock object as Sidekick
    final Charset UTF8 = StandardCharsets.UTF_8; // Our standard charset for strings
    final CharsetEncoder utf8Encoder = UTF8.newEncoder();

    // Statics:
    static Capture instance; // Active capture; null before first opMode or when Sidekick is disabled
    static AtomicInteger minBatteryMilliVolts = new AtomicInteger(Integer.MAX_VALUE); // Min voltage read since last broadcast, mV, MAX_VALUE if none
    static volatile int lastBatteryMilliVolts; // The most recent battery voltage read, mV

    // Instanced data:
    boolean isEnded; // True if done capturing and nothing more should be recorded
    boolean isExcessive; // True if the capture size is excessive and the capture should be ended
    ManifestJson manifest = new ManifestJson(); // State compendium saved with capture
    int nextDynamicId = RecordId.FIRST_DYNAMIC; // ID of next dynamic record descriptor to be created
    int nextStringId = 1; // ID of next string token to be created; zero is reserved
    Sidekick sidekick; // Reference to the corresponding Sidekick object
    OpMode opMode; // Reference to the currently active opMode
    SkHardwareMap hardwareMap; // Sidekick's enhanced hardware map
    ByteBuffer chunk; // Current chunk given by Persistence for writing data to
    int chunkRemaining; // Amount of bytes remaining in the current chunk
    int startCount; // Count of captures started (not just initialized) since boot
    Date initDate; // Date and time at which the OpMode was initialized
    long initNanoTime; // Capture init time, in nanoseconds
    long initUnixTime; // Unix time when Init was pressed, in milliseconds
    long startNanoTime; // Capture start time, in nanoseconds; same as init time if not started
    long startUnixTime; // Unix time when Start was pressed, in milliseconds
    long endNanoTime; // Capture end time, in nanoseconds
    String robotName; // E.g., "123-RC"
    String fileNameBase; // Base of the capture file name, e.g.: "1234-A-RC [2026-11-25 17.37pm] TeleOp"
    Section[] sections; // Data on all capture sections
    int opModeTid; // Linux TID of the OpMode thread; zero if not yet known
    ThreadDescriptor opModeThreadDescriptor; // Descriptor for the OpMode thread; null if not yet seen
    long currentThreadId; /// Java ID of most recent thread to write to the archive (not the
        /// Linux TID!). Zero is a reserved value that causes [#threadSwitchAndBookkeeping] to be
        /// called before the next record.
    boolean[] gamepadIsPs4 = new boolean[2]; // False if gamepad is Xbox-compatible, true if PS4
    ArrayList<DeviceClassInfo> deviceClassArray = new ArrayList<>(); /// List of all device classes, index by [DeviceClassInfo#deviceId]
    Map<Class<?>, ChildId> childIds = new HashMap<>(); // Map device children to their proxy IDs
    Map<SchemaKey, DynamicDescriptor> varargsDescriptors = new HashMap<>(); // Descriptor map for varargs
    HashMap<String, DynamicDescriptor> hardwareMapDescriptors = new HashMap<>(); /// For [#recordHardwareMapGet]
    LinkedList<DynamicDescriptor> allocatedDescriptors = new LinkedList<>(); // List of all descriptors
    HashMap<Thread, ThreadDescriptor> threadDescriptorMap = new HashMap<>(); // Map thread to descriptor
    LinkedList<ThreadDescriptor> threadDescriptorList = new LinkedList<>(); // List of all descriptors, zero is reserved
    HashMap<LynxModule, LynxModuleState> lynxModuleMap = new HashMap<>(); // Not all Lynx modules may be present
    DynamicDescriptor voltageSensorDescriptor; // Lazily-created descriptor for the voltage sensor
    List<SamplerDescriptor> allSamplers; // List of all possible samplers
    boolean majorError; // True if an error was recorded that will prevent the capture from loading
    int processJiffyStart; // The process's jiffy count at the start of the capture
    int processJiffyDuration; // The process's total jiffy count, determined at the end of the capture
    long wallClockJiffyStart; // The start timer for wallClockJiffyDuration, in nanoseconds
    int wallClockJiffyDuration; // The wall clock's total jiffy count, in jiffies, for a single core
    Field lynxModuleLastBulkDataField; /// LynxModule.lastBulkData (type [LynxModule.BulkData])
    Field bulkDataRespField; /// LynxModule.BulkData.resp (type [LynxGetBulkInputDataResponse])
    HashMap<String, Integer> stringTokensMap = new HashMap<>(); // Static string map
    LinkedList<String> stringTokensList = new LinkedList<>(); // Static string list
    int uniquenessCounter = 0; /// Used by [Capture#generateUniqueness()]
    final Map<Type, SchemaKey> classParamTypes = new HashMap<>(); // Stash of type to param type mappings
    byte[][] lastLynxBulkPayload = new byte[MAX_LYNX_COUNT][BULK_DATA_BYTE_COUNT]; // Last recorded bulk payload
    boolean pinpointSetBulkReadScope = false; /// True if [GoBildaPinpointDriver#setBulkReadScope] has been called
    CountDownLatch fileDoneLatch = new CountDownLatch(1); // Signals when the file is done being written
    boolean usesNonLimelightCamera = false; // True if using webcam or built-in camera (not a Limelight)
    String limelightAddress; // IP address of a Limelight camera found during Init, null if none
    LimelightVideo limelightCapture; // Video capture for the Limelight camera, null if not started
    int nextStopwatchId; // ID of the next stopwatch object to be created
    NoMovement noMovement = new NoMovement(); // State for tracking beginNoMovement/endNoMovement APIs

    /// Returns true if the Start button has been pressed.
    boolean hasStarted() {
        return startNanoTime != initNanoTime;
    }

    /// Generate a unique ID for a record. Guaranteed to be non-zero even if truncated to 16 bits.
    int generateUniqueness() {
        if ((++uniquenessCounter & 0xffff) == 0) {
            ++uniquenessCounter;
        }
        return uniquenessCounter;
    }

    /// Record capture errors.
    void majorError(@NonNull String message, Object... args) {
        Sidekick.logE(message, args);
        majorError = true;
    }
    void minorError(@NonNull String message, Object... args) {
        Sidekick.logW(message, args);
    }

    /// The Capture's only constructor.
    Capture(Sidekick sidekick, @NonNull OpMode opMode, OpModeManagerImpl opModeManager) {
        assert(Thread.holdsLock(sidekickLock));
        instance = this;

        this.sidekick = sidekick;
        this.opMode = opMode;

        currentThreadId = Thread.currentThread().getId();
        initDate = new Date();
        initNanoTime = nanoTime();
        initUnixTime = initDate.getTime();
        startNanoTime = initNanoTime; /// This will get overwritten if/when [#markStartTime()] gets called
        startUnixTime = initUnixTime;

        InspectionState inspection = new InspectionState();
        inspection.initializeLocal();
        robotName = inspection.deviceName;
        fileNameBase = FileWorker.createBaseCaptureName(robotName, opMode, initDate);

        // Initialize the array of file sections to zero:
        this.sections = new Section[Section.COUNT];
        for (int i = 0; i < Section.COUNT; i++) {
            this.sections[i] = new Section(0, 0);
        }

        // Do all the real initialization work:
        initializeCapture(opModeManager);
    }

    /// Register a new thread.
    ThreadDescriptor registerThread(Thread thread, String name, int tid, boolean isNew) {
        ThreadDescriptor descriptor = new ThreadDescriptor(threadDescriptorList.size(), name,
                thread.getPriority(), tid, isNew);
        threadDescriptorMap.put(thread, descriptor);
        threadDescriptorList.add(descriptor);

        if (name.equals("OpModeThread")) {
            opModeTid = android.os.Process.myTid();
            opModeThreadDescriptor = descriptor;
        }
        return descriptor;
    }

    /// Convert wall-clock nanoseconds to jiffies.
    static int nanosToJiffies(long nanos) {
        // Every jiffy is 10ms of wall clock time (i.e., one jiffy = 10,000,000 nanoseconds):
        return (int)Math.round(nanos * 1e-7);
    }

    /// Get the current process jiffy count and add a snapshot of active Java threads. `start`
    /// is true if the snapshot is happening at the beginning of the capture; false if at the end.
    void snapshotThreadsAndJiffies(boolean start) {
        double startMillis = System.nanoTime() * 1e-6;
        if (start) {
            processJiffyStart = SystemHelp.getProcessJiffies();
            wallClockJiffyStart = nanoTime();
        } else {
            // Every jiffy is 10ms of wall clock time:
            processJiffyDuration = SystemHelp.getProcessJiffies() - processJiffyStart;
            wallClockJiffyDuration = nanosToJiffies(nanoTime() - wallClockJiffyStart);
        }

        ThreadGroup root = Thread.currentThread().getThreadGroup();
        assert(root != null);
        while (root.getParent() != null) {
            root = root.getParent();
        }
        Thread[] threads = new Thread[root.activeCount()];
        root.enumerate(threads, true); // include subgroups
        for (Thread thread: threads) {
            ThreadDescriptor descriptor = threadDescriptorMap.get(thread);
            if (descriptor == null) {
                int tid = ThreadPool.getTID(thread);
                String name = thread.getName();

                // Override the name and TID if this thread is in the Sidekick thread registry:
                Sidekick.ThreadRegister threadRegister = Sidekick.instance.threadRegistry.get(thread);
                if (threadRegister != null) {
                    name = threadRegister.name;
                    tid = threadRegister.tid;
                }

                descriptor = registerThread(thread, name, tid, !start);
            }

            if (start) {
                // We're at the start of the run, so record the jiffies that the thread has already
                // consumed:
                descriptor.jiffyStart = SystemHelp.getThreadJiffies(descriptor.tid);
            } else {
                // We're at the end of the run and can compute the thread's duration. However,
                // don't do it if the duration has already been computed (i.e., the thread ended):
                if (descriptor.jiffyDuration == -1) {
                    // Calculate the duration when both the start and end jiffies are known:
                    int jiffies = SystemHelp.getThreadJiffies(descriptor.tid);
                    if ((jiffies != -1) && (descriptor.jiffyStart != -1)) {
                        descriptor.jiffyDuration = jiffies - descriptor.jiffyStart;
                    }
                }
            }
        }
        double duration = System.nanoTime() * 1e-6 - startMillis;
        Sidekick.logI("Snapshotting threads took %.2f ms", duration);
    }

    /// Called by Sidekick to register a start/end transition of the specified thread.
    void registerThreadTransition(Thread thread, Sidekick.ThreadRegister register, boolean start) {
        assert(Thread.holdsLock(Sidekick.sidekickLock));
        ThreadDescriptor descriptor = threadDescriptorMap.get(thread);
        if (start) {
            // The thread may already be registered so check:
            if (descriptor == null) {
                registerThread(thread, register.name, register.tid, true);
            }
        } else {
            if (descriptor != null) {
                // We have to query the thread's jiffies before the thread terminates so do it now:
                if (descriptor.jiffyStart != -1) {
                    int jiffies = SystemHelp.getThreadJiffies(register.tid);
                    if (jiffies != -1) {
                        descriptor.jiffyDuration = jiffies - descriptor.jiffyStart;
                    }
                }
            }
        }
    }

    /// Returns the [ParamType] serialization format for the given type.
    static byte getParamType(Type type) {
        if (type instanceof ParameterizedType) {
            ParameterizedType parameterizedType = (ParameterizedType) type;
            if (parameterizedType.getRawType() instanceof Class<?>) {
                Class<?> klass = (Class<?>) parameterizedType.getRawType();
                if (List.class.isAssignableFrom(klass)) {
                    return ParamType.LIST_PREFIX;
                }
            }
        } else if (type instanceof Class<?>) {
            Class<?> klass = (Class<?>) type;
            String name = klass.getName();
            switch (name) {
                // Method parameters (generally) have unboxed types, but parameters returned from
                // serializers are always boxed, and a new device API might have boxed arguments.
                case "void":
                case "java.lang.Void":
                    return ParamType.VOID;
                case "double":
                case "float":
                case "java.lang.Double":
                case "java.lang.Float":
                    return ParamType.FLOAT;
                case "int":
                case "long":
                case "short":
                case "byte":
                case "char":
                case "java.lang.Integer":
                case "java.lang.Long":
                case "java.lang.Short":
                case "java.lang.Byte":
                case "java.lang.Char":
                    return ParamType.INTEGER;
                case "boolean":
                case "java.lang.Boolean":
                    return ParamType.BOOLEAN;
                case "java.lang.String":
                    return ParamType.STRING;
                default:
                    if (klass.isEnum()) {
                        return ParamType.ENUM;
                    } else if (klass.isArray()) {
                        return ParamType.ARRAY_PREFIX;
                    } else if (Sidekick.instance.serializersMap.get(klass) != null) {
                        return ParamType.BEGIN_OBJECT;
                    }
            }
        }
        // Our catch-all is to convert the parameter to a String using 'toString()'.
        return ParamType.OBJECT_TO_STRING;
    }

     /// This is a record wrapper for the varargs format byte array so that it can be used as a key
     /// in a Java Map.
     ///
     /// The varargs format is an array of [ParamType] bytes; generally, it's one per argument. If a
     /// function takes 2 float arguments with no return value, the buffer would be \[FLOAT, FLOAT\].
     /// If it has a return value, that type gets appended to the end. The encoding for serialized
     /// objects is more complicated to represent a hierarchy with object types. For example,
     /// if a function takes a Pose2D and an int as arguments, the buffer would be:
     /// \["BEGIN_OBJECT, {Pose2D-identifier}, FLOAT, FLOAT, FLOAT, END_OBJECT, INTEGER"\]
    static class SchemaKey {
        public byte[] format; /// Array of [ParamType]
        SchemaKey(byte[] format) {
            this.format = format;
        }

        @Override public boolean equals(Object o) {
            if (this == o)
                return true;
            if (!(o instanceof SchemaKey)) // Yes, this check is necessary
                return false;
            SchemaKey other = (SchemaKey) o;
            return Arrays.equals(this.format, other.format);
        }

        @Override public int hashCode() {
            return Arrays.hashCode(this.format);
        }
    }

    /// Efficiently return the serialization formats for each of the given arguments. When
    /// encoding varargs, the provided args array will be the actual varargs array of objects,
    /// and `argsAreTypes` will be false. When encoding methods, the args array will be the
    /// [Method#getGenericParameterTypes] array of [Type] for each argument of the method, and
    /// `argsAreTypes` will be true.
    @NonNull SchemaKey getSchemaKey(Object[] args, boolean argsAreTypes, int recursionLevel) {
        int argCount = args.length;
        byte[] resultBuffer = new byte[argCount]; // Size array assuming no objects, for now
        int resultIndex = 0;
        for (Object arg : args) {
            SchemaKey schemaKey;
            if (arg == null) {
                schemaKey = new SchemaKey(new byte[]{ParamType.VOID});
            } else {
                Type type = (argsAreTypes) ? (Type) arg : arg.getClass();
                schemaKey = classParamTypes.get(type); // Look for this argument's class in the map
                if (schemaKey == null) {
                    // Couldn't find precomputed param types for this class, so compute them
                    // now and cache the result for next time:
                    byte paramType = getParamType(type);
                    if ((paramType == ParamType.LIST_PREFIX) || (paramType == ParamType.ARRAY_PREFIX)) {
                        Class<?> elementClass;
                        if (paramType == ParamType.LIST_PREFIX) {
                            assert (type instanceof ParameterizedType);
                            Type[] typeArgs = ((ParameterizedType) type).getActualTypeArguments();
                            elementClass = (Class<?>) typeArgs[0];
                        } else {
                            // Get the schema key for the type of the array's elements:
                            elementClass = ((Class<?>) type).getComponentType();
                        }
                        SchemaKey listKey = getSchemaKey(new Class[]{elementClass}, true, recursionLevel);

                        // Prepend paramType to the schema; that's the key for this argument.
                        byte[] arrayKeyBuffer = new byte[listKey.format.length + 1];
                        arrayKeyBuffer[0] = paramType;
                        System.arraycopy(listKey.format, 0, arrayKeyBuffer, 1, listKey.format.length);
                        schemaKey = new SchemaKey(arrayKeyBuffer);

                    } else if (paramType == ParamType.BEGIN_OBJECT) {
                        // Get the schema key for the object:
                        Class<?> objectClass = (Class<?>) type;
                        Sidekick.SerializerInfo<?> serializerInfo = sidekick.serializersMap.get(objectClass);
                        assert (serializerInfo != null);
                        SchemaKey objectKey = getSchemaKey(serializerInfo.prototypeOutput, false, recursionLevel + 1);

                        // Bracket the schema with BEGIN/END_OBJECT; that's the key for this argument:
                        byte[] objectFormatBuffer = new byte[objectKey.format.length + 3];
                        objectFormatBuffer[0] = ParamType.BEGIN_OBJECT;
                        objectFormatBuffer[1] = (byte) serializerInfo.identifier;
                        System.arraycopy(objectKey.format, 0, objectFormatBuffer, 2, objectKey.format.length);
                        objectFormatBuffer[objectFormatBuffer.length - 1] = ParamType.END_OBJECT;
                        schemaKey = new SchemaKey(objectFormatBuffer);

                    } else {
                        // This argument has a simple type:
                        schemaKey = new SchemaKey(new byte[]{paramType});
                    }

                    // Cache the result in the map for next time:
                    classParamTypes.put(type, schemaKey);
                }
            }
            // Special case the typical, simple case:
            if (schemaKey.format.length == 1) {
                resultBuffer[resultIndex] = schemaKey.format[0];
                resultIndex++;
            } else {
                // Beyond a fixed number of recursions, switch from objects to using toString():
                if ((schemaKey.format[0] == ParamType.BEGIN_OBJECT) && (recursionLevel > 2)) {
                    schemaKey = new SchemaKey(new byte[]{ParamType.STRING});
                }
                // Resize the results array, remembering that we expected this to take one byte:
                byte[] newResult = new byte[resultBuffer.length + schemaKey.format.length - 1];
                System.arraycopy(resultBuffer, 0, newResult, 0, resultIndex);
                System.arraycopy(schemaKey.format, 0, newResult, resultIndex, schemaKey.format.length);
                resultBuffer = newResult;
                resultIndex += schemaKey.format.length;
            }
        }
        return new SchemaKey(resultBuffer);
    }

    /// Start a Limelight video capture.
    void startLimelightCapture() {
        String filename = Sidekick.SUBDIRECTORY + "/" + fileNameBase + LimelightVideo.EXTENSION;
        limelightCapture = new LimelightVideo(filename, limelightAddress);
    }

    /// Remember the time of the 'Start' button. We get notified by the event loop listener.
    void markStartTime() {
        startCount++;
        startNanoTime = nanoTime();
        startUnixTime = System.currentTimeMillis();
        Sidekick.logI(LOGCAT_OP_MODE_START); /// This message syncs [#startNanoTime] with Unix time

        // Video recording files have the same root name as the capture; only the extension differs:
        String videoRootName = Sidekick.SUBDIRECTORY + "/" + fileNameBase;

        // Start Limelight video capture if a Limelight was registered during Init:
        if (limelightAddress != null) {
            Sidekick.logI("Starting Limelight capture at start");
            startLimelightCapture();
        } 

        // Ask a connected PC to potentially start a screen capture via ADB:
        int timeLimit = opMode.getClass().isAnnotationPresent(TeleOp.class) ? 120 : 30; // Seconds
        Socket.broadcastStartScreenRecord(videoRootName + ".mp4", usesNonLimelightCamera, timeLimit);
    }

    /// Return the total amount of bytes queued for writing to the file.
    int getOffset() {
        return chunk.capacity() - chunk.remaining() + sidekick.fileWorker.getBytesQueued();
    }

    /// Do some bookkeeping and record that a thread switch occurred. Return true if everything
    /// is good; false if we are no longer recording and the caller should abort.
    @SuppressWarnings("BooleanMethodIsAlwaysInverted")
    boolean threadSwitchAndBookkeeping() {
        assert(Thread.holdsLock(sidekickLock));
        if (isEnded) {
            return false; // ====>
        }
        // If the capture size is excessive, this is a safe place to end it:
        if (isExcessive) {
            endCapture(LOGCAT_OP_MODE_EXCESSIVE_SIZE);
            return false; // ====>
        }

        /// Update [#currentThreadId] and find the descriptor for the current thread:
        Thread currentThread = Thread.currentThread();
        currentThreadId = currentThread.getId();

        ThreadDescriptor descriptor = threadDescriptorMap.get(currentThread);
        if (descriptor == null) {
            // This thread didn't exist at the start of the capture so create a descriptor:
            descriptor = registerThread(currentThread, currentThread.getName(),
                    android.os.Process.myTid(), true);
        }

        /// The descriptor's TID can be zero if the thread existed at startup but wasn't from
        /// [ThreadPool]. If that's the case, we can query it now:
        if (descriptor.tid == 0) {
            descriptor.tid = android.os.Process.myTid();
        }

        // Don't save the time as this record is effectively just a prefix of the subsequent
        // record - which will have the time.
        if ((chunkRemaining -= 4) < 0) {
            nextChunk();
        }
        chunk.putShort((short) RecordId.CHANGE_THREAD);
        chunk.putShort((short) descriptor.descriptorIndex);
        assertChunk();
        return true;
    }

    /// Queue the current chunk for write and replace it with a new chunk that can be written
    /// to immediately. This routine does not block on the I/O write.
    ///
    /// Note: The caller must ensure that their request is never bigger than the hardcoded
    ///       chunk size.
    void nextChunk() {
        if (DEBUG) {
            assert(!isEnded); // Caller should have checked for 'stopRecording'!
            assert(Thread.holdsLock(sidekickLock)); // Caller should have done "synchronized (lock)"
        }

        // Reconstitute the size that the caller needs to write, knowing that bufferRemaining
        // was pre-decremented:
        int requestedSize = (chunk != null) ? chunk.remaining() - chunkRemaining : -chunkRemaining;

        // Queue the buffer for write and at the same time get a new buffer. Calculate the
        // new remainder:
        chunk = sidekick.fileWorker.writeAndFlipChunk(chunk);
        chunkRemaining = chunk.remaining() - requestedSize;
        if (chunkRemaining < 0) {
            // Well, the caller violated the contract about requests bigger than the chunk
            // size. Rather than terminating the program now, we somewhat more gracefully
            // supply a buffer that's big enough for the request:
            chunk = ByteBuffer.allocateDirect(requestedSize);
            chunkRemaining = 0;
            majorError("Record size too large: %d", requestedSize);
        }

        /// Check to see if the file size is excessive and the capture should be ended. We can't
        /// call [#endCapture()] here because the caller is in the midst of writing a record;
        /// instead, we provoke [#threadSwitchAndBookkeeping()] to be called at the start of the next record,
        /// and that will end it.
        if (sidekick.fileWorker.isExcessive()) {
            currentThreadId = 0; /// Provoke [#threadSwitchAndBookkeeping] when the next record is to be added
            isExcessive = true;
        }
    }

    /// NOTE: The caller must check the return code and early out on failure!
    boolean beginRecord(int recordId, int payloadByteCount) {
        return beginRecord(recordId, payloadByteCount, nanoTime());
    }
    boolean beginRecord(int recordId, int payloadByteCount, long nanoTime) {
        assert(Thread.holdsLock(sidekickLock));
        if (Thread.currentThread().getId() != currentThreadId) {
            if (!threadSwitchAndBookkeeping())
                return false; // ====> Don't record anymore
        }
        if ((chunkRemaining -= (5 + payloadByteCount)) < 0) {
            nextChunk();
        }
        chunk.putShort((short) recordId);
        long tickTime = nanoTime >> TICK_SHIFT;
        chunk.put((byte) (tickTime >> 16));
        chunk.putShort((short) (tickTime));
        return true;
    }

    /// This is called to save a null String parameter. To differentiate from an empty string,
    /// this represents the null as an invalid string that is properly null-terminated. String
    /// readers have to check for this special case.
    void putNullString() {
        if ((chunkRemaining -= 2) < 0) {
            nextChunk();
        }
        chunk.put(NULL_STRING_MARKER);
        chunk.put(NULL_TERMINATOR);
    }

    /// Add a string to the chunk, with a null terminator. NOTE: The caller doesn't need to check
    /// for space in the buffer; it can omit the added string from its `bytesRemaining` adjustment.
    void putString(@NonNull String string) { putString(string, DEFAULT_MAX_STRING_BYTES); }
    void putString(@NonNull String string, int maxByteSize) {
        int totalBytesWritten = 0;

        // Wrap the string. This object remembers its position, so if we stop halfway through,
        // it knows where to resume:
        CharBuffer inBuffer = CharBuffer.wrap(string);
        utf8Encoder.reset();

        // Loop until the string is fully encoded OR we hit the max byte limit:
        while (true) {
            // Calculate how many bytes we can write right now. It is the smaller of:
            //   A. The space left in the current physical chunk (chunkRemaining)
            //   B. The space left in our logical byte limit
            int spaceInChunk = chunk.remaining();
            int spaceAllowed = maxByteSize - totalBytesWritten;
            int writeLimit = Math.min(spaceInChunk, spaceAllowed);

            // Constrain the chunk so the encoder doesn't write too much:
            int startPosition = chunk.position();
            int originalLimit = chunk.limit();
            chunk.limit(startPosition + writeLimit);

            // Write as much as fits into the 'writeLimit'. It automatically advances inBuffer's
            // position:
            utf8Encoder.encode(inBuffer, chunk, true);

            // Restore the chunk's true limit:
            chunk.limit(originalLimit);

            // Update trackers:
            int bytesWritten = chunk.position() - startPosition;
            totalBytesWritten += bytesWritten;
            chunkRemaining -= bytesWritten;

            /// We fudge the [totalBytesWritten] comparison value because we might otherwise get
            /// within 1 byte of the end but be unable to add a multibyte character - which would
            /// cause us to loop endlessly:
            if ((totalBytesWritten >= maxByteSize - 3) || (!inBuffer.hasRemaining())) {
                break;
            }

            // The loop continues. We pass the SAME inBuffer to encode() again, and it resumes
            // automatically.
            nextChunk();
        }

        // 3. Write the terminator:
        if ((chunkRemaining -= 1) < 0) {
            nextChunk();
        }
        chunk.put(NULL_TERMINATOR);
    }

    /// Add a 24-bit value to the chunk, in big-endian format.
    void putInt24(int value) {
        chunk.put((byte) (value >> 16));
        chunk.putShort((short) (value));
    }

    /// Add a byte array to the capture.
    void putBytes(byte[] data) { putBytes(data, data.length); }
    void putBytes(byte[] data, int size) {
        int offset = 0;
        while (true) {
            int length = Math.min(chunkRemaining, size - offset);
            if (length == 0) {
                return; // ====>
            }
            chunk.put(data, offset, length);
            offset += length;
            if ((chunkRemaining -= length) == 0) {
                nextChunk();
            }
        }
    }

    /// Debug routine that can be called after writing a record to ensure that the manual
    /// calculation of the record size is consistent with what was actually written to the buffer.
    void assertChunk() {
        assert(Thread.holdsLock(sidekickLock)); // Caller should have done "synchronized (lock)"
        if (chunkRemaining != chunk.remaining()) {
            throw new RuntimeException(String.format("chunkRemaining %d != chunk.remaining() %d",
                    chunkRemaining, chunk.remaining()));
        }
    }

    /// Record a string in the token table and return a 16-bit identifier token. This must be
    /// used only for strings that are reasonably expected to be static, such as Enum and
    /// [Sk#note] identifiers, otherwise the token table will get blown out.
    short tokenizeString(String staticString) {
        // Lookup the string:
        Integer tokenId = stringTokensMap.get(staticString);
        if (tokenId != null)
            return (short) (int) tokenId;

        // Allocate the string:
        tokenId = nextStringId;
        if (tokenId > STRING_TOKEN_LAST_ALLOCATABLE_ID) {
            majorError("String token table overflow");
            return STRING_TOKEN_LAST_ALLOCATABLE_ID;
        }
        nextStringId++;
        stringTokensMap.put(staticString, tokenId);
        stringTokensList.add(staticString);
        return (short) (int) tokenId;
    }

    /// Remove all the prefixes of the type name.
    String rootName(String typeName) {
        int index = typeName.lastIndexOf('.');
        return (index == -1) ? typeName : typeName.substring(index + 1);
    }

    /// When serializing descriptors of hardware device objects, we want to save the name of the
    /// class as its canonical SDK name. For example, [DcMotorEx] objects are actually of type
    /// "[DcMotorImplEx]" which is internal ugliness, so substitute "DcMotorEx" instead.
    String getSdkName(Class<?> klass) {
        final Class<?>[] canonicalClasses = {IMU.class, VoltageSensor.class, CRServo.class, Servo.class,
                DcMotorEx.class, DcMotorController.class, NormalizedColorSensor.class, ColorSensor.class,
                DistanceSensor.class, DigitalChannel.class, WebcamName.class, AnalogInput.class,
                SparkFunOTOS.class, GoBildaPinpointDriver.class, LED.class, Limelight3A.class,
                ServoController.class, TouchSensor.class, TouchSensorMultiplexer.class,
                OpticalDistanceSensor.class, PWMOutput.class, I2cDevice.class, I2cDeviceSynch.class};
        for (Class<?> canonicalClass: canonicalClasses) {
            if (canonicalClass.isAssignableFrom(klass))
                return canonicalClass.getName();
        }

        // It's no big deal that we didn't find a match; the name may just appear uglier in the UI:
        return klass.getName();
    }

    /// Remember the battery voltage for later broadcast.
    static void saveBatteryVoltage(double voltage) {
        int milliVolts = (int) (voltage * 1000);
        lastBatteryMilliVolts = milliVolts;
        minBatteryMilliVolts.getAndUpdate(v -> Math.min(v, milliVolts));
    }

    /// Record a beginning/end bonus bracket for the current thread. All device calls made by the
    /// current thread while in a bracket are marked as "bonus" by the app. "Bonus" means that
    /// the user didn't call them - they were automatically invoked by either Sidekick or the
    /// system.
    ///
    /// NOTE: This is thread safe but does not support recursion as the latter would require
    ///       per-thread tracking given that this releases sidekickLock.
    void markBonus(boolean begin) {
        synchronized(sidekickLock) {
            if (Thread.currentThread().getId() != currentThreadId) {
                if (!threadSwitchAndBookkeeping())
                    return; // ====> Don't record anymore
            }
            if ((chunkRemaining -= 2) < 0) {
                nextChunk();
            }
            chunk.putShort((short) (begin ? RecordId.BEGIN_BONUS : RecordId.END_BONUS));
            assertChunk();
        }
    }

    /// Record sampler values.
    void recordSamplerValues(List<SamplerValue> samplerValues) {
        int samplerCount = samplerValues.size();
        if (samplerCount != 0) {
            synchronized (sidekickLock) {
                if (beginRecord(RecordId.SAMPLER_VALUES, 2 + 6 * samplerCount)) {
                    chunk.putShort((short) samplerCount);
                    for (SamplerValue sampleValue : samplerValues) {
                        chunk.putShort((short) sampleValue.index);
                        chunk.putFloat((float) sampleValue.value);
                    }
                    assertChunk();
                }
            }
        }
    }

    /// Record the end positions of all DcMotorEx motors used. Dr. Roboto uses this to determine
    /// if encoders are working.
    void recordMotorEndPositions() {
        synchronized (sidekickLock) {
            for (DeviceClassInfo deviceInfo : deviceClassArray) {
                if (DcMotor.class.isAssignableFrom(deviceInfo.originalClass)) {
                    for (HardwareDevice motorDevice : deviceInfo.proxyInstances) {
                        DcMotor motor = (DcMotor) motorDevice;
                        // We don't need to remember the result here because the call gets
                        // automatically recorded into the capture:
                        motor.getCurrentPosition();
                    }
                }
            }
        }
    }

    /// Record and return the current values of the given sampler.
    Double[] querySamplers(String[] ids) {
        // Collect the sampler values without holding a lock:
        List<SamplerValue> values = Samplers.instance.collectSet(ids);

        // Record all values into the capture:
        recordSamplerValues(values);

        // Prepare the result, remembering that collectSet() may have returned more values than we
        // needed, and that some IDs may have been invalid:
        Double[] result = new Double[ids.length];
        for (int i = 0; i < ids.length; i++) {
            for (int j = 0; j < values.size(); j++) {
                if (values.get(j).id.equals(ids[i])) {
                    result[i] = values.get(j).value;
                    break;
                }
            }
        }
        return result;
    }

    /// Record that [HardwareMap#get] (or a permutation) was called. Produces records that get
    /// reconstructed in the pattern of: hardwareMap.tryGet(DcMotor.class, "frontLeftMotor")
    void recordHardwareMapGet(String methodName, long nanoStartTime, Class<?> classOrInterface, String deviceName) {
        assert(!Thread.holdsLock(sidekickLock)); // Any get() is too long to hold the lock
        synchronized (sidekickLock) {
            DynamicDescriptor dynamicDescriptor = hardwareMapDescriptors.get(methodName);
            if (dynamicDescriptor == null) {
                // We are recording a HardwareMap method so that's the type we specify here:
                DeviceClassInfo classInfo = hardwareMap.registerDeviceClassInfo(HardwareMap.class);
                if (classInfo.deviceNames.isEmpty()) {
                    classInfo.deviceNames.add("hardwareMap");
                    // Nothing added to 'proxyInstance' because hardwareMap.get() will never be called
                }
                // The 1st argument is a string that won't be shown with quotes, the 2nd argument
                // is a string to be shown with quotes, and the return type is 'void':
                SchemaKey schemaKey = new SchemaKey(new byte[]{ParamType.STRING_NO_QUOTES, ParamType.STRING, ParamType.VOID});
                dynamicDescriptor = new DynamicDescriptor(classInfo, methodName, schemaKey);
                hardwareMapDescriptors.put(methodName, dynamicDescriptor);
            }
            // There's only one HardwareMap so we don't need to specify an instance:
            long nanoEndTime = nanoTime();
            if (beginRecord(dynamicDescriptor.recordId, 3, nanoEndTime)) { // Yes, end time
                long durationTicks = ((nanoEndTime - nanoStartTime) >> TICK_SHIFT);
                if (durationTicks >= TICK_MASK) {
                    durationTicks = TICK_MASK; // Saturate duration, effectively capping to 4 seconds
                }
                putInt24((int) durationTicks);
                putString(classOrInterface.getSimpleName() + ".class");
                putString(deviceName);
                assertChunk();
            }
        }
    }

    /// Voltage sensor wrapper. We special case this wrapper rather than using Byte Buddy
    /// for 1) speed of class creation and 2) to avoid issues with invoking Byte Buddy while
    /// holding the Sidekick lock when we initialize the voltage sensor wrapper.
    class SkVoltageSensor implements VoltageSensor {
        VoltageSensor originalSensor; // Original sensor that we're wrapping
        int recordId;

        /// Constructor.
        SkVoltageSensor(SkHardwareMap hardwareMap, VoltageSensor originalSensor, String sensorName) {
            this.originalSensor = originalSensor;

            /// Do work to register the [DynamicDescriptor] and allow [SkHardwareMap#wrapDevice] to
            /// return this device:
            DeviceClassInfo deviceInfo = hardwareMap.registerDeviceClassInfo(originalSensor.getClass());
            int instance = deviceInfo.deviceNames.size();

            deviceInfo.deviceNames.add(sensorName);
            deviceInfo.proxyInstances.add(this); // Allow HardwareMap.get() to be called

            if (voltageSensorDescriptor == null) {
                SchemaKey schemaKey = new SchemaKey(new byte[]{ParamType.FLOAT});
                voltageSensorDescriptor = new DynamicDescriptor(deviceInfo, "getVoltage", schemaKey);
            }
            recordId = voltageSensorDescriptor.recordId + instance;
        }

        /// Get the voltage from the original and record the result.
        @Override public double getVoltage() {
            synchronized (sidekickLock) {
                long nanoStartTime = nanoTime();
                double voltage = originalSensor.getVoltage();
                long nanoEndTime = nanoTime();
                if (beginRecord(recordId, 7, nanoEndTime)) { // Yes, end time
                    long durationTicks = ((nanoEndTime - nanoStartTime) >> TICK_SHIFT);
                    putInt24((int) durationTicks);
                    chunk.putFloat((float) voltage);
                    assertChunk();
                }
                saveBatteryVoltage(voltage);
                return voltage;
            }
        }

        @Override public Manufacturer getManufacturer() { return originalSensor.getManufacturer(); }
        @Override public String getDeviceName() { return originalSensor.getDeviceName(); }
        @Override public String getConnectionInfo() { return originalSensor.getConnectionInfo(); }
        @Override public int getVersion() { return originalSensor.getVersion(); }
        @Override public void resetDeviceConfigurationForOpMode() { originalSensor.resetDeviceConfigurationForOpMode(); }
        @Override public void close() { originalSensor.close(); }
    }

    /// Record a global message reported by the system. `isError` is true if it's a global error
    /// message; false if it's a global warning message.
    void recordGlobalMessage(boolean isError, String message) {
        synchronized (sidekickLock) {
            if (beginRecord(RecordId.GLOBAL_MESSAGE, 1)) {
                chunk.put((byte) (isError ? 1 : 0));
                putString(message);
                assertChunk();
            }
        }
    }

    /// Record Lynx bulk data when a 'get' method is called that generates new bulk data.
    void recordLynxBulkRead(Capture capture, LynxModuleState lynxState) {
        synchronized (sidekickLock) {
            synchronized (lynxState.bulkCachingLock) {
                LynxModule.BulkData lastBulkData;
                LynxGetBulkInputDataResponse bulkResponse;

                try { // lastBulkData = lynxState.module.lastBulkData:
                    lastBulkData = (LynxModule.BulkData) capture.lynxModuleLastBulkDataField.get(lynxState.module);
                } catch (IllegalAccessException e) {
                    minorError("Bulk read Lynx module");
                    return; // ====>
                }

                // If the bulk data has changed, record it:
                if ((lastBulkData != null) && (lastBulkData != lynxState.lastBulkData)) {
                    lynxState.lastBulkData = lastBulkData;

                    try { // bulkResponse = lastBulkData.resp:
                        bulkResponse = (LynxGetBulkInputDataResponse) capture.bulkDataRespField.get(lastBulkData);
                    } catch (IllegalAccessException e) {
                        minorError("Bulk read Lynx module");
                        return; // ====>
                    }

                    // Obtain the bulk payload data from 'resp' and record it:
                    if (bulkResponse != null) {
                        int lynxIndex = lynxState.id;
                        byte[] currentPayload = bulkResponse.toPayloadByteArray();

                        // Bulk data is 34 bytes. To save space, we delta-encode from the previous results. We
                        // divide the buffer into a mixture of 8 integers and 2 bytes, with a 1-bit mask
                        // indicating which units changed. The first size computes the mask and the number of
                        // bytes needed for the record's payload.
                        byte[] lastPayload = lastLynxBulkPayload[lynxIndex];
                        int payloadSize = 2; // 2 bytes for header mask
                        int byteMask = 0; // 2 bits represents 2 bytes
                        int intMask = 0; // 8 bits represents 32 bytes
                        for (int i = 0; i < 2; i++) {
                            if (currentPayload[i] != lastPayload[i]) {
                                byteMask |= 1 << i;
                                payloadSize++;
                            }
                        }
                        IntBuffer current = ByteBuffer.wrap(currentPayload, 2, 32).asIntBuffer();
                        IntBuffer previous = ByteBuffer.wrap(lastPayload, 2, 32).asIntBuffer();
                        for (int i = 0; i < 8; i++) {
                            if (current.get(i) != previous.get(i)) {
                                intMask |= 1 << i;
                                payloadSize += 4;
                            }
                        }
                        if (beginRecord(RecordId.MODULE0_BULK_DATA + lynxIndex, payloadSize)) {
                            chunk.putShort((short) ((intMask << 2) | byteMask));
                            for (int i = 0; i < 2; i++) {
                                if ((byteMask & (1 << i)) != 0) {
                                    chunk.put(currentPayload[i]);
                                }
                            }
                            for (int i = 0; i < 8; i++) {
                                if ((intMask & (1 << i)) != 0) {
                                    chunk.putInt(current.get(i));
                                }
                            }
                            assertChunk();
                        }
                        lastLynxBulkPayload[lynxIndex] = currentPayload;
                    }
                }
            }
        }
    }

    /// Record bonus data when [GoBildaPinpointDriver#update] is called.
    void recordPinpointUpdate(GoBildaPinpointDriver wrappedPinpoint, int instanceId, int interceptorFlags) {
        if ((pinpointSetBulkReadScope) || ((interceptorFlags & Interceptor.Flags.PINPOINT_STATUS_UPDATE) != 0)) {
            // If the register scope has been set, don't record bulk data, only the status, as
            // they will presumably use all the registers they've set and so there won't be
            // any other 'bonus' data to read and report.
            markBonus(true);
            wrappedPinpoint.getDeviceStatus(); // Calling the wrapped object records the 'get' call
            markBonus(false);
        } else {
            synchronized(sidekickLock) {
                // The user hasn't set the register scope, so record all the data that
                // 'update()' provides:
                if (beginRecord(RecordId.PINPOINT_BULK_DATA, 39)) {
                    // Unwrap the Pinpoint object to avoid recording each individual 'get' call; we're
                    // batching the results together into one record here for better efficiency.
                    GoBildaPinpointDriver unwrapped = unwrap(wrappedPinpoint);
                    long startTime = nanoTime();
                    chunk.put((byte) instanceId); // If more than one pinpoint is present, this IDs it
                    putEnumObject(unwrapped.getDeviceStatus());
                    chunk.putInt(unwrapped.getEncoderX());
                    chunk.putInt(unwrapped.getEncoderY());
                    chunk.putFloat((float) unwrapped.getPosX(DistanceUnit.INCH));
                    chunk.putFloat((float) unwrapped.getPosY(DistanceUnit.INCH));
                    chunk.putFloat((float) unwrapped.getHeading(AngleUnit.RADIANS));
                    chunk.putFloat((float) unwrapped.getVelX(DistanceUnit.INCH));
                    chunk.putFloat((float) unwrapped.getVelY(DistanceUnit.INCH));
                    chunk.putFloat((float) unwrapped.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS));
                    chunk.putShort((short) unwrapped.getLoopTime()); // Microseconds
                    short acquisitionMicroseconds = (short) ((nanoTime() - startTime) / 1000);
                    chunk.putShort(acquisitionMicroseconds);
                    assertChunk();
                }
            }
        }
    }

    ///----------------------------------------------------------------------------------------------
    /// The following serialize different types of method parameters that come in as objects.
    void putVoidObject(@Nullable Object param) {}
    void putIntegerObject(@Nullable Object param) {
        // Don't crash in the rare case of null from serializers or boxed method arguments:
        chunk.putInt(param == null ? 0 : ((Number) param).intValue());
    }
    void putFloatObject(@Nullable Object param) {
        // Don't crash in the rare case of null from serializers or boxed method arguments:
        chunk.putFloat(param == null ? 0 : ((Number) param).floatValue());
    }
    void putBooleanObject(@Nullable Object param) {
        // Don't crash in the rare case of null from serializers or boxed method arguments:
        chunk.put(param == null ? 0 : (byte) ((boolean) param ? 1 : 0)); // Byte 0 or 1
    }
    void putEnumObject(@Nullable Object param) {
        // It's legal in Java to pass 'null' to any Enum method argument. That's kind of odd.
        // The zero token is reserved for null:
        chunk.putShort(param == null ? 0 : tokenizeString(param.toString()));
    }
    void putStringObject(@Nullable Object param) {
        if (param == null) {
            putNullString();
        } else {
            putString(param.toString());
        }
    }
    void putToStringObject(@Nullable Object param) {
        // Some unrecognized objects will have nice implementations of 'toString()', but some
        // others will leave the default implementation. The default is long and ugly, e.g.:
        //      "com.qualcomm.hardware.sparkfun.SparkFunOTOS$Version@1b2543ea".
        // To save space and make it cleaner, when we see a default implementation, we shorten it:
        //      "SparkFunOTOS$Version"
        if (param == null) {
            putNullString();
        } else {
            if (param instanceof SidekickProxy) {
                param = ((SidekickProxy) param).unwrap(); // Use the real object if it was wrapped
            }
            String className = param.getClass().getName();
            String defaultToString = className + "@" + Integer.toHexString(System.identityHashCode(param));
            String toString = param.toString();
            putString(toString.equals(defaultToString) ? rootName(className) : toString);
        }
    }

    /// Save the string token table.
    void serializeStringTokens() {
        if ((chunkRemaining -= 6) < 0)
            nextChunk();
        chunk.putInt(Signature.STRING_TOKENS);
        chunk.putShort((short) stringTokensMap.size());
        for (String string: stringTokensList) {
            putString(string);
        }
        assertChunk();
    }

    /// Serialize the serializers.
    void serializeSerializerDescriptors() {
        if ((chunkRemaining -= 6) < 0)
            nextChunk();
        chunk.putInt(Signature.SERIALIZER_DESCRIPTORS);
        chunk.putShort((short) sidekick.serializersMap.size());
        for (Sidekick.SerializerInfo<?> serializerInfo: sidekick.serializersList) {
            putString(serializerInfo.klass.getName());
            putString(serializerInfo.format);
        }
        assertChunk();
    }

    /// Serialize system sampler descriptors.
    void serializeSamplerDescriptors() {
        if ((chunkRemaining -= 6) < 0)
            nextChunk();
        chunk.putInt(Signature.SAMPLER_DESCRIPTORS);
        chunk.putShort((short) allSamplers.size());
        for (SamplerDescriptor sampler : allSamplers) {
            if ((chunkRemaining -= 1) < 0) {
                nextChunk();
            }
            putString(sampler.id);
            putString(sampler.unit);
            chunk.put((byte) (sampler.isInteger ? 1 : 0));
        }
        assertChunk();
    }

    /// Save all the dynamic record descriptors into chunks.
    void serializeDynamicDescriptors() {
        // The first bytes of the section are for the signature and count of records:
        if ((chunkRemaining -= 6) < 0)
            nextChunk();
        chunk.putInt(Signature.DYNAMIC_DESCRIPTORS);
        chunk.putShort((short) nextDynamicId);
        assertChunk();

        // Now serialize every record:
        int expectedRecordId = RecordId.FIRST_DYNAMIC;
        for (DynamicDescriptor descriptor: allocatedDescriptors) {
            assert(descriptor.recordId == expectedRecordId);
            expectedRecordId += descriptor.maxInstances;

            if ((chunkRemaining -= 3) < 0) {
                nextChunk();
            }
            chunk.put((byte) descriptor.deviceId); // Overflow check below
            chunk.put((byte) descriptor.childId.ordinal());
            chunk.put((byte) descriptor.maxInstances);
            putString(descriptor.methodName);
            assertChunk();

            if ((chunkRemaining -= (1 + descriptor.formatBuffer.length)) < 0) {
                nextChunk();
            }
            chunk.put((byte) descriptor.formatBuffer.length); // Overflow check below
            chunk.put(descriptor.formatBuffer);
            assertChunk();

            // Overflow checks:
            if (descriptor.formatBuffer.length > 255) {
                majorError("Record format too long");
            }
            if (descriptor.deviceId > 255) {
                majorError("Device ID too large");
            }
        }
    }

    /// Save all the device descriptors into chunks.
    void serializeDeviceDescriptors() {
        // The first bytes of the section are for the signature and count of records:
        if ((chunkRemaining -= 6) < 0)
            nextChunk();
        chunk.putInt(Signature.DEVICE_DESCRIPTORS);
        chunk.putShort((short) deviceClassArray.size());
        assertChunk();

        for (DeviceClassInfo classCache: deviceClassArray) {
            if ((chunkRemaining -= 3) < 0) {
                nextChunk();
            }
            chunk.put((byte) classCache.maxInstances);
            chunk.put((byte) classCache.busType.ordinal());
            chunk.put((byte) classCache.deviceNames.size());
            putString(getSdkName(classCache.originalClass));
            for (String deviceName: classCache.deviceNames) {
                putString(deviceName);
            }
            assertChunk();
        }
    }

    /// Save the Logcat output into chunks. This is different from [FileWorker#saveOnlySystemLogcat]
    /// in that it does a time-scoped query to logcat instead of copying the entire system log
    /// files, and it can get microsecond precision.
    @SuppressWarnings("StatementWithEmptyBody")
    void serializeLogcat() {
        Sidekick.logI("Logcat has stopped recording.");

        List<String> cmdList = new ArrayList<>();
        cmdList.add("logcat");
        cmdList.add("-v");
        cmdList.add("usec");
        cmdList.add("UsbRequestJNI:S");
        cmdList.add("UsbRequest:S");
        cmdList.add("art:W");
        cmdList.add("ThreadPool:W");
        cmdList.add("System:W");
        cmdList.add("-f");
        cmdList.add(Sidekick.TEMP_LOGCAT_FILE);
        cmdList.add("-d"); // Dump and exit

        // If this is the first op mode after booting, we capture all logcat since boot.
        // If this a subsequent op mode, we capture since the last logcat.
        if (sidekick.lastLogcatTime != null) {
            cmdList.add("-t");
            cmdList.add(sidekick.lastLogcatTime);
        }

        sidekick.lastLogcatTime = new SimpleDateFormat("MM-dd HH:mm:ss.SSS", Locale.US)
                .format(new Date());
        try {
            // Run the command, drain streams to avoid blocking, and wait for completion.
            // Use array-based exec to properly handle arguments without shell parsing issues.
            Process p = Runtime.getRuntime().exec(cmdList.toArray(new String[0]));

            try (InputStream is = p.getInputStream()) { while (is.read() != -1); }
            try (InputStream es = p.getErrorStream()) { while (es.read() != -1); }
            p.waitFor();
        } catch (IOException | InterruptedException ignored) {}

        // Now serialize the resulting text file:
        File tempLogcatFile = new File(Sidekick.TEMP_LOGCAT_FILE);
        if (!tempLogcatFile.exists()) {
            minorError("Logcat file not found");
        } else {
            if ((chunkRemaining -= 8) < 0)
                nextChunk();
            chunk.putInt(Signature.LOGCAT);
            chunk.putInt((int) tempLogcatFile.length());
            assertChunk();
            try {
                try (FileInputStream inStream = new FileInputStream(tempLogcatFile);
                     FileChannel in = inStream.getChannel()) {
                    while (in.read(chunk) >= 0) {
                        nextChunk();
                    }
                }
            } catch (IOException e) {
                // The capture file is corrupt if we couldn't fully read the file:
                majorError("Logcat file read error");
            }
            chunkRemaining = chunk.remaining(); // Adjust for data we just added directly
            tempLogcatFile.delete();
        }
    }

    /// Serialize the robot's configuration file. PERF: This could be moved to boot-time.
    void serializeConfiguration() {
        String configName = Sidekick.getStaticField(
                "org.firstinspires.ftc.robotcore.internal.webserver.RobotControllerWebInfo",
                "cachedConfigName", String.class, null);
        if (configName != null) {
            File configFile = new File(Sidekick.SD_CARD_PATH + "/FIRST/" + configName + ".xml");
            if (configFile.exists()) {
                if ((chunkRemaining -= 8) < 0)
                    nextChunk();
                chunk.putInt(Signature.CONFIGURATION);
                chunk.putInt((int) configFile.length());
                putString(configName);
                assertChunk();
                try {
                    try (FileInputStream inStream = new FileInputStream(configFile);
                         FileChannel in = inStream.getChannel()) {
                        while (in.read(chunk) >= 0) {
                            nextChunk();
                        }
                    }
                } catch (IOException e) {
                    // The capture file is corrupt if we couldn't fully read the file:
                    majorError("Configuration file read error");
                }
                chunkRemaining = chunk.remaining(); // Adjust for data we just added directly
                return; // Success!
            }
        }
        minorError("Configuration file not found");
    }

    /// Save all the thread descriptors into chunks.
    void serializeThreadDescriptors() {
        if ((chunkRemaining -= 14) < 0)
            nextChunk();
        chunk.putInt(Signature.THREAD_DESCRIPTORS);
        chunk.putInt(processJiffyDuration);
        chunk.putInt(wallClockJiffyDuration);
        chunk.putShort((short) threadDescriptorList.size());
        assertChunk();

        for (ThreadDescriptor thread: threadDescriptorList) {
            if ((chunkRemaining -= 10) < 0) {
                nextChunk();
            }
            chunk.put((byte) (thread.isNew ? 1 : 0));
            chunk.putInt(thread.tid);
            chunk.putInt(thread.jiffyDuration);
            chunk.put((byte) thread.priority);
            putString(thread.name);
            assertChunk();
        }
    }

    /// Verify that the robot controller's name complies with R705. We don't record the team
    /// name but rather process it here to avoid embedding Personally Identifiable Information
    /// in the capture when submitting bug reports. It's also used for the default filename, but
    /// that's easily stripped when uploading or sending.
    boolean isCompliantRobotName() {
        // The robot name must be of the form "<number>-RC" or "<number>-<letter>-RC".
        return robotName.matches("\\d+-RC") || robotName.matches("\\d+-[A-Z]-RC");
    }

    /// Serialize the metadata manifest.
    void serializeManifest() {
        manifest.initUnixTimeMs = initDate.getTime(); // Unix time in milliseconds
        manifest.initNanoTime = initNanoTime;
        manifest.startNanoTime = startNanoTime;
        manifest.endNanoTime = endNanoTime;
        manifest.isExcessive = isExcessive;
        manifest.gamepadIsPs4 = gamepadIsPs4;
        manifest.suppressedIssues = sidekick.suppressedIssues.stream().mapToInt(Integer::intValue).toArray();
        manifest.isBlocksOpMode = opMode instanceof BlocksOpMode;
        manifest.isLinearOpMode = opMode instanceof LinearOpMode;
        manifest.isCompliantRobotName = isCompliantRobotName();

        Class<? extends OpMode> klass = opMode.getClass();
        manifest.opModeClass = rootName(klass.getName());
        manifest.opModeName = manifest.opModeClass;
        TeleOp teleOp = klass.getAnnotation(TeleOp.class);
        Autonomous auto = klass.getAnnotation(Autonomous.class);
        if (teleOp != null) {
            if ((teleOp.name() != null) && !teleOp.name().isEmpty()) {
                manifest.opModeName = teleOp.name();
                if ((teleOp.group() != null) && !teleOp.group().isEmpty())
                    manifest.opModeName = teleOp.group() + ": " + manifest.opModeName;
            }
        } else if (auto != null) { // This null check is for unit tests
            if ((auto.name() != null) && !auto.name().isEmpty()) {
                manifest.opModeName = auto.name();
                if ((auto.group() != null) && !auto.group().isEmpty())
                    manifest.opModeName = auto.group() + ": " + manifest.opModeName;
            }
        }

        // Now serialize the resulting manifest. Can't call 'putString' because that limits the
        // string size.
        byte[] data = Sidekick.gson.toJson(manifest).getBytes(UTF8);
        if ((chunkRemaining -= 8) < 0)
            nextChunk();
        chunk.putInt(Signature.MANIFEST);
        chunk.putInt(data.length);
        putBytes(data);
    }

    /// Initialize Lynx module information for Bulk Read processing and for the manifest.
    void initializeLynxModuleInfo() {
        try {
            bulkDataRespField = LynxModule.BulkData.class.getDeclaredField("resp");
            bulkDataRespField.setAccessible(true);
            lynxModuleLastBulkDataField = LynxModule.class.getDeclaredField("lastBulkData");
            lynxModuleLastBulkDataField.setAccessible(true);
        } catch (NoSuchFieldException e) {
            minorError("Bulk read Lynx module");
            return; // ====>
        }

        // Be sure to use the original hardware map to avoid our wrapper!
        Set<String> lynxNames = hardwareMap.originalMap.getAllNames(LynxModule.class);
        if (lynxNames.isEmpty()) {
            minorError("Bulk read Lynx module");
        }

        manifest.lynxes = new LynxJson[lynxNames.size()];
        for (String lynxName: lynxNames) {
            LynxModule module = hardwareMap.originalMap.get(LynxModule.class, lynxName);
            Object bulkCachingLock = Sidekick.getInstanceField(module, "bulkCachingLock", Object.class);
            if ((bulkCachingLock != null) && (lynxModuleMap.size() < MAX_LYNX_COUNT)) {
                // Lynx module state for caching bulk reads:
                LynxModuleState lynxState = new LynxModuleState(bulkCachingLock);
                lynxState.module = module;
                lynxState.id = lynxModuleMap.size();
                lynxModuleMap.put(module, lynxState);

                // Lynx information for the Sidekick app:
                int address = module.getModuleAddress();
                String version = module.getNullableFirmwareVersionString();
                manifest.lynxes[lynxState.id] = new LynxJson(lynxName, address, version != null ? version : "");
            } else {
                minorError("Couldn't prepare for bulk reads");
            }
        }
    }

    /// Initialize to begin capturing.
    void initializeCapture(OpModeManagerImpl opModeManager) {
        assert(Thread.holdsLock(sidekickLock));
        FileWorker.clearSpaceForNewCapture();

        // Initialize the 0th entry of the thread descriptor list to be reserved:
        threadDescriptorList.add(new ThreadDescriptor(0, "reserved", 0, 0, false));
        snapshotThreadsAndJiffies(true);

        // Initialize the file and allocate a chunk for capturing, write the file header, and
        // initialize the archive section:
        sidekick.fileWorker.submit(new FileWorker.OpenMessage(fileNameBase));
        chunk = sidekick.fileWorker.getChunk();
        chunk.put(Header.create(false, startUnixTime, sections));
        sections[Section.ARCHIVE].offset = getOffset();
        chunk.putInt(Signature.ARCHIVE_RECORDS);
        chunkRemaining = chunk.remaining();

        // Replace key opMode objects with proxy implementations:
        if (!(opMode.hardwareMap instanceof SkHardwareMap)) {
            hardwareMap = new SkHardwareMap(opMode.hardwareMap, this, opModeManager);
            opMode.hardwareMap = hardwareMap;
        }
        if (!(opMode.telemetry instanceof Capture.SkTelemetry)) {
            opMode.telemetry = new SkTelemetry(opMode.telemetry);
        }

        initializeLynxModuleInfo(); // Lynx Module info used for Bulk Read processing
        Sidekick.logI(LOGCAT_OP_MODE_INIT + ": " + opMode.getClass().getSimpleName());
        // The capture is now fully prepared!
    }

    /// Stop capturing and save all the metadata.
    void endCapture(String logcatMarkerMessage) {
        synchronized (sidekickLock) {
            // We may have already ended due to time limit or excessive size:
            if (isEnded) {
                return; // ====>
            }

            long startMillis = System.currentTimeMillis(); // Time how long this function takes

            // Record interesting values. The user didn't ask for these queries so mark
            // them as bonus:
            markBonus(true);
            recordSamplerValues(Samplers.instance.queryInterestingSamplers(true));
            recordMotorEndPositions();
            markBonus(false);

            // Mark the end of the opMode and then stop screen and Limelight video recording:
            Sidekick.logI(logcatMarkerMessage);
            Socket.broadcastStopScreenRecord();
            if (limelightCapture != null) {
                limelightCapture.stop();
                if (limelightCapture.hasError) {
                    minorError("Limelight video capture");
                }
            }

            // If the opMode terminated because of an unhandled exception, record it:
            RuntimeException exception = Sidekick.getInstanceField(
                    opMode,"exception", RuntimeException.class);
            if (exception != null) {
                if (beginRecord(RecordId.UNHANDLED_EXCEPTION, 0)) {
                    StringWriter writer = new StringWriter();
                    exception.printStackTrace(new PrintWriter(writer));

                    // Record the exception type, the optional message, and the stack trace:
                    putString(exception.getClass().getName());
                    putString(exception.getMessage() != null ? exception.getMessage() : "");
                    putString(writer.toString(), 4096);
                }
            }

            // Finish off the Archive section:
            endNanoTime = nanoTime();
            if (!hasStarted()) {
                // If the op mode was stopped before Start was pressed, then make all times
                // negative relative to the end time:
                startNanoTime = endNanoTime;
                startUnixTime = System.currentTimeMillis();
            }
            if ((chunkRemaining -= 5) < 0)
                nextChunk();
            chunk.putShort((short) RecordId.END_ARCHIVE);
            putInt24((int) endNanoTime);
            sections[Section.ARCHIVE].size = getOffset() - sections[Section.ARCHIVE].offset;

            // Snapshot the current thread state:
            snapshotThreadsAndJiffies(false);

            // Serialize the Metadata section.
            sections[Section.METADATA].offset = getOffset();
            serializeManifest();
            serializeConfiguration();
            serializeStringTokens();
            serializeSamplerDescriptors();
            serializeDeviceDescriptors();
            serializeSerializerDescriptors();
            serializeDynamicDescriptors(); // Must come last
            serializeThreadDescriptors();
            sections[Section.METADATA].size = getOffset() - sections[Section.METADATA].offset;

            // Serialize Logcat to its own section. This marks the last point where Logcat errors
            // will get recorded into the capture.
            sections[Section.LOGCAT].offset = getOffset();
            serializeLogcat();
            sections[Section.LOGCAT].size = getOffset() - sections[Section.LOGCAT].offset;

            // Queue the last chunk and then close the file:
            CountDownLatch limelightDoneLatch = limelightCapture != null ? limelightCapture.doneLatch : null;
            sidekick.fileWorker.submit(new FileWorker.WriteMessage(chunk));
            sidekick.fileWorker.submit(new FileWorker.CloseMessage(sections,
                    opMode.getClass(), majorError, fileNameBase, startCount, startUnixTime,
                    startNanoTime, endNanoTime, limelightDoneLatch, fileDoneLatch));

            // Disable any further recording on this capture context:
            currentThreadId = 0; /// Set to zero to force [#threadSwitchAndBookkeeping] calls
            isEnded = true;

            Sidekick.logI("Ending the capture took %d ms", System.currentTimeMillis() - startMillis);
        }
    }

    ///---------------------------------------------------------------------------------------------
    /// API entry points below here

    /// Return the original delegate of a wrapped proxy object.
    @SuppressWarnings("unchecked") // Invariant: the wrappers retain the delegate's type
    static <T> T unwrap(T device) {
        if (device instanceof SidekickProxy) {
            return (T) ((SidekickProxy) device).unwrap();
        } else if (device instanceof SkHardwareMap) {
            return (T) ((SkHardwareMap) device).originalMap;
        } else if (device instanceof SkTelemetry) {
            return (T) ((SkTelemetry) device).originalTelemetry;
        } else if (device instanceof SkVoltageSensor) {
            return (T) ((SkVoltageSensor) device).originalSensor;
        } else {
            return device;
        }
    }

    /// Add the contents of an FTC Dashboard canvas to the capture.
    void captureDashboardCanvas(Object dashboardCanvas) {
        recordGraphics(new Graphics(dashboardCanvas));
    }
    void captureInferredDashboardCanvas(Object dashboardCanvas) {
        recordGraphics(new Graphics(dashboardCanvas), CanvasFlags.INFERRED);
    }

    /// Add data from a gamepad input packet to the capture.
    void recordGamepad(byte[] input) {
        final int GAMEPAD_FLOAT_COUNT = 6; // Gamepad data always has 6 floats

        synchronized (sidekickLock) {
            if (isEnded)
                return; // ====>

            // Decode:
            final int headerOffset = RobocolParsable.HEADER_LENGTH;
            ByteBuffer inBuffer = ByteBuffer.wrap(input, headerOffset, input.length - headerOffset);
            byte version = inBuffer.get();
            if (version < 3) {
                minorError("Bad encoded Gamepad version");
                return; // ====>
            }

            int ignoredId = inBuffer.getInt();
            long timestamp = inBuffer.getLong(); // SystemClock.uptimeMillis()
            // Collect all the floats, creating a bitmask to mark the non-zero values:
            float[] floats = new float[GAMEPAD_FLOAT_COUNT];
            int nonzeroMask = 0;
            int payloadSize = 0;
            for (int i = 0; i < GAMEPAD_FLOAT_COUNT; i++) {
                floats[i] = inBuffer.getFloat();
                if (floats[i] != 0.0) {
                    nonzeroMask |= 1 << i;
                    payloadSize += 4;
                }
            }
            int buttons = inBuffer.getInt();
            if (buttons != 0) {
                nonzeroMask |= 1 << GAMEPAD_FLOAT_COUNT;
                payloadSize += 2;
            }
            byte gamepadUser = inBuffer.get(); // GamepadUser
            byte legacyType = inBuffer.get(); // LegacyType

            if ((gamepadUser < 1) || (gamepadUser > 2)) {
                // This case regularly happens when the op mode is shutting down, presumably from a
                // synthetic gamepad message. We don't bother to record it as a warning.
                return; // ====>
            }

            // Remember the gamepad type but don't bother saving it with the gamepad data:
            gamepadIsPs4[gamepadUser - 1] = (legacyType == Gamepad.LegacyType.SONY_PS4.ordinal());

            // Write the capture record without recording the current thread's ID as it will
            // always be a system thread.
            if ((chunkRemaining -= (8 + payloadSize)) < 0) {
                nextChunk();
            }
            chunk.putShort((short) ((gamepadUser == 1) ? RecordId.GAMEPAD1_DATA : RecordId.GAMEPAD2_DATA));
            long tickTime = nanoTime() >> TICK_SHIFT;
            chunk.put((byte) (tickTime >> 16));
            chunk.putShort((short) tickTime);
            chunk.putShort((short) timestamp);

            // To save space, don't bother writing values that are zero:
            chunk.put((byte) nonzeroMask);
            for (int i = 0; i < GAMEPAD_FLOAT_COUNT; i++) {
                if (floats[i] != 0.0) {
                    chunk.putFloat(floats[i]);
                }
            }
            if (buttons != 0) {
                chunk.putShort((short) buttons);
            }
            assertChunk();
        }
    }

    /// Record the occurrence of a Driver Station heartbeat. t0 is the Driver Station's
    /// time and t2 is the Robot Controller's time, both in milliseconds.
    void recordHeartbeat(long t0, long t2) {
        synchronized (sidekickLock) {
            if (beginRecord(RecordId.HEARTBEAT, 2)) {
                chunk.putShort((short) (t2 - t0)); // Track the variability
                assertChunk();
            }
        }
    }

    /// Add the contents of a [Graphics] object to the capture.
    void recordGraphics(Graphics graphics) { recordGraphics(graphics, 0); }
    void recordGraphics(Graphics graphics, int flags) {
        synchronized (sidekickLock) {
            if (beginRecord(RecordId.GRAPHICS, 3)) {
                ByteBuffer buffer = graphics.buffer;
                int size = buffer.position();

                chunk.put((byte) flags);
                chunk.putShort((short) size);
                putBytes(graphics.buffer.array(), size);
                assertChunk();
            }
        }
    }

    /// API to record the robot's current pose on the field.
    void recordRobotPose(Pose2D pose) {
        synchronized (sidekickLock) {
            if (beginRecord(RecordId.ROBOT_POSE, 12)) {
                // Record inches and radians; the app will convert to the preferred units:
                chunk.putFloat((float) pose.getX(DistanceUnit.INCH));
                chunk.putFloat((float) pose.getY(DistanceUnit.INCH));
                chunk.putFloat((float) pose.getHeading(AngleUnit.RADIANS));
                assertChunk();
            }
        }
    }

    /// API to record the robot's current pose on the robot and the field of view.
    void recordCameraInformation(Pose3D pose, double horizontalFieldOfViewDegrees) {
        synchronized (sidekickLock) {
            if (beginRecord(RecordId.CAMERA_INFORMATION, 29)) {
                chunk.put((byte) 0); // Reserved camera identifier
                chunk.putFloat((float) DistanceUnit.INCH.fromUnit(pose.getPosition().unit, pose.getPosition().x));
                chunk.putFloat((float) DistanceUnit.INCH.fromUnit(pose.getPosition().unit, pose.getPosition().y));
                chunk.putFloat((float) DistanceUnit.INCH.fromUnit(pose.getPosition().unit, pose.getPosition().z));
                chunk.putFloat((float) pose.getOrientation().getYaw(AngleUnit.RADIANS));
                chunk.putFloat((float) pose.getOrientation().getPitch(AngleUnit.RADIANS));
                chunk.putFloat((float) pose.getOrientation().getRoll(AngleUnit.RADIANS));
                chunk.putFloat((float) horizontalFieldOfViewDegrees);
            }
        }
    }

    /// API to mark the beginning of a period of no movement. Returns true if an IMU was found.
    boolean beginNoMovement(float rateTolerance) {
        synchronized (sidekickLock) {
            if (noMovement.activeCount++ == 0) {
                Set<String> imuNames = hardwareMap.getAllNames(IMU.class);
                if (!imuNames.isEmpty()) {
                    noMovement.imu = hardwareMap.originalMap.get(IMU.class, imuNames.iterator().next());
                }
                // Record the event:
                if (beginRecord(RecordId.BEGIN_NO_MOVEMENT, 4)) {
                    chunk.putFloat(rateTolerance);
                    assertChunk();
                }
            }

            // Remember the preferred tolerance and get the current rate:
            noMovement.rateTolerance = rateTolerance;
            noMovement.maxRate = Math.max(noMovement.maxRate, noMovement.getImuMaxRate());
        }
        return noMovement.imu != null;
    }

    /// API to mark the ending of a period of no movement.
    boolean endNoMovement() {
        boolean success = (noMovement.imu != null); // True if the maximum rate was within tolerance
        synchronized (sidekickLock) {
            noMovement.maxRate = Math.max(noMovement.maxRate, noMovement.getImuMaxRate());
            success &= (noMovement.maxRate <= noMovement.rateTolerance);
            if ((noMovement.activeCount > 0) && (--noMovement.activeCount == 0)) {
                if (beginRecord(RecordId.END_NO_MOVEMENT, 5)) {
                    chunk.put(success ? (byte) 1 : (byte) 0);
                    chunk.putFloat(noMovement.maxRate);
                    assertChunk();
                }
            }
        }
        return success;
    }

    /// API to mark the beginning/end of a loop.
    void loop() {
        synchronized (sidekickLock) {
            if (beginRecord(RecordId.LOOP, 1)) {
                chunk.put((byte) 0); // Reserved
                assertChunk();
            }
        }
    }

    /// API to record a note into the archive. This is performance critical so it's largely
    /// inlined and with a special case carved off for zero arguments.
    void note(String format, Object... args) {
        synchronized (sidekickLock) {
            if (args.length == 0) {
                if (!beginRecord(RecordId.NOTE_STRING, 0))
                    return; // ====>
                putString(format); // We assume the string is dynamic so don't tokenize
            } else {
                if (Thread.currentThread().getId() != currentThreadId) {
                    if (!threadSwitchAndBookkeeping())
                        return; // ====>
                }
                SchemaKey schemaKey = getSchemaKey(args, false, 0);
                DynamicDescriptor descriptor = varargsDescriptors.get(schemaKey);
                if (descriptor == null) {
                    descriptor = new DynamicDescriptor(schemaKey, args.length);
                }
                if ((chunkRemaining -= (7 + descriptor.recordLength)) < 0) {
                    nextChunk();
                }
                chunk.putShort((short) (descriptor.recordId + VarargsType.NOTE));
                long tickTime = nanoTime() >> TICK_SHIFT;
                chunk.put((byte) (tickTime >> 16));
                chunk.putShort((short) tickTime);
                chunk.putShort(tokenizeString(format)); // Assume it's not a dynamic string so tokenize
                for (int i = 0; i < descriptor.paramPutters.size(); i++) {
                    descriptor.paramPutters.get(i).accept(args[i]);
                }
            }
            assertChunk();
        }
    }

    /// API to create a stopwatch object; returns the internal identifier.
    int createStopwatch(@NonNull String name) {
        synchronized (sidekickLock) {
            int identifier = nextStopwatchId++;
            if (beginRecord(RecordId.CREATE_STOPWATCH, 2)) {
                chunk.putShort((short) identifier);
                putString(name);
                assertChunk();
            }
            return identifier;
        }
    }

    /// API to start a stopwatch.
    void startStopwatch(int id) {
        synchronized (sidekickLock) {
            if (beginRecord(RecordId.STOPWATCH_START, 2)) {
                chunk.putShort((short) id);
                assertChunk();
            }
        }
    }

    /// API to stop a stopwatch.
    void stopStopwatch(int id) {
        synchronized (sidekickLock) {
            if (beginRecord(RecordId.STOPWATCH_STOP, 2)) {
                chunk.putShort((short) id);
                assertChunk();
            }
        }
    }

    /// Helper for recording [Sk#alert] and [Sk#require] varargs records. These are not
    /// as performance critical as [Sk#note] so they employ a common helper function.
    void recordVarargs(int varargsType, String format, Object... args) {
        synchronized(sidekickLock) {
            SchemaKey schemaKey = getSchemaKey(args, false, 0);
            DynamicDescriptor descriptor = varargsDescriptors.get(schemaKey);
            if (descriptor == null) {
                descriptor = new DynamicDescriptor(schemaKey, args.length);
            }
            if (beginRecord(descriptor.recordId + varargsType,
                    descriptor.recordLength + 2)) {
                chunk.putShort(tokenizeString(format)); // Assume it's not a dynamic string so tokenize
                for (int i = 0; i < descriptor.paramPutters.size(); i++) {
                    descriptor.paramPutters.get(i).accept(args[i]);
                }
                assertChunk();

                // Requirements add a string that is the current stack trace:
                if (varargsType == VarargsType.REQUIRE) {
                    StackTraceElement[] elements = Thread.currentThread().getStackTrace();
                    StringBuilder sb = new StringBuilder(256);
                    // Skip: [0] getStackTrace, [1] current(), [2] caller of current()
                    for (int i = 3; i < elements.length; i++) {
                        sb.append(elements[i]).append('\n');
                    }
                    putString(sb.toString());
                }
            }
        }
    }

    /// We wrap the [Telemetry] object with a custom implementation - no Byte Buddy here.
    /// The FTC reference implementation can be found in [TelemetryImpl].
    public class SkTelemetry implements Telemetry, TelemetryInternal {
        final private Telemetry originalTelemetry; // Original telemetry object
        final private SkLog wrapperLog; // Wrapped log object

        /// Wrap the opMode's telemetry object.
        public SkTelemetry(Telemetry original) {
            this.originalTelemetry = original;
            this.wrapperLog = new SkLog(original.log());
        }

        /// After the original call is made, this logs the call and creates the wrapper Item.
        SkItem telemetryAddData(String caption, String format, @NonNull Item originalItem, int lineId, Object... args) {
            synchronized (sidekickLock) {
                SkItem wrappedItem = new SkItem(originalItem, lineId); // Must be under lock
                SchemaKey schemaKey = getSchemaKey(args, false, 0);
                DynamicDescriptor descriptor = varargsDescriptors.get(schemaKey);
                if (descriptor == null) {
                    descriptor = new DynamicDescriptor(schemaKey, args.length);
                }
                byte flags = 0;
                int payload = 6; // byte + short + int24
                if (lineId != 0) { // lineId is 0 for the common case of 'telemetry.addData(...)'
                    flags |= VarargsFlags.ADD_DATA_WITH_LINE_ID;
                    payload += 3; // int24
                }
                if (format != null) {
                    flags |= VarargsFlags.ADD_DATA_WITH_FORMAT;
                    payload += 2; // short
                }
                if (!beginRecord(descriptor.recordId + VarargsType.TELEMETRY_ADD_DATA,
                        payload + descriptor.recordLength))
                    return wrappedItem; // ====>

                chunk.putShort(tokenizeString(caption));
                putInt24(wrappedItem.itemId);
                chunk.put(flags);
                if ((flags & VarargsFlags.ADD_DATA_WITH_LINE_ID) != 0) {
                    putInt24(lineId);
                }
                if ((flags & VarargsFlags.ADD_DATA_WITH_FORMAT) != 0) {
                    chunk.putShort(tokenizeString(format));
                }
                for (int i = 0; i < descriptor.paramPutters.size(); i++) {
                    descriptor.paramPutters.get(i).accept(args[i]);
                }
                assertChunk();
                return wrappedItem;
            }
        }

        /// After the original call is made, this logs the call and creates the wrapper Item.
        /// Flags is SET_VALUE_CONSUMER_UPDATE if update happens from a consumer callback.
        SkItem telemetrySetValue(int flags, SkItem wrappedItem, String format, Object... args) {
            synchronized (sidekickLock) {
                SchemaKey schemaKey = getSchemaKey(args, false, 0);
                DynamicDescriptor descriptor = varargsDescriptors.get(schemaKey);
                if (descriptor == null) {
                    descriptor = new DynamicDescriptor(schemaKey, args.length);
                }

                int payload = 4; // byte + int24
                if (format != null) {
                    flags |= VarargsFlags.SET_VALUE_WITH_FORMAT;
                    payload += 2; // short
                }
                if (!beginRecord(descriptor.recordId + VarargsType.TELEMETRY_SET_VALUE,
                        payload + descriptor.recordLength))
                    return wrappedItem; // ====>

                putInt24(wrappedItem.itemId);
                chunk.put((byte) flags);
                if ((flags & VarargsFlags.SET_VALUE_WITH_FORMAT) != 0) {
                    chunk.putShort(tokenizeString(format));
                }
                for (int i = 0; i < descriptor.paramPutters.size(); i++) {
                    descriptor.paramPutters.get(i).accept(args[i]);
                }
                assertChunk();
                return wrappedItem;
            }
        }

        /// Wrap and capture producer arguments to [Telemetry#addData] and [Telemetry.Item#setValue]
        class ProducerWrapper<T> implements Func<T> {
            Func<T> originalProducer;
            String format; // Can be null
            SkItem wrappedItem;

            // Format can be null.
            ProducerWrapper(Func<T> originalProducer, String format) {
                this.originalProducer = originalProducer;
                this.format = format;
            }

            // Register the wrapped item associated with this producer.
            void setWrapperItem(SkItem wrappedItem) {
                this.wrappedItem = wrappedItem;
            }

            // This is called when the Telemetry log wants the app to generate the value. We
            // translate this into a setValue() call for the archive.
            @Override public T value() {
                T value = originalProducer.value();
                // Log the value the callback generated:
                telemetrySetValue(VarargsFlags.SET_VALUE_PRODUCER_UPDATE, wrappedItem, format, value);
                return value;
            }
        }

        /// Wrap a [Telemetry.Item] object for capture purposes.
        public class SkItem implements Item {
            final private Item originalItem; // Original item object that we're wrapping
            final private int itemId; // Sidekick record identifier
            final private int lineId; // 0 if no parent; parent line's ID otherwise

            // lineId is 0 if no parent, otherwise it's the parent line's ID
            SkItem(Item originalItem, int lineId) {
                this.originalItem = originalItem;
                this.itemId = generateUniqueness();
                this.lineId = lineId;
            }

            @Override public SkItem setValue(String format, Object... args) {
                originalItem.setValue(format, args);
                return telemetrySetValue(0, this, format, args);
            }

            @Override public SkItem setValue(Object value) {
                originalItem.setValue(value);
                return telemetrySetValue(0, this, null, value);
            }

            @Override public <T> SkItem setValue(Func<T> valueProducer) {
                ProducerWrapper<T> producerWrapper = new ProducerWrapper<>(valueProducer, null);
                originalItem.setValue(producerWrapper);
                telemetrySetValue(0, this, null); // Empty set indicates a producer
                producerWrapper.setWrapperItem(this);
                return this;
            }

            @Override public <T> SkItem setValue(String format, Func<T> valueProducer) {
                ProducerWrapper<T> producerWrapper = new ProducerWrapper<>(valueProducer, format);
                originalItem.setValue(producerWrapper);
                telemetrySetValue(0, this, null); // Empty set indicates a producer
                producerWrapper.setWrapperItem(this);
                return this;
            }

            @Override public SkItem setCaption(String caption) {
                originalItem.setCaption(caption);
                synchronized (sidekickLock) {
                    if (beginRecord(RecordId.TELEMETRY_SET_CAPTION, 5)) {
                        putInt24(itemId);
                        chunk.putShort(tokenizeString(caption));
                        assertChunk();
                    }
                }
                return this;
            }

            @Override public SkItem setRetained(@Nullable Boolean retained) {
                originalItem.setRetained(retained);
                synchronized (sidekickLock) {
                    if (beginRecord(RecordId.TELEMETRY_SET_RETAINED, 4)) {
                        putInt24(itemId);
                        chunk.put((byte) (retained == null ? 0 : (retained ? 1 : 0)));
                        assertChunk();
                    }
                }
                return this;
            }

            @Override public SkItem addData(String caption, String format, Object... args) {
                Item originalItem = this.originalItem.addData(caption, format, args);
                return telemetryAddData(caption, format, originalItem, lineId, args);
            }

            @Override public SkItem addData(String caption, Object value) {
                Item originalItem = this.originalItem.addData(caption, value);
                return telemetryAddData(caption, null, originalItem, lineId, value);
            }

            @Override public <T> SkItem addData(String caption, Func<T> valueProducer) {
                ProducerWrapper<T> producerWrapper = new ProducerWrapper<>(valueProducer, null);
                Item originalItem = this.originalItem.addData(caption, producerWrapper);
                SkItem wrappedItem = telemetryAddData(caption, null, originalItem, lineId);
                producerWrapper.setWrapperItem(wrappedItem);
                return wrappedItem;
            }

            @Override public <T> SkItem addData(String caption, String format, Func<T> valueProducer) {
                ProducerWrapper<T> producerWrapper = new ProducerWrapper<>(valueProducer, format);
                Item originalItem = this.originalItem.addData(caption, format, producerWrapper);
                SkItem wrappedItem = telemetryAddData(caption, format, originalItem, lineId);
                producerWrapper.setWrapperItem(wrappedItem);
                return wrappedItem;
            }

            /// Not captured:
            @Override public String getCaption() { return originalItem.getCaption(); }
            @Override public boolean isRetained() { return originalItem.isRetained(); }
        }

        /// Wrap a [Telemetry.Line] object for capture purposes.
        public class SkLine implements Line {
            private final Line originalLine; // Original line object that we're wrapping
            private final int identifier; // Unique identifier for this object

            SkLine(Line original) {
                this.originalLine = original;
                this.identifier = generateUniqueness();
            }

            @Override public SkItem addData(String caption, String format, Object... args) {
                Item originalItem = originalLine.addData(caption, format, args);
                return telemetryAddData(caption, format, originalItem, identifier, args);
            }

            @Override public SkItem addData(String caption, Object value) {
                Item originalItem = originalLine.addData(caption, value);
                return telemetryAddData(caption, null, originalItem, identifier, value);
            }

            @Override public <T> SkItem addData(String caption, Func<T> valueProducer) {
                ProducerWrapper<T> producerWrapper = new ProducerWrapper<>(valueProducer, null);
                Item originalItem = originalLine.addData(caption, producerWrapper);
                SkItem wrappedItem = telemetryAddData(caption, null, originalItem, identifier);
                producerWrapper.setWrapperItem(wrappedItem);
                return wrappedItem;
            }

            @Override public <T> SkItem addData(String caption, String format, Func<T> valueProducer) {
                ProducerWrapper<T> producerWrapper = new ProducerWrapper<>(valueProducer, format);
                Item originalItem = originalLine.addData(caption, format, producerWrapper);
                SkItem wrappedItem = telemetryAddData(caption, format, originalItem, identifier);
                producerWrapper.setWrapperItem(wrappedItem);
                return wrappedItem;
            }
        }

        /// Wrap a [Telemetry.Log] object for capture purposes.
        protected class SkLog implements Log {
            private final Log originalLog;

            SkLog(Log originalLog) {
                this.originalLog = originalLog;
            }

            @Override public void setCapacity(int capacity) {
                originalLog.setCapacity(capacity);
                synchronized (sidekickLock) {
                    if (beginRecord(RecordId.LOG_SET_CAPACITY, 4)) {
                        chunk.putShort((short) capacity);
                        assertChunk();
                    }
                }
            }

            @Override public void setDisplayOrder(DisplayOrder displayOrder) {
                originalLog.setDisplayOrder(displayOrder);
                synchronized (sidekickLock) {
                    if (beginRecord(RecordId.LOG_SET_DISPLAY_ORDER, 1)) {
                        chunk.put((byte) displayOrder.ordinal());
                        assertChunk();
                    }
                }
            }

            @Override public void add(String entry) {
                originalLog.add(entry);
                synchronized (sidekickLock) {
                    if (beginRecord(RecordId.LOG_ADD_STRING, 0)) {
                        putString(entry);
                        assertChunk();
                    }
                }
            }

            @Override public void add(String format, Object... args) {
                originalLog.add(format, args);
                synchronized (sidekickLock) {
                    SchemaKey schemaKey = getSchemaKey(args, false, 0);
                    DynamicDescriptor descriptor = varargsDescriptors.get(schemaKey);
                    if (descriptor == null) {
                        descriptor = new DynamicDescriptor(schemaKey, args.length);
                    }

                    if (beginRecord(descriptor.recordId + VarargsType.LOG_ADD,
                            2 + descriptor.recordLength)) {
                        chunk.putShort(tokenizeString(format));
                        for (int i = 0; i < descriptor.paramPutters.size(); i++) {
                            descriptor.paramPutters.get(i).accept(args[i]);
                        }
                        assertChunk();
                    }
                }
            }

            @Override public void clear() {
                originalLog.clear();
                synchronized (sidekickLock) {
                    if (beginRecord(RecordId.LOG_CLEAR, 0)) {
                        assertChunk();
                    }
                }
            }

            /// Not captured:
            @Override public int getCapacity() { return originalLog.getCapacity(); }
            @Override public DisplayOrder getDisplayOrder() { return null; }
        }

        ////////////////////////////////////////////////////////////////////////////////////////////
        /// Telemetry methods
        @Override public SkItem addData(String caption, String format, Object... args) {
            Item originalItem = originalTelemetry.addData(caption, format, args);
            return telemetryAddData(caption, format, originalItem, 0, args);
        }

        @Override public SkItem addData(String caption, Object value) {
            Item originalItem = originalTelemetry.addData(caption, value);
            return telemetryAddData(caption, null, originalItem, 0, value);
        }

        /// We capture producers as [Telemetry.Item#setValue] calls.
        @Override public <T> SkItem addData(String caption, Func<T> valueProducer) {
            ProducerWrapper<T> producerWrapper = new ProducerWrapper<>(valueProducer, null);
            Item originalItem = originalTelemetry.addData(caption, producerWrapper);
            SkItem wrappedItem = telemetryAddData(caption, null, originalItem, 0);
            producerWrapper.setWrapperItem(wrappedItem);
            return wrappedItem;
        }

        /// We capture producers as [Telemetry.Item#setValue] calls.
        @Override public <T> SkItem addData(String caption, String format, Func<T> valueProducer) {
            ProducerWrapper<T> producerWrapper = new ProducerWrapper<>(valueProducer, format);
            Item originalItem = originalTelemetry.addData(caption, format, producerWrapper);
            SkItem wrappedItem = telemetryAddData(caption, format, originalItem, 0);
            producerWrapper.setWrapperItem(wrappedItem);
            return wrappedItem;
        }

        @Override public boolean removeItem(Item item) {
            synchronized (sidekickLock) {
                SkItem wrappedItem = (SkItem) item;
                if (beginRecord(RecordId.TELEMETRY_REMOVE_ITEM, 3)) {
                    putInt24(wrappedItem.itemId);
                    assertChunk();
                }
            }
            return originalTelemetry.removeItem(item);
        }

        @Override public void clear() {
            originalTelemetry.clear();
            synchronized (sidekickLock) {
                if (beginRecord(RecordId.TELEMETRY_CLEAR, 0)) {
                    assertChunk();
                }
            }
        }

        @Override public void clearAll() {
            originalTelemetry.clearAll();
            synchronized (sidekickLock) {
                if (beginRecord(RecordId.TELEMETRY_CLEAR_ALL, 0)) {
                    assertChunk();
                }
            }
        }

        @Override public void speak(String text) {
            originalTelemetry.speak(text);
            synchronized (sidekickLock) {
                if (beginRecord(RecordId.TELEMETRY_SPEAK, 0)) {
                    putString(text);
                    assertChunk();
                }
            }
        }

        @Override public void speak(String text, String languageCode, String countryCode) {
            originalTelemetry.speak(text, languageCode, countryCode);
            synchronized (sidekickLock) {
                if (beginRecord(RecordId.TELEMETRY_SPEAK, 0)) {
                    putString(text);
                    assertChunk();
                }
            }
        }

        @Override public boolean update() {
            boolean result = originalTelemetry.update();
            synchronized (sidekickLock) {
                if (beginRecord(RecordId.TELEMETRY_UPDATE, 1)) {
                    chunk.put((byte) (result ? 1 : 0));
                    assertChunk();
                }
            }
            return result;
        }

        @Override public SkLine addLine() { return addLine(""); }
        @Override public SkLine addLine(String lineCaption) {
            SkLine wrappedLine = new SkLine(originalTelemetry.addLine(lineCaption));
            synchronized (sidekickLock) {
                if (beginRecord(RecordId.TELEMETRY_ADD_LINE, 3)) {
                    putInt24(wrappedLine.identifier);
                    putString(lineCaption, MAX_STRING_BYTES); // Allow oversized strings
                    assertChunk();
                }
            }
            return wrappedLine;
        }

        @Override public boolean removeLine(Line line) {
            SkLine wrappedLine = (SkLine) line;
            synchronized (sidekickLock) {
                if (beginRecord(RecordId.TELEMETRY_REMOVE_LINE, 3)) {
                    putInt24(wrappedLine.identifier);
                    assertChunk();
                }
            }
            return originalTelemetry.removeLine(line);
        }

        @Override public void setAutoClear(boolean autoClear) {
            originalTelemetry.setAutoClear(autoClear);
            synchronized (sidekickLock) {
                if (beginRecord(RecordId.TELEMETRY_SET_AUTO_CLEAR, 0)) {
                    assertChunk();
                }
            }
        }

        @Override public void setItemSeparator(String itemSeparator) {
            originalTelemetry.setItemSeparator(itemSeparator);
            synchronized (sidekickLock) {
                if (beginRecord(RecordId.TELEMETRY_SET_ITEM_SEPARATOR, 0)) {
                    putString(itemSeparator);
                    assertChunk();
                }
            }
        }

        @Override public void setCaptionValueSeparator(String captionValueSeparator) {
            originalTelemetry.setCaptionValueSeparator(captionValueSeparator);
            synchronized (sidekickLock) {
                if (beginRecord(RecordId.TELEMETRY_SET_CAPTION_VALUE_SEPARATOR, 0)) {
                    putString(captionValueSeparator);
                    assertChunk();
                }
            }
        }

        @Override public void setDisplayFormat(DisplayFormat displayFormat) {
            originalTelemetry.setDisplayFormat(displayFormat);
            synchronized (sidekickLock) {
                if (beginRecord(RecordId.TELEMETRY_SET_DISPLAY_FORMAT, 1)) {
                    chunk.put((byte) displayFormat.ordinal());
                    assertChunk();
                }
            }
        }

        @Override public void setMsTransmissionInterval(int msTransmissionInterval) {
            originalTelemetry.setMsTransmissionInterval(msTransmissionInterval);
            synchronized (sidekickLock) {
                if (beginRecord(RecordId.TELEMETRY_SET_MS_TRANSMISSION_INTERVAL, 2)) {
                    chunk.putShort((short) msTransmissionInterval);
                    assertChunk();
                }
            }
        }

        // Not captured:
        @Override public boolean isAutoClear() { return originalTelemetry.isAutoClear(); }
        @Override public int getMsTransmissionInterval() { return originalTelemetry.getMsTransmissionInterval(); }
        @Override public String getItemSeparator() { return originalTelemetry.getItemSeparator(); }
        @Override public String getCaptionValueSeparator() { return originalTelemetry.getCaptionValueSeparator(); }
        @Override public Object addAction(Runnable action) { return originalTelemetry.addAction(action); }
        @Override public boolean removeAction(Object token) { return originalTelemetry.removeAction(token); }
        @Override public Log log() { return this.wrapperLog; }
        @Override public boolean tryUpdateIfDirty() { return ((TelemetryInternal)originalTelemetry).tryUpdateIfDirty(); }
        @Override public void resetTelemetryForOpMode() { ((TelemetryInternal)originalTelemetry).resetTelemetryForOpMode(); }
    }

    /// SkHardwareMap doesn't wrap the original [HardwareMap] instantiation but rather replaces it
    /// entirely. However, it shares all the public and protected fields of the original.
    public class SkHardwareMap extends HardwareMap {
        HardwareMap originalMap; // Original unhooked HardwareMap
        Capture capture; // Associated capture
        boolean isRecursive; // True if a recursive call (not thread safe but good enough)

        SkHardwareMap(HardwareMap original, Capture capture, OpModeManagerNotifier notifier) {
            super(original.appContext, notifier);
            this.originalMap = original;
            this.capture = capture;

            // Copy all the public and protected fields from the original HardwareMap:
            Class<?> clazz = original.getClass();
            for (Field field : clazz.getDeclaredFields()) {  // scan all fields
                int modifiers = field.getModifiers();
                if (!Modifier.isFinal(modifiers) && !Modifier.isPrivate(modifiers)) { // Can't overwrite final fields
                    try {
                        field.setAccessible(true); // Make protected fields accessible
                        Object value = field.get(original);
                        field.set(this, value);
                    } catch (IllegalAccessException e) {
                        minorError("HardwareMap failure");
                    }
                }
            }

            /// We normally wrap hardware devices with our Sidekick instrumented proxies when
            /// [HardwareMap#get] is called. However, [FtcEventLoopHandler#buildRobotBatteryMsg]
            /// and libraries such as Road Runner bypass get() and directly access the
            /// [HardwareMap#voltageSensor] [DeviceMapping] in order to acquire voltage sensor
            /// instances. As such, we wrap the contents of that DeviceMapping here. Note that
            /// [Sidekick#onOpModePreInit] is guaranteed to have already primed the cache for
            /// VoltageSensor outside the Sidekick lock.
            Map<String, VoltageSensor> map = null;
            try {
                Class<?> deviceMappingClass = original.voltageSensor.getClass();
                Field mapField = deviceMappingClass.getDeclaredField("map");
                mapField.setAccessible(true);

                @SuppressWarnings("unchecked") // SDK guarantee: 'map' field has type Map<String, VoltageSensor>
                Map<String, VoltageSensor> castMap =
                        (Map<String, VoltageSensor>) mapField.get(original.voltageSensor);
                map = castMap;
            } catch (NoSuchFieldException | IllegalAccessException ignored) {}

            if (map != null) {
                for (Map.Entry<String, VoltageSensor> entry : map.entrySet()) {
                    entry.setValue(new SkVoltageSensor(this,
                            unwrap(entry.getValue()), entry.getKey()));
                }
            } else {
                minorError("Voltage sensor");
            }
        }

        /// Register information about a device object for archiving. `originalClass` is usually
        /// an interface like [DcMotorEx] derived from [HardwareDevice] but can actually be a
        /// made up class.
        DeviceClassInfo registerDeviceClassInfo(Class<?> originalClass) {
            // See if a proxy class already exists in our cache, otherwise we'll have to create
            // it. We have a simple list rather than a HashMap because there are always so few
            // entries.
            for (DeviceClassInfo cache: deviceClassArray) {
                if (cache.originalClass == originalClass) {
                    return cache;
                }
            }

            // To save space in the descriptor table, determine the number of devices for this
            // type. Use the 'unsafe' iterable to avoid initializing all the devices:
            int deviceCount = Sidekick.isPC ? 10 : 0;
            for (HardwareDevice device : unsafeIterable()) {
                if (originalClass.isInstance(device)) {
                    deviceCount++;
                }
            }
            assert(!(HardwareDevice.class.isAssignableFrom(originalClass)) || (deviceCount > 0));
            int maxInstances = Math.max(deviceCount, 1); // Always at least one instance

            // Determine the bus type from the device class:
            BusType busType = BusType.OTHER;
            if (DcMotorEx.class.isAssignableFrom(originalClass)) { // MotorType doesn't work
                busType = BusType.MOTOR;
            } else if (hasAnnotation(originalClass, I2cDeviceType.class)) {
                busType = BusType.I2C;
            } else if (hasAnnotation(originalClass, AnalogSensorType.class)) {
                busType = BusType.ANALOG;
            } else if (hasAnnotation(originalClass, DigitalIoDeviceType.class)) {
                busType = BusType.DIGITAL;
            } else if (hasAnnotation(originalClass, ServoType.class)) {
                busType = BusType.SERVO;
            }

            // Create a cache entry::
            DeviceClassInfo classInfo = new DeviceClassInfo();
            classInfo.deviceId = deviceClassArray.size(); // Increment with every new ID
            classInfo.originalClass = originalClass;
            classInfo.busType = busType;
            classInfo.maxInstances = maxInstances;
            classInfo.isBulkReader = DcMotor.class.isAssignableFrom(originalClass) ||
                    AnalogInput.class.isAssignableFrom(originalClass) ||
                    DigitalChannel.class.isAssignableFrom(originalClass);
            classInfo.isPinpoint = GoBildaPinpointDriver.class.isAssignableFrom(originalClass);
            classInfo.isLimelight = Limelight3A.class.isAssignableFrom(originalClass);
            deviceClassArray.add(classInfo);
            return classInfo;
        }

        /// Create a proxy instance.
        @Nullable <T> T instantiateProxy(Class<?> proxyClass, Interceptor.Context context, T originalObject) {
            // Instantiate the proxy instance. We use Objenesis because it allows us to avoid
            // calling the constructor of the original class:
            @SuppressWarnings("unchecked")
            T proxyInstance = (T) Sidekick.objenesis.newInstance(proxyClass);

            // Now that we have the result, remember it and set the context and delegate fields:
            context.wrappedObject = proxyInstance;
            try {
                Field contextField = proxyClass.getDeclaredField(ProxyBuilder.CONTEXT_FIELD);
                contextField.setAccessible(true);
                contextField.set(proxyInstance, context);

                Field delegateField = proxyClass.getDeclaredField(ProxyBuilder.DELEGATE_FIELD);
                delegateField.setAccessible(true);
                delegateField.set(proxyInstance, originalObject);

                return proxyInstance;
            } catch (Exception ignored) {}
            return null;
        }

        /// Wrap a single device object for logging in response to a [HardwareMap#get] request
        /// (or one of the Get variants). We use Byte Buddy to programmatically create a derived
        /// class with all public methods serializing their parameters and forwarding to the
        /// original delegate object to do the actual work.
        ///
        /// Do NOT hold sidekickLock when calling.
        <T> T wrapDevice(@NonNull T originalObject, @NonNull String deviceName,
                 @NonNull Class<? extends T> classOrInterface) {
            if (originalObject instanceof SidekickProxy) {
                return originalObject; // ====> The object is already wrapped!
            }

            Class<?> originalClass = originalObject.getClass();
            deviceName = deviceName.trim();

            /// [ProxyBuilder#primeCache] is extremely slow (hundreds of milliseconds); call it
            /// outside the lock (or have previously called it outside the lock):
            sidekick.proxyBuilder.primeCache(originalClass);
            Class<?> proxyClass = sidekick.proxyBuilder.getCache(originalClass);
            if (proxyClass == null) {
                minorError("No proxy class for %s", originalClass.getSimpleName());
                return originalObject; // ====>
            }

            // Also pre-create proxy classes for any derivative devices associated with this
            // device. We wouldn't want the first call to limelight.getLatestResult() to hang
            // for hundreds of milliseconds while the robot is actually moving:
            if (Servo.class.isAssignableFrom(originalClass)) {
                sidekick.proxyBuilder.primeCache(ServoController.class);
                childIds.put(ServoController.class, ChildId.SERVO_CONTROLLER); // Must match API return type
            } else if (CRServo.class.isAssignableFrom(originalClass)) {
                sidekick.proxyBuilder.primeCache(ServoController.class);
                childIds.put(ServoController.class, ChildId.SERVO_CONTROLLER); // Must match API return type
            } else if (Limelight3A.class.isAssignableFrom(originalClass)) {
                sidekick.proxyBuilder.primeCache(LLResult.class);
                sidekick.proxyBuilder.primeCache(LLStatus.class);
                childIds.put(LLResult.class, ChildId.LL_RESULT);
                childIds.put(LLStatus.class, ChildId.LL_STATUS);
            }

            T proxyInstance; // Proxy instance to be created
            Limelight3A originalLimelight = null; // Original instance if proxying a Limelight
            synchronized(sidekickLock) {
                DeviceClassInfo classInfo = registerDeviceClassInfo(originalClass);

                // Check to see if this device name already exists for this class of device:
                int instanceId = classInfo.deviceNames.indexOf(deviceName);
                if (instanceId != -1) {
                    // The user previous called 'get' for this device; return the same instance:
                    return classOrInterface.cast(classInfo.proxyInstances.get(instanceId)); // ====>
                }

                // Determine the index to use as the instance identifier:
                instanceId = classInfo.deviceNames.size();
                if (instanceId >= classInfo.maxInstances) {
                    minorError("Too many instances of %s: %d", deviceName, instanceId);
                    return originalObject; // ====>
                }

                // Create the context for this particular device instance, then instantiate:
                Interceptor.Context context = new Interceptor.Context(this.capture, originalObject,
                        classInfo, ChildId.NONE, instanceId);
                proxyInstance = instantiateProxy(proxyClass, context, originalObject);
                if (proxyInstance == null) {
                    minorError("Proxy class");
                    return originalObject; // ====>
                }

                // Now that we're guaranteed success, commit the results:
                classInfo.deviceNames.add(deviceName);
                classInfo.proxyInstances.add((HardwareDevice) proxyInstance);

                // Do some device-specific special-case initialization:
                if (originalObject instanceof GoBildaPinpointDriver) {
                    // Record the Pinpoint's firmware version for optimization suggestions:
                    GoBildaPinpointDriver pinpoint = (GoBildaPinpointDriver) originalObject;
                    manifest.pinpointDeviceVersion = pinpoint.getDeviceVersion();
                }

                // If this is a webcam or built-in camera, remember to inform screen recording:
                if (originalObject instanceof CameraName) {
                    manifest.usesCamera = true;
                    usesNonLimelightCamera = true;
                }

                // Do some extra processing for the first Limelight instance we see.
                if ((originalObject instanceof Limelight3A) && (instanceId == 0)) {
                    manifest.usesCamera = true;
                    // Stash the IP address for video capture at Start:
                    InetAddress inetAddress = Sidekick.getInstanceField(
                            originalObject, "inetAddress", InetAddress.class);
                    if (inetAddress != null) {
                        capture.limelightAddress = inetAddress.getHostAddress();
                        // Normally we start a Limelight capture when the Start button is pressed
                        // but sometimes during practice it gets pressed before device initialization
                        // actually completes. If so, start it now:
                        if (hasStarted()) {
                            Sidekick.logI("Starting delayed Limelight capture");
                            startLimelightCapture();
                        }
                    } else {
                        minorError("Couldn't acquire Limelight IP address");
                    }
                    originalLimelight = (Limelight3A) originalObject;
                }
            }

            // Now that we're no longer holding the Sidekick lock, check to see if we should
            // make Limelight calls:
            if (originalLimelight != null) {
                long startMillis = System.currentTimeMillis();
                Limelight3A limelight = (Limelight3A) originalObject;
                try {
                    Method getPipelineMethod = Limelight3A.class.getDeclaredMethod("getPipelineAtIndex", int.class);
                    getPipelineMethod.setAccessible(true);
                    for (int i = 0; i < 10; i++) {
                        JSONObject pipeline = (JSONObject) getPipelineMethod.invoke(limelight, i);
                        if (pipeline != null) {
                            // Note that we're updating this without holding the Sidekick lock:
                            manifest.limelightPipelines[i] = pipeline.toString();
                        }
                    }
                } catch (NoSuchMethodException | IllegalAccessException |
                         InvocationTargetException ignored) {
                    minorError("Couldn't access Limelight pipeline");
                }
                long endMillis = System.currentTimeMillis();
                Sidekick.logI("Limelight initialization took %d millis", endMillis - startMillis);
            }
            return proxyInstance;
        }

        /// Wrap a select class returned from a wrapped [HardwareDevice] object, as when the user
        /// calls servo.getController() for purposes of calling pwmDisable(). Because wrapping
        /// a class with Byte Buddy is so slow, and because children are usually created after
        /// Start has been pressed, we require the child's class to always be pre-created before
        /// getting here. See [deviceChildren].
        <T> T wrapChild(@NonNull T originalObject, Class<?> originalType, DeviceClassInfo classInfo, ChildId childId, int instanceId) {
            if (!(originalObject instanceof SidekickProxy)) {
                Class<?> proxyClass = sidekick.proxyBuilder.getCache(originalType);
                if (proxyClass != null) {
                    // Create the context for this particular device instance and instantiate:
                    Interceptor.Context context = new Interceptor.Context(this.capture,
                            originalObject, classInfo, childId, instanceId);
                    T proxyInstance = instantiateProxy(proxyClass, context, originalObject);
                    if (proxyInstance != null) {
                        return proxyInstance; // ====> Success!
                    }
                }
            }

            // Failure case:
            minorError("wrapChild");
            return originalObject;
        }

        /// Helper for [#hasAnnotation].
        private Class<? extends Annotation> getRepeatableContainer(Class<? extends Annotation> annotation) {
            Repeatable rep = annotation.getAnnotation(Repeatable.class);
            return rep == null ? null : rep.value();
        }

        /// Determine if a class or its superclasses or any of its interfaces has an annotation.
        boolean hasAnnotation(Class<?> klass, Class<? extends Annotation> annotation) {
            Class<?> current = klass;
            while (current != null) {
                // Check direct annotation:
                if (current.isAnnotationPresent(annotation)) {
                    return true;
                }

                // Check repeatable container:
                Class<? extends Annotation> container = getRepeatableContainer(annotation);
                if (container != null && current.isAnnotationPresent(container)) {
                    return true;
                }

                // Check interfaces:
                for (Class<?> interfaceClass: current.getInterfaces()) {
                    if (interfaceClass.isAnnotationPresent(annotation)) {
                        return true;
                    }
                    if (container != null && interfaceClass.isAnnotationPresent(container)) {
                        return true;
                    }
                }
                current = current.getSuperclass();
            }
            return false;
        }

        /// [HardwareMap#get] and all variants returns a wrapped Sidekick instrumented proxy.
        @Override public <T> T get(Class<? extends T> classOrInterface, String deviceName) {
            long nanoStartTime = nanoTime();
            isRecursive = true; // The implementation of get() calls tryGet() - don't record twice
            T device = super.get(classOrInterface, deviceName); // Result is guaranteed non-null
            isRecursive = false; // Not thread safe but good enough
            device = wrapDevice(device, deviceName, classOrInterface);
            recordHardwareMapGet("get", nanoStartTime, classOrInterface, deviceName);
            return device;
        }

        @Override public @Nullable <T> T tryGet(Class<? extends T> classOrInterface, String deviceName) {
            long nanoStartTime = nanoTime();
            T device = super.tryGet(classOrInterface, deviceName);
            if (device == null) {
                return null;
            }
            device = wrapDevice(device, deviceName, classOrInterface);
            // The internal implementation of get() calls tryGet() - don't record twice:
            if (!isRecursive) {
                recordHardwareMapGet("tryGet", nanoStartTime, classOrInterface, deviceName);
            }
            return device;
        }

        @Override public HardwareDevice get(String deviceName) {
            long nanoStartTime = nanoTime();
            HardwareDevice device = super.get(deviceName); // Result is guaranteed non-null
            device = wrapDevice(device, deviceName, HardwareDevice.class);
            recordHardwareMapGet("get", nanoStartTime, device.getClass(), deviceName);
            return device;
        }

        @Override public @Nullable <T> T get(Class<? extends T> classOrInterface, SerialNumber serialNumber) {
            long nanoStartTime = nanoTime();
            T device = super.get(classOrInterface, serialNumber);
            if (device == null) {
                return null;
            }
            String deviceName = SerialNumber.getDeviceDisplayName(serialNumber);
            device = wrapDevice(device, deviceName, classOrInterface);
            recordHardwareMapGet("get", nanoStartTime, classOrInterface, deviceName);
            return device;
        }

        @Override public <T> List<T> getAll(Class<? extends T> classOrInterface) {
            long nanoStartTime = nanoTime();
            List<T> originals = super.getAll(classOrInterface);
            List<T> result = new LinkedList<>();
            for (T device: originals) {
                /// When we call wrapDevice(), we have to supply the device's configuration name.
                /// [HardwareMap#getNamesOf] says there can (rarely) be multiple names for a device.
                /// I have no idea why that would be, so we'll just use the first one, if any:
                Set<String> names = super.getNamesOf((HardwareDevice) device);
                String name = !names.isEmpty() ? names.iterator().next() : "???";

                // We cheesily return a record for each device found:
                result.add(wrapDevice(device, name, classOrInterface));
                recordHardwareMapGet("getAll", nanoStartTime, classOrInterface, name);

                // The first device record gets the actual duration; subsequent device records
                // returned by the call appear with very little consumed time:
                nanoStartTime = nanoTime();
            }
            return result;
        }

        @Override public @NonNull Set<String> getNamesOf(HardwareDevice device) {
            return super.getNamesOf(Sk.unwrap(device));
        }
    }
}
