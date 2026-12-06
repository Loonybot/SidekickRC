/// File writer worker thread logic.
///
/// Copyright James Goossen.
package com.loonybot.sidekick;

import static com.loonybot.sidekick.Sidekick.MIN_STORAGE_MBS;
import static com.loonybot.sidekick.Sidekick.SD_CARD_PATH;
import static com.loonybot.sidekick.Sidekick.SUBDIRECTORY;
import static java.lang.System.nanoTime;

import android.os.StatFs;
import android.system.ErrnoException;
import android.system.Os;

import androidx.annotation.NonNull;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;

import java.io.File;
import java.io.FileDescriptor;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.FilenameFilter;
import java.io.IOException;
import java.io.RandomAccessFile;
import java.nio.ByteBuffer;
import java.nio.channels.FileChannel;
import java.text.SimpleDateFormat;
import java.util.Arrays;
import java.util.Calendar;
import java.util.Comparator;
import java.util.Date;
import java.util.LinkedList;
import java.util.List;
import java.util.Locale;
import java.util.Objects;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.TimeUnit;

/// All file writing is handled by this background thread to avoid blocking the primary opMode
/// thread on file I/O. A message queue is employed for the primary thread to enqueue file
/// requests. Android has nice thread message queue support which we don't use so that this
/// code can be tested on the PC.
@SuppressWarnings({"ResultOfMethodCallIgnored", "NonAtomicOperationOnVolatileField"})
class FileWorker {
    /// While actively writing the capture file, we use this extension:
    static final String WORKING_EXTENSION = ".temporary";

    /// The main Sidekick thread communicates to our thread with the following message template.
    static abstract class Message {}

    /// Message to open the capture file. It will use a temporary name that incorporates the current
    /// date and time.
    static class OpenMessage extends Message {
        public final String fileNameBase;
        public OpenMessage(String fileNameBase) {
            this.fileNameBase = fileNameBase;
        }
    }

    /// Message to write a buffer to the capture file.
    static class WriteMessage extends Message {
        final ByteBuffer buffer;
        public WriteMessage(ByteBuffer buffer) {
            this.buffer = buffer;
        }
    }

    /// Message to write the file's header record and close the capture file.
    static class CloseMessage extends Message {
        Section[] sections;
        Class<? extends OpMode> opModeClass;
        boolean majorError;
        String fileNameBase;
        long startUnixTime;
        long startNanoTime;
        long endNanoTime;
        CountDownLatch limelightDoneLatch;
        CountDownLatch fileDoneLatch;
        public CloseMessage(Section[] sections, Class<? extends OpMode> opModeClass, boolean majorError,
                            String fileNameBase, long startUnixTime, long startNanoTime,
                            long endNanoTime, CountDownLatch limelightDoneLatch,
                            CountDownLatch fileDoneLatch) {
            this.sections = sections;
            this.opModeClass = opModeClass;
            this.majorError = majorError;
            this.fileNameBase = fileNameBase;
            this.startUnixTime = startUnixTime;
            this.startNanoTime = startNanoTime;
            this.endNanoTime = endNanoTime;
            this.limelightDoneLatch = limelightDoneLatch;
            this.fileDoneLatch = fileDoneLatch;
        }
    }

    static final double MATCH_TIME_EPSILON = 2.5; // Fudge for considering interval between op modes, seconds
    static final int CHUNK_SIZE = 64*1024; // Size of our working ByteBuffers, in bytes
    static final int PRE_ALLOCATED_CHUNK_COUNT = 4; // Number of pre-allocated chunk ByteBuffers
    static final int MAX_CAPTURE_SIZE = 100*1024*1024; // Stop capturing at 100 MB

    // We prime the wrappers for the following classes using the file worker thread. In addition
    // to having these already in the cache, this act also primes Byte Buddy performance (the first
    // call is always extremely slow due to so much code to JIT). Note that this list cannot include
    // interfaces!
    static final Class<?>[] PRIME_CLASSES = { LynxModule.class, AnalogInput.class };

    ProxyBuilder proxyBuilder; // Byte Buddy proxy builder
    LinkedBlockingQueue<Message> messageQueue = new LinkedBlockingQueue<>(); // Message queue
    ConcurrentLinkedQueue<ByteBuffer> freeBufferPool = new ConcurrentLinkedQueue<>(); // List of available buffers
    volatile static int bytesQueued; // Number of bytes queued for writing, read by SamplerWorker
    volatile static int bytesWritten; // Number of bytes actually written, read by SamplerWorker
    boolean fileError; // True if a file error occurred while writing
    FileOutputStream stream; // Output stream
    FileChannel channel; // Output channel (note that AsynchronousFileChannel is not a win)
    File file; // Output file
    volatile boolean running = true; // True if the worker thread is running
    int captureCount; // Count of completed captures since boot
    String previousFilename = ""; // File name of the preceding capture, if any
    double previousStartSeconds; // Previous start time, in seconds
    boolean previousWasAuto; // True if previous capture (if any) was an Auto

    /// The file worker thread's entry point.
    private void loop() {
        Thread.currentThread().setName(Sidekick.FILE_WORKER_THREAD_NAME);
        Sidekick.instance.beginThread(Sidekick.FILE_WORKER_THREAD_NAME);

        // We take the opportunity now to do some pre-processing in parallel with the primary
        // thread. The first proxy call to Byte Buddy is stupendously slow (presumably because
        // Byte Buddy has a ton of code to JIT compile), whereas subsequent calls are merely
        // extremely slow (still many hundreds of milliseconds). Reduce the user's eventual
        // startup time by pre-creating some proxy classes on this thread before INIT is even
        // pressed.
        for (Class<?> klass: PRIME_CLASSES) {
            proxyBuilder.primeCache(klass);
        }

        // Signal that the priming is done:
        Sidekick.primingDoneSignal.countDown();
        Sidekick.logI("Worker thread ready.");

        // Now run our main file worker loop:
        try {
            while (running) {
                process(messageQueue.take());
            }
        } catch (InterruptedException ignored) {}
    }

    /// Process the next request message in the queue.
    private void process(Message message) {
        try {
            if (message instanceof OpenMessage) {
                open(((OpenMessage) message).fileNameBase);
            } else if (message instanceof WriteMessage) {
                write(((WriteMessage) message).buffer);
            } else if (message instanceof CloseMessage) {
                close((CloseMessage) message);
            }
        } catch (IOException e) {
            Sidekick.logE("File I/O error: %s", e.getMessage());
            fileError = true;
        }
    }

    /// Open the capture file.
    private void open(String fileNameBase) throws IOException {
        // Close any existing stream and reset the error flag:
        closeStream();

        // Give the capture a temporary name until the capture is complete, of the form of
        //     "1234-A-RC [2026-11-25 17.37pm] TeleOp.temporary":
        String path = SUBDIRECTORY + "/" + fileNameBase + WORKING_EXTENSION;
        file = new File(path);
        stream = new FileOutputStream(file);
        channel = stream.getChannel();
        fileError = false;
        bytesWritten = 0;
    }

    /// Append a completed buffer to the capture file.
    private void write(ByteBuffer chunk) throws IOException {
        int byteCount = chunk.position();
        chunk.flip(); // Flip from write-mode to read-mode
        do {
            channel.write(chunk);
        } while (chunk.hasRemaining());
        chunk.clear(); // Clear and switch back to write-mode
        freeBufferPool.offer(chunk);
        bytesWritten += byteCount;
    }

    /// Close the capture stream.
    private void closeStream() {
        try {
            if (channel != null) {
                syncBeforeClose(stream);
                stream.close();
                syncAfterClose(file);
            }
        } catch (IOException ignored) {
            Sidekick.logE("Failed to close file %s", file.getAbsolutePath());
        }

        stream = null;
        channel = null;
        file = null;

        // Free excess buffers from the pool:
        while (freeBufferPool.size() > PRE_ALLOCATED_CHUNK_COUNT) {
            freeBufferPool.poll();
        }
    }

    /// Write the capture's header, close the file, and rename it.
    private void close(CloseMessage message) throws IOException {
        // Write the file header to the beginning of the file and then close the stream.
        ByteBuffer headerBuffer = Header.create(fileError || message.majorError,
                message.startUnixTime, message.sections);
        do {
            channel.write(headerBuffer, 0);
        } while (headerBuffer.hasRemaining());

        float startSeconds = message.startNanoTime / 1e9f;
        double runSeconds = (message.endNanoTime - message.startNanoTime) / 1e9f;

        File captureFile = file; /// Grab a reference before [#closeStream()] nulls it
        closeStream();

        // Apply a heuristic to determine if this is a match TeleOp. We key off two clues:
        // 1) TeleOp always officially starts 38 seconds after the Autonomous, 2) the robot
        // is always off before the Autonomous is run for the first time. We could also
        // check if the TeleOp was about 120 seconds in length, but that would rule out
        // crashes during match TeleOps, so we tolerate some false positives. Sorry we don't
        // detect a match if the team doesn't run an autonomous at all - checking only for
        // TeleOp length would definitely generate too many false positives during practices,
        // considering that we cap capture lengths to 121 seconds.
        boolean isTeleOp = message.opModeClass.isAnnotationPresent(TeleOp.class);
        String matchNameSuffix = "";
        if ((isTeleOp) && (captureCount == 1) && (previousWasAuto)) {
            double secondsBetweenStarts = startSeconds - previousStartSeconds;
            if (Math.abs(secondsBetweenStarts - 38) < MATCH_TIME_EPSILON) {
                // Yes, this capture is for a match TeleOp and the preceding capture was
                // for a match Autonomous:
                int matchNumber = Sidekick.instance.incrementMatchCount();
                matchNameSuffix = String.format(Locale.US, " • Match #%d", matchNumber);

                // Rename the preceding autonomous capture to add "Match":
                File previousFile = new File(SUBDIRECTORY, previousFilename);
                String newName = previousFilename.replace(".sidekick", matchNameSuffix + ".sidekick");
                if (!previousFile.renameTo(new File(SUBDIRECTORY, newName))) {
                    Sidekick.logE("Couldn't rename preceding auto");
                }
            }
        }

        // Once the capture file is renamed in the step below, the capture will be immediately
        // available for download by the Sidekick app, including all companion files (namely
        // the Limelight capture file). We need to ensure here that all companion files are
        // also complete - except for the screen recording file that is synchronized on download.
        if (message.limelightDoneLatch != null) {
            try {
                message.limelightDoneLatch.await(5, TimeUnit.SECONDS);
            } catch (InterruptedException ignored) {
                Thread.currentThread().interrupt();
            }
        }

        String fileName = createFinalCaptureName(message.fileNameBase, runSeconds, matchNameSuffix);

        // Override the file name with the user's preferred name, if any. NOTE: Companion
        // files are not renamed, so data may be lost. For test purposes only.
        if (!Sidekick.instance.captureName.isEmpty()) {
            fileName = Sidekick.instance.captureName;
            Sidekick.instance.captureName = "";
            new File(SUBDIRECTORY, fileName).delete(); // Delete any old capture of this name
        }

        // Our final step is to rename the temporary capture to its final name. Once this happens,
        // the capture can be immediately downloaded by the app.
        if (!captureFile.renameTo(new File(SUBDIRECTORY, fileName))) {
            Sidekick.logE("Couldn't rename saved capture when closing.");
            fileError = true;
        }

        // Signal that the file is completely written:
        message.fileDoneLatch.countDown();

        captureCount++;
        if (!fileError) {
            // We successfully saved the capture!
            previousWasAuto = !isTeleOp;
            previousFilename = fileName;
            previousStartSeconds = startSeconds;

            double closeMilliseconds = (nanoTime() - message.endNanoTime) * 1e-6;
            Sidekick.logI("The capture was saved in %.1f ms with a size of %,d bytes!",
                    closeMilliseconds, FileWorker.bytesQueued);
        } else {
            // This capture isn't usable so clean up:
            previousWasAuto = false;
            previousFilename = "";
            previousStartSeconds = 0;
        }
    }

    ///---------------------------------------------------------------------------------------------
    /// Static helpers.

    /// Create the capture's base file name in the form: "1234-A-RC [2026-11-25 17.37pm] TeleOp"
    static String createBaseCaptureName(@NonNull String robotName, @NonNull OpMode opMode, @NonNull Date date) {
        //noinspection deprecation
        if (date.getYear() + 1900 < Sidekick.INVALID_YEAR_THRESHOLD) {
            // We don't know the current time and date (as can happen when the Control Hub isn't
            // connected to a Driver Station). To at least allow the order of the captures to
            // be inferred, increment the day by one on every occurrence. The year will be 1970.
            int epochCaptureCount = Sidekick.instance.incrementEpochCaptureCount();
            Calendar calendar = Calendar.getInstance();
            calendar.set(Calendar.YEAR, 1970); // Epoch year
            calendar.set(Calendar.MONTH, Calendar.JANUARY);
            calendar.set(Calendar.DAY_OF_MONTH, 1);
            calendar.add(Calendar.DAY_OF_YEAR, epochCaptureCount);
            date = calendar.getTime();
        }
        SimpleDateFormat dateFormatter = new SimpleDateFormat("yyyy-MM-dd HH.mmaa", Locale.US);
        return String.format(Locale.US, "%s [%s] %s",
                robotName, dateFormatter.format(date).toLowerCase(), opMode.getClass().getSimpleName());
    }

    /// Create the final filename in the form:
    ///     "1234-A-RC [2026-11-25 17.37pm] TeleOp [176s] Match #1.sidekick":
    static String createFinalCaptureName(String baseName, double runSeconds, String matchNameSuffix) {
        return String.format(Locale.US, "%s [%.0fs]%s.sidekick", baseName, runSeconds, matchNameSuffix);
    }

    /// Get the base name from the final capture name. Converts
    ///     "1234-A-RC [2026-11-25 17.37pm] TeleOp [176s] Match #1.sidekick"
    /// to
    ///     "1234-A-RC [2026-11-25 17.37pm] TeleOp".
    /// For "Incomplete" captures with no duration, it returns the name unchanged.
    static String getBaseNameFromCaptureName(String captureName) {
        // If there's only one bracket, it means there's no duration, so we return the complete name.
        int firstBracketIndex = captureName.indexOf(" [");
        int lastBracketIndex = captureName.lastIndexOf(" [");
        if (firstBracketIndex == lastBracketIndex) {
            return captureName; // If no brackets or only one, return the complete name
        }
        return captureName.substring(0, lastBracketIndex);
    }

    /// Delete the oldest captures (.sidekick and companion files) until there's sufficient space
    /// for a new capture.
    static void clearSpaceForNewCapture() {
        StatFs stat = new StatFs(Sidekick.SD_CARD_PATH);
        File sidekickDirectory = new File(Sidekick.SUBDIRECTORY);

        // Get all files in the sidekick directory, not just .sidekick files. We don't delete
        // by .sidekick and its companion files in case some companion files should have to get
        // left behind after the .sidekick file is gone.
        File[] sidekickFiles = sidekickDirectory.listFiles();
        if (sidekickFiles != null) {
            // Sort the files by modified time, oldest first:
            Arrays.sort(sidekickFiles, Comparator.comparingLong(File::lastModified));

            // We only perform retention-based deletion if the current year is reasonable. The
            // year will be 1969 or 1970 if the robot hasn't received the current date and time 
            // from the Driver Station yet.
            if (Calendar.getInstance().get(Calendar.YEAR) > Sidekick.INVALID_YEAR_THRESHOLD) {
                int retentionDays = Sidekick.instance.retentionDays;
                long cutoffMillis = System.currentTimeMillis() - retentionDays * 24L * 60L * 60L * 1000L;
                for (File f : sidekickFiles) {
                    long lastModified = f.lastModified();
                    if ((lastModified != 0) && (lastModified < cutoffMillis)) {
                        Sidekick.logI("Deleting " + f.getName());
                        f.delete();
                    }
                }
            }

            // Now if that wasn't enough, delete the oldest files in the Sidekick directory until
            // there's sufficient space:
            for (File f: sidekickFiles) {
                if (stat.getAvailableBytes() >= MIN_STORAGE_MBS*1024*1024)
                    break; // ====>
                Sidekick.logI("Deleting " + f.getName());
                f.delete();
            }
        }
    }

    /// Touch a file to update its modified time.
    static void touchFile(File file) {
        // Update the file's last modified time manually because calling
        // file.setLastModified() doesn't work on the SD card file system.
        try {
            RandomAccessFile raf = new RandomAccessFile(file, "rw");
            raf.setLength(raf.length());
            raf.close();
        } catch (IOException ignored) {
            Sidekick.logE("Couldn't touch file %s", file.getName());
        }
    }

    /// Files that are created without a Driver Station connection have an 'epoch'
    /// timestamp of 1969 or 1970. That doesn't work well with our logic for deleting old
    /// captures. As such, we update any such files to have a current timestamp once we
    /// get notified of the current time and date.
    static boolean touchEpochFiles() {
        int currentYear = Calendar.getInstance().get(Calendar.YEAR);
        if (currentYear < Sidekick.INVALID_YEAR_THRESHOLD) {
            // The Driver Station hasn't told us the current date and time yet:
            return false;
        }

        // Loop through every file in the Sidekick subdirectory and if its modified year is
        // before INVALID_YEAR_THRESHOLD, touch the file to update its modified time.
        File directory = new File(Sidekick.SUBDIRECTORY);
        File[] files = directory.listFiles();
        if (files != null) {
            // Sort the files by name so that they're touched in order.
            Arrays.sort(files, Comparator.comparing(File::getName));
            for (File file : files) {
                Calendar cal = Calendar.getInstance();
                cal.setTimeInMillis(file.lastModified());
                int fileYear = cal.get(Calendar.YEAR);
                if (fileYear < Sidekick.INVALID_YEAR_THRESHOLD) {
                    Sidekick.logI("Touching %s", file.getName());
                    touchFile(file);
                }
            }
        }
        return true;
    }

    /// Get a list of Sidekick files, sorted by last modified time, where the newest is last.
    /// Handles captures created when the robot hadn't received the current date and time from
    /// the Driver Station, and they haven't subsequently been updated by [#touchEpochFiles()].
    static List<File> getCaptureFiles() {
        File directory = new File(Sidekick.SUBDIRECTORY);
        FilenameFilter filter = (dir, name) -> name.endsWith(".sidekick");
        File[] array = directory.listFiles(filter);
        if (array == null) {
            array = new File[0];
        }

        // Separate into two lists based on whether the file's year is before INVALID_YEAR_THRESHOLD.
        List<File> invalidYears = new LinkedList<>();
        List<File> validYears = new LinkedList<>();
        for (File file : array) {
            Calendar cal = Calendar.getInstance();
            cal.setTimeInMillis(file.lastModified());
            int fileYear = cal.get(Calendar.YEAR);
            if (fileYear < Sidekick.INVALID_YEAR_THRESHOLD) {
                invalidYears.add(file);
            } else {
                validYears.add(file);
            }
        }

        // Sort the files with valid timestamps by lastModified():
        validYears.sort(Comparator.comparingLong(File::lastModified));

        // Sort the files with invalid timestamps by name:
        invalidYears.sort(Comparator.comparing(File::getName));

        // Combine the files, with the invalid years last because they're the newest:
        List<File> combined = new LinkedList<>();
        combined.addAll(validYears);
        combined.addAll(invalidYears);
        return combined;
    }

    /// Flush before closing to guard against data loss when the robot is turned off. This
    /// ensures the file's contents are saved to storage.
    static void syncBeforeClose(FileOutputStream stream) {
        try {
            // Ensure the file inode + initial data are durable:
            stream.getFD().sync();
            // Native-level sync (FTC Android sometimes needs this):
            Os.fsync(stream.getFD());
        } catch (IOException | ErrnoException e) {
            Sidekick.logE("File durability sync failed: %s", e.getMessage());
        }
    }

    /// Flush after closing for further durability. This ensures the *directory* entry is flushed.
    static void syncAfterClose(File file) {
        File parent = Objects.requireNonNull(file.getParentFile());
        FileDescriptor dirFd = null;
        try {
            // Ensure the directory entry is durable:
            final int O_DIRECTORY = 524288; // Linux constant, 02000000 octal
            dirFd = Os.open(parent.getAbsolutePath(), O_DIRECTORY, 0);
            Os.fsync(dirFd);
        } catch (ErrnoException e) {
            Sidekick.logE("Directory durability sync failed: %s", e.getMessage());
        } finally {
            if ((dirFd != null) && (dirFd.valid())) {
                try {
                    Os.close(dirFd);
                } catch (ErrnoException ignored) {}
            }
        }
    }

    ///---------------------------------------------------------------------------------------------
    /// Everything below is callable from other threads.

    /// Start the worker thread and pre-allocate some buffers.
    FileWorker(ProxyBuilder proxyBuilder) {
        this.proxyBuilder = proxyBuilder;
        new Thread(this::loop).start();
        for (int i = 0; i < PRE_ALLOCATED_CHUNK_COUNT; i++) {
            freeBufferPool.offer(ByteBuffer.allocateDirect(CHUNK_SIZE));
        }
    }

    /// Submit a message to the worker thread.
    void submit(Message message) {
        if (message instanceof OpenMessage) {
            bytesQueued = 0;
        }
        if (message instanceof WriteMessage) {
            bytesQueued += ((WriteMessage) message).buffer.position();
        }
        messageQueue.offer(message);
    }

    /// From the caller's perspective, write and flip a ByteBuffer chunk so that it can be
    /// immediately reused. Under the covers, we queue the buffer for write by the
    /// asynchronous file worker thread. We return a previously queued chunk that was
    /// successfully written and now free, if any; otherwise, we allocate a new buffer and
    /// return that. We don't worry about backpressure causing too much ByteBuffer memory
    /// to be allocated, as we control for that with the excessive-capture-size check
    /// where [FileWorker#MAX_CAPTURE_SIZE] is the (approximate) upper-limit for amount of
    /// memory allocated.
    ByteBuffer writeAndFlipChunk(ByteBuffer chunk) {
        submit(new WriteMessage(chunk));
        return getChunk();
    }

    /// Get a free ByteBuffer chunk.
    ByteBuffer getChunk() {
        ByteBuffer chunk = freeBufferPool.poll();
        if (chunk == null) {
            chunk = ByteBuffer.allocateDirect(CHUNK_SIZE);
        }
        return chunk;
    }

    /// Return the total number of bytes queued.
    int getBytesQueued() {
        return bytesQueued;
    }

    /// Return true if the capture has grown excessively large and should be ended.
    boolean isExcessive() {
        return bytesQueued > MAX_CAPTURE_SIZE;
    }

    /// Copy the most recent Logcat data files to a temporary file. This will be up to 8 MB in size
    /// because the FTC code rotates the log every 4 MB, and we save the currently active log file
    /// as well as the previous one.
    static boolean snapshotSystemLogcat(File outputTemp) {
        File active = new File(SD_CARD_PATH + "/robotControllerLog.txt");
        File rotated = new File(SD_CARD_PATH + "/robotControllerLog.txt.1");
        if (!active.exists() && !rotated.exists()) {
            return false; // ====>
        }
        try {
            try (FileOutputStream out = new FileOutputStream(outputTemp);
                 FileChannel outChannel = out.getChannel()) {

                // 1. Copy the most recently rotated file first:
                if (rotated.exists()) {
                    try (FileInputStream in = new FileInputStream(rotated);
                         FileChannel inChannel = in.getChannel()) {
                        outChannel.transferFrom(inChannel, outChannel.size(), inChannel.size());
                    }
                }

                // 2. Append the active file:
                if (active.exists()) {
                    try (FileInputStream in = new FileInputStream(active);
                         FileChannel inChannel = in.getChannel()) {
                        outChannel.transferFrom(inChannel, outChannel.size(), inChannel.size());
                    }
                }
            }
            return true;
        } catch (IOException ignored) {
            return false;
        }
    }

    /// Create a capture file that contains only Logcat data from the system's log. This is a
    /// different implementation than [Capture#serializeLogcat] because we can't query the log
    /// about the previous boot - we have to copy from the system log files instead.
    static void saveOnlySystemLogcat(String captureFileName) {
        Sidekick.logI("Saving system Logcat as '%s' after unexpected shutdown", captureFileName);

        Section[] sections = new Section[Section.COUNT];
        for (int i = 0; i < Section.COUNT; i++) {
            sections[i] = new Section(0, 0);
        }

        File temporaryLogcatFile = new File(Sidekick.TEMP_LOGCAT_FILE);
        if (!snapshotSystemLogcat(temporaryLogcatFile)) {
            Sidekick.logE("Couldn't save Logcat #1");
            return; // ====>
        }

        // Initialize the subsection header:
        int logcatFileLength = (int) temporaryLogcatFile.length();
        ByteBuffer subsectionHeader = ByteBuffer.allocate(8);
        subsectionHeader.putInt(Signature.LOGCAT); // Logcat subsection within the archive section
        subsectionHeader.putInt(logcatFileLength);
        subsectionHeader.flip();

        // Create the capture header contents with the LOGCAT subsection header positioned
        // immediately following the capture header:
        int headerSize = Header.SIZE;
        sections[Section.LOGCAT] = new Section(headerSize, subsectionHeader.limit() + logcatFileLength);
        ByteBuffer captureHeader = Header.create(true, 0, sections);

        File captureFile = new File(Sidekick.SUBDIRECTORY, captureFileName);
        try {
            try (FileOutputStream outStream = new FileOutputStream(captureFile);
                 FileInputStream inStream = new FileInputStream(temporaryLogcatFile);
                 FileChannel outChannel = outStream.getChannel();
                 FileChannel in = inStream.getChannel()) {

                outChannel.write(captureHeader);
                outChannel.write(subsectionHeader);
                in.transferTo(0, logcatFileLength, outChannel); // Append the Logcat file
                FileWorker.syncBeforeClose(outStream); // Flush to storage part 1
            }
            FileWorker.syncAfterClose(captureFile); // Flush to storage part 2
        } catch (IOException exception) {
            Sidekick.logE("Couldn't save Logcat #2: %s", exception.getMessage());
        }
        temporaryLogcatFile.delete();

        // Just in case touchEpochFiles() got called while we were saving the Logcat,
        // touch the capture file to update its modified time.
        touchFile(captureFile);
    }

    /// This function is called at boot time to clean up any leftover files from a capture
    /// that was previously in progress but which got interrupted. Such interruptions can be
    /// from power cycling the robot before STOP is pressed, or spontaneous reboots. In such
    /// cases, the Sidekick capture data can't be recovered as too much data was held in memory
    /// and thereby lost. However, Logcat data is still available, although it might not be
    /// fully complete if the file system did not have had time to save the latest data.
    static void cleanupCaptureSubdirectory() {
        // Create the Sidekick subdirectory if necessary:
        File subdirectory = new File(Sidekick.SUBDIRECTORY);
        if (!subdirectory.exists()) {
            if (!subdirectory.mkdirs()) {
                Sidekick.logE("Couldn't create subdirectory");
            }
        }

        // Get the newest unfinished capture file in Sidekick's subdirectory, if any:
        File newestIncompleteFile = null;
        File[] fileList = new File(Sidekick.SUBDIRECTORY).listFiles();
        if (fileList != null) {
            for (File file: fileList) {
                if (file.getName().endsWith(WORKING_EXTENSION)) {
                    if (newestIncompleteFile == null) {
                        newestIncompleteFile = file;
                    } else if (file.lastModified() > newestIncompleteFile.lastModified()) {
                        newestIncompleteFile = file;
                    }
                }
            }

            // If we found an unfinished capture file, then create a new complete capture file that
            // contains only a LOGCAT section, and within that only a LOGCAT subsection:
            if ((newestIncompleteFile != null) && (newestIncompleteFile.exists()) && (newestIncompleteFile.isFile())) {
                // For the capture file, use the same name as 'logcatFile' but with the extension
                // " • Incomplete.sidekick" as the end in place of ".temporary":
                String captureFileName = newestIncompleteFile.getName().replaceAll(
                        "\\" + WORKING_EXTENSION + "$", " • Incomplete.sidekick");

                // At this point, the Driver Station likely hasn't told the Control Hub the current
                // time and date so this will be created with a 1970 timestamp. SampleWorker
                // will update the timestamp once a current time and date are received from the
                // Drive Station.
                saveOnlySystemLogcat(captureFileName);
            }

            // Now delete all the files in the Sidekick subdirectory that end in ".temporary":
            for (File file: fileList) {
                if (file.getName().endsWith(WORKING_EXTENSION)) {
                    file.delete();
                }
            }
        }
    }
}
