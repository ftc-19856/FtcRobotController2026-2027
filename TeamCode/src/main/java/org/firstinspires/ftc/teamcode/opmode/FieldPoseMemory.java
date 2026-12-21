package org.firstinspires.ftc.teamcode.opmode;

import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RobotConfig;

import java.util.function.BooleanSupplier;

/** Last valid field coordinates from a running Pedro OpMode, separate for each alliance. */
final class FieldPoseMemory {
    enum Source {
        AUTOMATIC, LIVE_PINPOINT, SAVED, AUTO_START;

        // Resolve again at START so physical motion during INIT isn't lost.
        Source resolve(Pose live, Pose saved, boolean lost) {
            if (this != AUTOMATIC) return this;
            // The last TeleOp lost its position, and Pinpoint may still read a wrong spot that is
            // inside the field. The driver parks on the auto start mark before restarting.
            if (lost) return AUTO_START;
            return !valid(live) && valid(saved) ? SAVED : LIVE_PINPOINT;
        }
    }

    interface Store {
        Pose load(boolean blue);
        void save(boolean blue, Pose pose);
        void clear(boolean blue);
        /** Mark the last autonomous was seeded on, or null. */
        Pose loadStart(boolean blue);
        void saveStart(boolean blue, Pose startOrNull);
        /** Whether the last TeleOp ended without a usable field position. */
        boolean lost();
        void saveLost(boolean lost);
    }

    // On the robot every OpMode that builds one of these installs FieldPosePreferences.
    // Desktop simulations and unit tests run in memory.
    static volatile Store store = new Store() {
        private final Pose[] poses = new Pose[2];
        private final Pose[] starts = new Pose[2];
        private boolean lost;
        public Pose load(boolean blue) { return poses[blue ? 0 : 1]; }
        public void save(boolean blue, Pose pose) { poses[blue ? 0 : 1] = pose; }
        public void clear(boolean blue) { poses[blue ? 0 : 1] = null; }
        public Pose loadStart(boolean blue) { return starts[blue ? 0 : 1]; }
        public void saveStart(boolean blue, Pose start) { starts[blue ? 0 : 1] = start; }
        public boolean lost() { return lost; }
        public void saveLost(boolean lost) { this.lost = lost; }
    };

    /**
     * Forget both alliances' poses. Call at START of an autonomous that cannot seed a known
     * position: the robot was carried to a new spot, so the last saved pose is wrong, and
     * TeleOp's Automatic source would otherwise pick it after a Pinpoint restart.
     */
    static void forgetBoth(HardwareMap hardwareMap) {
        FieldPosePreferences.install(hardwareMap.appContext);
        forgetBoth();
    }

    static void forgetBoth() {
        store.clear(true);
        store.clear(false);
        store.saveStart(true, null);
        store.saveStart(false, null);
        store.saveLost(false);
    }

    private final boolean blue;
    private final BooleanSupplier ready;
    private Localizer autoLocalizer;
    private boolean unseeded;
    private Pose latest;
    private long lastSave;

    FieldPoseMemory(HardwareMap hardwareMap, boolean blue) {
        FieldPosePreferences.install(hardwareMap.appContext);
        this.blue = blue;
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, RobotConfig.PINPOINT);
        ready = () -> pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    FieldPoseMemory(boolean blue, BooleanSupplier ready) {
        this.blue = blue;
        this.ready = ready;
    }

    static boolean valid(Pose pose) {
        // A reset Pinpoint can drift a fraction of an inch away from (0, 0).
        return pose != null && Double.isFinite(pose.heading())
                && pose.x() >= 4 && pose.x() <= 140 && pose.y() >= 4 && pose.y() <= 140;
    }

    Pose saved() {
        Pose pose = store.load(blue);
        return valid(pose) ? pose : null;
    }

    /** Where the last autonomous started, or the given default if none was seeded. */
    Pose autoStart(Pose defaultStart) {
        Pose start = store.loadStart(blue);
        return valid(start) ? start : defaultStart;
    }

    boolean lost() { return store.lost(); }

    /** TeleOp lost its position: the next one starts from the auto start mark. */
    void markLost() {
        latest = null;
        store.clear(blue);
        store.saveLost(true);
    }

    /** TeleOp has a field position again. */
    void clearLost() { store.saveLost(false); }

    // Seed Pinpoint and the backup together, even if STOP comes before the first loop.
    // The robot was carried to its start mark, so both alliances' old poses are wrong now.
    // Without a READY Pinpoint the seed may not reach it, so nothing this run measures can be
    // trusted either: save nothing.
    void startAuto(Localizer localizer, Pose start) {
        localizer.setPose(start);
        forgetBoth();
        // The robot is on this mark whether or not Pinpoint is ready.
        if (valid(start)) store.saveStart(blue, start);
        if (!ready.getAsBoolean() || !valid(start)) {
            unseeded = true;
            return;
        }
        autoLocalizer = localizer;
        record(start);
    }

    // Called after stopping the drivetrain. Updating only the localizer cannot restart a path.
    void finishAuto() {
        if (autoLocalizer == null) return; // Cancelled during INIT.
        try {
            autoLocalizer.update();
            Pose measured = autoLocalizer.pose();
            if (ready.getAsBoolean() && valid(measured)) latest = measured;
        } finally {
            save();
        }
    }

    // Never checkpoint during INIT. Periodic checkpoints cover unexpected power loss.
    void record(Pose pose) {
        if (unseeded || !ready.getAsBoolean() || !valid(pose)) return;
        long now = System.nanoTime();
        boolean first = latest == null;
        latest = pose;
        if (first || now - lastSave >= 1_000_000_000L) {
            save();
            lastSave = now;
        }
    }

    void save() {
        if (latest != null) store.save(blue, latest);
    }
}
