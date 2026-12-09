package frc.robot.utils;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Hertz;
import static edu.wpi.first.units.Units.Seconds;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.Constants;

public class ManagedTalonFX extends TalonFX {

    private static final List<Motor> registered = new ArrayList<>();
    private static final double totalMaxAmpDraw = Constants.Config.totalCurrentLimit.in(Amps);
    private static final double minAmpChange = Constants.Config.minChangeCurrent;
    private static final double syncInterval = Constants.Config.sync.in(Seconds);

    private static final Priority[] SHED_ORDER = {
        Priority.LOW, Priority.NORMAL, Priority.CRITICAL, Priority.DRIVETRAIN
    };
    private static final Priority[] RESTORE_ORDER = {
        Priority.DRIVETRAIN, Priority.CRITICAL, Priority.NORMAL, Priority.LOW
    };
    private static final double RESTORE_MARGIN_AMPS = 5.0;
    private static final double MAX_RESTORE_STEP_AMPS = 5.0;

    public final double minCurrentLimitAmps;
    public final double maxCurrentLimitAmps;
    private double currentLimitAmps;
    private double appliedCurrentLimitAmps;
    private double lastSyncTimestamp = 0.0;

    private final CurrentLimitsConfigs persistentCurrentLimits = new CurrentLimitsConfigs();

    private record Motor(Priority priority, ManagedTalonFX motor) {}

    public enum Priority {
        DRIVETRAIN,
        CRITICAL,
        NORMAL,
        LOW
    }

    public ManagedTalonFX(int deviceId, Priority priority, Current minCurrentLimit, Current maxCurrentLimit) {
        this(deviceId, "", priority, minCurrentLimit, maxCurrentLimit);
    }

    public ManagedTalonFX(int deviceId, String bus, Priority priority, Current minCurrentLimit, Current maxCurrentLimit) {
        super(deviceId, bus);
        this.minCurrentLimitAmps = minCurrentLimit.in(Amps);
        this.maxCurrentLimitAmps = maxCurrentLimit.in(Amps);
        this.currentLimitAmps = this.maxCurrentLimitAmps;
        this.appliedCurrentLimitAmps = this.maxCurrentLimitAmps;

        registered.add(new Motor(priority, this));
        registered.sort(Comparator.comparingInt(m -> m.priority().ordinal()));

        double updateHz = Constants.Config.cycleFrequency.in(Hertz);
        this.getSupplyCurrent().setUpdateFrequency(updateHz);

        persistentCurrentLimits
            .withSupplyCurrentLimitEnable(true)
            .withSupplyCurrentLimit(this.maxCurrentLimitAmps);

        this.getConfigurator().apply(persistentCurrentLimits);
        this.lastSyncTimestamp = Timer.getFPGATimestamp();
    }

    private void syncPersistentFields(CurrentLimitsConfigs baseLimits) {
        persistentCurrentLimits.StatorCurrentLimit = baseLimits.StatorCurrentLimit;
        persistentCurrentLimits.StatorCurrentLimitEnable = baseLimits.StatorCurrentLimitEnable;
        persistentCurrentLimits.SupplyCurrentLowerLimit = baseLimits.SupplyCurrentLowerLimit;
        persistentCurrentLimits.SupplyCurrentLowerTime = baseLimits.SupplyCurrentLowerTime;
        persistentCurrentLimits.SupplyCurrentLimitEnable = true;
        persistentCurrentLimits.SupplyCurrentLimit = currentLimitAmps;
    }

    public void configureCurrentLimits(CurrentLimitsConfigs baseLimits) {
        syncPersistentFields(baseLimits);

        this.getConfigurator().apply(persistentCurrentLimits);
        this.appliedCurrentLimitAmps = currentLimitAmps;
        this.lastSyncTimestamp = Timer.getFPGATimestamp();
    }

    public void applyManagedConfiguration(TalonFXConfiguration fullConfig) {
        syncPersistentFields(fullConfig.CurrentLimits);
        fullConfig.CurrentLimits = persistentCurrentLimits;

        this.getConfigurator().apply(fullConfig);
        this.appliedCurrentLimitAmps = currentLimitAmps;
        this.lastSyncTimestamp = Timer.getFPGATimestamp();
    }

    public static void reset() {
        registered.clear();
    }

    public static void manage() {
        int count = registered.size();
        if (count == 0) return;

        // 1. Measure total current draw (clamp negative readings to 0)
        double totalDrawAmps = 0.0;
        for (int i = 0; i < count; i++) {
            double draw = Math.max(0.0, registered.get(i).motor().getSupplyCurrent().getValue().in(Amps));
            totalDrawAmps += draw;
        }

        // 2. Restrict current when over budget
        if (totalDrawAmps > totalMaxAmpDraw) {
            double excessAmps = Math.max(0.0, totalDrawAmps - totalMaxAmpDraw);

            for (Priority priority : SHED_ORDER) {
                if (excessAmps <= 0.0) break;

                // Sum available reduction capacity across all motors in this priority group
                double totalAvailableReduction = 0.0;
                for (int i = 0; i < count; i++) {
                    Motor entry = registered.get(i);
                    if (entry.priority() == priority) {
                        ManagedTalonFX motor = entry.motor();
                        double available = Math.max(0.0, motor.currentLimitAmps - motor.minCurrentLimitAmps);
                        totalAvailableReduction += available;
                    }
                }

                if (totalAvailableReduction <= 0.0) continue;

                // Cap group reduction to what the group can actually provide
                double groupReduction = Math.min(excessAmps, totalAvailableReduction);

                for (int i = 0; i < count; i++) {
                    Motor entry = registered.get(i);
                    if (entry.priority() == priority) {
                        ManagedTalonFX motor = entry.motor();
                        double available = Math.max(0.0, motor.currentLimitAmps - motor.minCurrentLimitAmps);
                        if (available <= 0.0) continue;

                        double proportionalCut = groupReduction * (available / totalAvailableReduction);
                        double actualCut = Math.min(available, proportionalCut);
                        motor.currentLimitAmps = Math.max(motor.minCurrentLimitAmps, motor.currentLimitAmps - actualCut);
                    }
                }

                excessAmps = Math.max(0.0, excessAmps - groupReduction);
            }
        }
        // 3 & 4. Restore current when sufficiently below budget (5A hysteresis margin)
        else if (totalDrawAmps < totalMaxAmpDraw - RESTORE_MARGIN_AMPS) {
            double headroomAmps = Math.max(0.0, totalMaxAmpDraw - totalDrawAmps);

            for (Priority priority : RESTORE_ORDER) {
                if (headroomAmps <= 0.0) break;

                boolean groupFullyRestored = true;

                for (int i = 0; i < count; i++) {
                    Motor entry = registered.get(i);
                    if (entry.priority() != priority) continue;

                    ManagedTalonFX motor = entry.motor();
                    double roomToGrow = Math.max(0.0, motor.maxCurrentLimitAmps - motor.currentLimitAmps);

                    if (roomToGrow > 0.0) {
                        if (headroomAmps > 0.0) {
                            double restore = Math.min(headroomAmps, Math.min(roomToGrow, MAX_RESTORE_STEP_AMPS));
                            motor.currentLimitAmps = Math.min(motor.maxCurrentLimitAmps, motor.currentLimitAmps + restore);
                            headroomAmps = Math.max(0.0, headroomAmps - restore);
                        }

                        if (motor.currentLimitAmps < motor.maxCurrentLimitAmps) {
                            groupFullyRestored = false;
                        }
                    }
                }

                // Do not restore lower-priority groups until this group is completely restored
                if (!groupFullyRestored) break;
            }
        }

        // 5. Clamp and conditionally apply current limits
        double now = Timer.getFPGATimestamp();

        for (int i = 0; i < count; i++) {
            ManagedTalonFX motor = registered.get(i).motor();
            double targetAmps = MathUtil.clamp(
                motor.currentLimitAmps,
                motor.minCurrentLimitAmps,
                motor.maxCurrentLimitAmps
            );
            motor.currentLimitAmps = targetAmps;

            boolean significantChange = Math.abs(targetAmps - motor.appliedCurrentLimitAmps) >= minAmpChange;
            boolean atMaxAndNotApplied = (targetAmps == motor.maxCurrentLimitAmps)
                && (motor.appliedCurrentLimitAmps != targetAmps);
            boolean periodicSyncDue = (now - motor.lastSyncTimestamp) >= syncInterval;

            if (significantChange || atMaxAndNotApplied || periodicSyncDue) {
                motor.persistentCurrentLimits.SupplyCurrentLimit = targetAmps;
                StatusCode status = motor.getConfigurator().apply(motor.persistentCurrentLimits, 0.0);

                // Only update tracking fields if CTRE accepted the configuration write
                if (status.isOK()) {
                    motor.appliedCurrentLimitAmps = targetAmps;
                    motor.lastSyncTimestamp = now;
                }
            }
        }
    }
}
