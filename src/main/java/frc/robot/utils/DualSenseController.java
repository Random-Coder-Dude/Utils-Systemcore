package frc.robot.utils;

import java.util.ArrayList;
import java.util.List;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;

public class DualSenseController extends CommandPS5Controller{

    public enum TriggerSide {
        RIGHT,
        LEFT
    }

    public enum MixingType {
        ADD,
        NORMALIZE,
        PEAK,
        DUCK,
        MODULATE
    }

    public enum TriggerMode {
        OFF(0x00),
        RIGID(0x01),
        PULSE(0x02),
        VIBRATION(0x06);

        public final int id;
        TriggerMode(int id) {
            this.id = id;
        }

        String getMode() {
            return id + "";
        }
    }

    private final String prefix;
    private final List<String> haptics = new ArrayList<>();

    public DualSenseController(int port, String ntPrefix) {
        super(port);
        this.prefix = ntPrefix;

        SmartDashboard.putString(prefix + "/Triggers/Right/Mode", TriggerMode.OFF.getMode());
        SmartDashboard.putString(prefix + "/Triggers/Left/Mode", TriggerMode.OFF.getMode());
        SmartDashboard.putNumber(prefix + "/Triggers/Right/Force", 0);
        SmartDashboard.putNumber(prefix + "/Triggers/Left/Force", 0);
        SmartDashboard.putNumber(prefix + "/Triggers/Right/Start", 0);
        SmartDashboard.putNumber(prefix + "/Triggers/Left/Start", 0);
        SmartDashboard.putNumber(prefix + "/Triggers/Right/End", 0);
        SmartDashboard.putNumber(prefix + "/Triggers/Left/End", 0);

        SmartDashboard.putStringArray(prefix + "/Haptics/Type", haptics.toArray(new String[0]));
        SmartDashboard.putNumber(prefix + "/Haptics/Mix", MixingType.ADD.ordinal());
    }

    public void endHaptic(String type) {
        if (!haptics.remove(type)) return;
        SmartDashboard.putStringArray(prefix + "/Haptics/Type", haptics.toArray(new String[0]));
    }

    public void resetHaptics() {
        haptics.clear();
        SmartDashboard.putStringArray(prefix + "/Haptics/Type", haptics.toArray(new String[0]));
    }

    public void startHaptic(String type) {
        if (haptics.contains(type)) return;
        haptics.add(type);
        SmartDashboard.putStringArray(prefix + "/Haptics/Type", haptics.toArray(new String[0]));
    }

    public void onceHaptic(String type) {
        if (haptics.contains(type)) return;
        haptics.add(type);
        SmartDashboard.putStringArray(prefix + "/Haptics/Type", haptics.toArray(new String[0]));

        CommandScheduler.getInstance().schedule(new Command() {
            private int ticks = 0;

            @Override
            public void execute() {
                if (++ticks >= 4) {
                    endHaptic(type);
                }
            }

            @Override
            public boolean isFinished() {
                return !haptics.contains(type);
            }

            @Override
            public boolean runsWhenDisabled() {
                return true;
            }
        });
    }

    public void setMixingType(MixingType mix) {
        SmartDashboard.putNumber(prefix + "/Haptics/Mix", mix.ordinal());
    }

    public void setTriggerEffect(TriggerSide side, TriggerMode mode, int start, int end, int force) {
        String key = prefix;
        if (side == TriggerSide.LEFT) {
            key += "/Triggers/Left/";
        }
        else {
            key += "/Triggers/Right/";
        }

        SmartDashboard.putString(key + "Mode", mode.getMode());
        SmartDashboard.putNumber(key + "Force", MathUtil.clamp(force, 0, 255));
        SmartDashboard.putNumber(key + "Start", MathUtil.clamp(start, 0, 255));
        SmartDashboard.putNumber(key + "End", MathUtil.clamp(end, 0, 255));
    }

    public void setTriggerEffect(TriggerMode mode, int start, int end, int force) {
        setTriggerEffect(TriggerSide.LEFT, mode, start, end, force);
        setTriggerEffect(TriggerSide.RIGHT, mode, start, end, force);
    }

    public void resetTriggers() {
        setTriggerEffect(TriggerMode.OFF, 0, 0, 0);
    }

    public Command hapticOnceCommand(String type) {
        return Commands.runOnce(() -> onceHaptic(type)).ignoringDisable(true);
    }

    public Command hapticWhileCommand(String type) {
        return Commands.startEnd(() -> startHaptic(type), () -> endHaptic(type)).ignoringDisable(true);
    }

    public Command setTriggerCommand(TriggerSide side, TriggerMode mode, int start, int end, int force) {
        return Commands.runOnce(() -> setTriggerEffect(side, mode, start, end, force)).ignoringDisable(true);
    }

    public Command setTriggerCommand(TriggerMode mode, int start, int end, int force) {
        return Commands.runOnce(() -> setTriggerEffect(mode, start, end, force)).ignoringDisable(true);
    }

    public Command triggerWhileCommand(TriggerSide side, TriggerMode mode, int start, int end, int force) {
        return Commands.startEnd(
            () -> setTriggerEffect(side, mode, start, end, force),
            () -> setTriggerEffect(side, TriggerMode.OFF, 0, 0, 0)
        ).ignoringDisable(true);
    }

    public Command triggerWhileCommand(TriggerMode mode, int start, int end, int force) {
        return Commands.startEnd(
            () -> setTriggerEffect(mode, start, end, force),
            this::resetTriggers
        ).ignoringDisable(true);
    }

    public Command resetTriggersCommand() {
        return Commands.runOnce(this::resetTriggers)
            .ignoringDisable(true);
    }

    @Override
    public void setRumble(RumbleType type, double value) {}
}