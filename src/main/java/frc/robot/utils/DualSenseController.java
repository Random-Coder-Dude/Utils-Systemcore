package frc.robot.utils;

import java.util.ArrayList;
import java.util.List;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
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

    public void removeHaptics(String type) {
        haptics.remove(type);
        SmartDashboard.putStringArray(prefix + "/Haptics/Type", haptics.toArray(new String[0]));
    }

    public void resetHaptics() {
        haptics.clear();
        SmartDashboard.putStringArray(prefix + "/Haptics/Type", haptics.toArray(new String[0]));
    }

    public void addHaptics(String type) {
        if (haptics.contains(type)) return;
        haptics.add(type);
        SmartDashboard.putStringArray(prefix + "/Haptics/Type", haptics.toArray(new String[0]));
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
        SmartDashboard.putNumber(key + "Force", force);
        SmartDashboard.putNumber(key + "Start", start);
        SmartDashboard.putNumber(key + "End", end);
    }

    public void setTriggerEffect(TriggerMode mode, int start, int end, int force) {
        setTriggerEffect(TriggerSide.LEFT, mode, start, end, force);
        setTriggerEffect(TriggerSide.RIGHT, mode, start, end, force);
    }
}
