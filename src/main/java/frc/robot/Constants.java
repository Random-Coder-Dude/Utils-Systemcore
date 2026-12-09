package frc.robot;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Hertz;
import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Frequency;
import edu.wpi.first.units.measure.Time;

public class Constants {
    public class Config {
        public static final Current totalCurrentLimit = Amps.of(100);
        public static final Frequency cycleFrequency = Hertz.of(50);
        public static final double minChangeCurrent = 5.0;
        public static final Time sync = Seconds.of(0.75);
    }
}
