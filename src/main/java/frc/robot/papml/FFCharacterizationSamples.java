package frc.robot.papml;

import java.util.ArrayList;
import java.util.List;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class FFCharacterizationSamples {

    public enum GravityMode {
        NONE,
        COSINE,
        LINEAR
        }

    static class FFCharacterizationSample{
        public final double time;
        public final double position;
        public final double velocity;
        public final double voltage;

        private FFCharacterizationSample(double time, double position, double velocity, double voltage){
            this.time = time;
            this.position = position;
            this.velocity = velocity;
            this.voltage = voltage;
        }
    }

    private List<FFCharacterizationSample> samples;
    private GravityMode gravityMode;

    public FFCharacterizationSamples(GravityMode gravityMode){
        this.gravityMode = gravityMode;
        this.samples = new ArrayList<>();
    }

    public void addSample(double time, double position, double velocity, double voltage){
        samples.add(new FFCharacterizationSample(time, position, velocity, voltage));
    }

    public List<FFCharacterizationSample> getSamples(){
        return samples;
    }

    public GravityMode getGravityMode() {
        return gravityMode;
    }

    public double getMeanVelocity() {
        double sum = 0;
        for (FFCharacterizationSample sample : samples) {
            sum += sample.velocity;
        }
        return sum / samples.size();
    }

    public double getAbsoluteMeanVelocity() {
        double sum = 0;
        for (FFCharacterizationSample sample : samples) {
            sum += Math.abs(sample.velocity);
        }
        return sum / samples.size();
    }

    public void postAllSamplesToSmartDashboard(String name) {
        //craetes a single smartdashboard that has all samples in one long string.
        StringBuilder sb = new StringBuilder();
        for (FFCharacterizationSample sample : samples) {
            sb.append("Time: ")
              .append(sample.time)
              .append(", Position: ")
              .append(sample.position)
              .append(", Velocity: ")
              .append(sample.velocity)
              .append(", Voltage: ")
              .append(sample.voltage)
              .append("\n");
        }
        SmartDashboard.putString(name + "/AllSamples", sb.toString());
    }
}