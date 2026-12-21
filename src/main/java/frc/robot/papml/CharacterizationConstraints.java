package frc.robot.papml;

    public class CharacterizationConstraints {
        public final double maxVoltage;
        public final double maxVelocity;
        public final double timeLimit; // Optional time limit for the characterization routine
        public final double quasistaticRampRate;
        public final double dynamicVoltage;
        public final double equilibriumRampRate;
        public final double firstMovementRampRate;
        public final double velocityThreshold;
        public final double accelerationThreshold;
        public final RangeConstraints rangeConstraints;

        public static CharacterizationConstraints createDefaultFlywheel() {
            return new CharacterizationConstraints(12, Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY, 0.5, 12, 0, 0.05, 5, 10, null);
        }

        public static CharacterizationConstraints createDefaultDrivetrainModule() {
            return new CharacterizationConstraints(12, Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY, 1, 12, 0, 0.05, 5, 10, null);
        }

        private CharacterizationConstraints(double maxVoltage, double maxVelocity, double timeLimit, double quasistaticRampRate, double dynamicVoltage, double equilibriumRampRate, double firstMovementRampRate, double velocityThreshold, double accelerationThreshold, RangeConstraints rangeConstraints) {
            if(maxVoltage <= 0) {
                throw new IllegalArgumentException("maxVoltage must be greater than 0");
            }
            if(maxVelocity <= 0) {
                throw new IllegalArgumentException("maxVelocity must be greater than 0");
            }
            if(quasistaticRampRate <= 0) {
                throw new IllegalArgumentException("quasistaticRampRate must be greater than 0");
            }
            if(dynamicVoltage <= 0) {
                throw new IllegalArgumentException("dynamicVoltage must be greater than 0");
            }
            if(timeLimit <= 0) {
                throw new IllegalArgumentException("timeLimit must be greater than 0");
            }
            if(dynamicVoltage > maxVoltage) {
                throw new IllegalArgumentException("dynamicVoltage must be less than or equal to maxVoltage");
            }
            if(dynamicVoltage>12){
                throw new IllegalArgumentException("dynamicVoltage must be less than 12V for battery safety");
            }
            if(maxVoltage>12){
                throw new IllegalArgumentException("maxVoltage must be less than 12V for battery safety");
            }
            if(velocityThreshold <= 0) {
                throw new IllegalArgumentException("velocityThreshold must be greater than 0");
            }
            if(accelerationThreshold <= 0) {
                throw new IllegalArgumentException("accelerationThreshold must be greater than 0");
            }
            if(firstMovementRampRate == 0) {
                throw new IllegalArgumentException("firstMovementRampRate must not be 0");
            }

            this.maxVoltage = maxVoltage;
            this.maxVelocity = maxVelocity;
            this.quasistaticRampRate = quasistaticRampRate;
            this.dynamicVoltage = dynamicVoltage;
            this.timeLimit = timeLimit;
            this.firstMovementRampRate = firstMovementRampRate;
            this.rangeConstraints = rangeConstraints;
            this.equilibriumRampRate = equilibriumRampRate;
            this.velocityThreshold = velocityThreshold;
            this.accelerationThreshold = accelerationThreshold;
        }

        public CharacterizationConstraints withMaxVoltage(double maxVoltage) {
            return new CharacterizationConstraints(
                    maxVoltage,
                    this.maxVelocity,
                    this.timeLimit,
                    this.quasistaticRampRate,
                    this.dynamicVoltage,
                    this.equilibriumRampRate,
                    this.firstMovementRampRate,
                    this.velocityThreshold,
                    this.accelerationThreshold,
                    this.rangeConstraints);
        }

        public CharacterizationConstraints withMaxVelocity(double maxVelocity) {
            return new CharacterizationConstraints(
                    this.maxVoltage,
                    maxVelocity,
                    this.timeLimit,
                    this.quasistaticRampRate,
                    this.dynamicVoltage,
                    this.equilibriumRampRate,
                    this.firstMovementRampRate,
                    this.velocityThreshold,
                    this.accelerationThreshold,
                    this.rangeConstraints);
        }

        public CharacterizationConstraints withQuasistaticRampRate(double quasistaticRampRate) {
            return new CharacterizationConstraints(
                    this.maxVoltage,
                    this.maxVelocity,
                    this.timeLimit,
                    quasistaticRampRate,
                    this.dynamicVoltage,
                    this.equilibriumRampRate,
                    this.firstMovementRampRate,
                    this.velocityThreshold, 
                    this.accelerationThreshold,
                    this.rangeConstraints);
        }

        public CharacterizationConstraints withDynamicVoltage(double dynamicVoltage) {
            return new CharacterizationConstraints(
                    this.maxVoltage,
                    this.maxVelocity,
                    this.timeLimit,
                    this.quasistaticRampRate,
                    dynamicVoltage,
                    this.equilibriumRampRate,
                    this.firstMovementRampRate,
                    this.velocityThreshold,
                    this.accelerationThreshold,
                    this.rangeConstraints);
        }

        public CharacterizationConstraints withRange(double minPosition, double maxPosition) {
            return new CharacterizationConstraints(
                    this.maxVoltage,
                    this.maxVelocity,
                    this.timeLimit,
                    this.quasistaticRampRate,
                    this.dynamicVoltage,
                    this.equilibriumRampRate,
                    this.firstMovementRampRate,
                    this.velocityThreshold,
                    this.accelerationThreshold,
                    new RangeConstraints(minPosition, maxPosition));
        }

        public CharacterizationConstraints withTimeLimit(double seconds) {
            return new CharacterizationConstraints(
                this.maxVoltage,
                this.maxVelocity,
                seconds,
                this.quasistaticRampRate,
                this.dynamicVoltage,
                this.equilibriumRampRate,
                this.firstMovementRampRate,
                this.velocityThreshold,
                this.accelerationThreshold,
                this.rangeConstraints);
        }

        public CharacterizationConstraints withEquilibriumRampRate(double equilibriumRampRate) {
            return new CharacterizationConstraints(
                this.maxVoltage,
                this.maxVelocity,
                this.timeLimit,
                this.quasistaticRampRate,
                this.dynamicVoltage,
                equilibriumRampRate, 
                this.firstMovementRampRate,
                this.velocityThreshold,
                this.accelerationThreshold,
                this.rangeConstraints);
        }

public CharacterizationConstraints withFirstMovementRampRate(double firstMovementRampRate) {
    return new CharacterizationConstraints(
            this.maxVoltage,
            this.maxVelocity,
            this.timeLimit,
            this.quasistaticRampRate,
            this.dynamicVoltage,
            this.equilibriumRampRate,
            firstMovementRampRate,
            this.velocityThreshold,
            this.accelerationThreshold,
            this.rangeConstraints);
}

public CharacterizationConstraints withVelocityThreshold(double velocityThreshold) {
    return new CharacterizationConstraints(
            this.maxVoltage,
            this.maxVelocity,
            this.timeLimit,
            this.quasistaticRampRate,
            this.dynamicVoltage,
            this.equilibriumRampRate,
            this.firstMovementRampRate,
            velocityThreshold,
            this.accelerationThreshold,
            this.rangeConstraints);
}

public CharacterizationConstraints withAccelerationThreshold(double accelerationThreshold) {
    return new CharacterizationConstraints(
            this.maxVoltage,
            this.maxVelocity,
            this.timeLimit,
            this.quasistaticRampRate,
            this.dynamicVoltage,
            this.equilibriumRampRate,
            this.firstMovementRampRate,
            this.velocityThreshold,
            accelerationThreshold,
            this.rangeConstraints);
}

        public boolean hasRangeConstraints() {
            return rangeConstraints != null;
        }

        public static class RangeConstraints {
            public final double minPosition;
            public final double maxPosition;

            public RangeConstraints(double minPosition, double maxPosition) {
                if (minPosition >= maxPosition) {
                    throw new IllegalArgumentException("minPosition must be less than maxPosition");
                }
                this.minPosition = minPosition;
                this.maxPosition = maxPosition;
            }  
        }
    }
