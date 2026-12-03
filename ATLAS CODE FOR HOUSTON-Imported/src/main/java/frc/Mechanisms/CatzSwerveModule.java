package frc.Mechanisms;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.CANSparkMax;
import com.revrobotics.CANSparkBase.IdleMode;
import com.revrobotics.CANSparkLowLevel.MotorType;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DutyCycleEncoder;

public class CatzSwerveModule {
    private final CANSparkMax STEER_MOTOR;
    private final TalonFX DRIVE_MOTOR;

    private DutyCycleEncoder magEnc;
    private DigitalInput MagEncPWMInput;

    private PIDController pid;
    private final double kP = 0.01;
    private final double kI = 0.0;
    private final double kD = 0.0;

    private double currentAngle = 0.0;
    private double angleError = 0.0;
    private double flippedAngleError = 0.0;

    private double command;
    public boolean driveDirectionFlipped = false;

    private double WHEEL_OFFSET;

    private final int CURRENT_LIMIT_AMPS = 40;
    private final double CURRENT_LIMIT_TIMEOUT_SECONDS = 0.0;
    private final boolean ENABLE_CURRENT_LIMIT = true;

    private final int STEER_CURRENT_LIMIT_AMPS = 40;

    public CatzSwerveModule(int driveMotorID, int steerMotorID, int encoderDIOChannel, double offset) {
        STEER_MOTOR = new CANSparkMax(steerMotorID, MotorType.kBrushless);
        DRIVE_MOTOR = new TalonFX(driveMotorID);

        // Configure supply current limits using Phoenix v6 Configurator
        CurrentLimitsConfigs currentLimits = new CurrentLimitsConfigs();
        currentLimits.SupplyCurrentLimitEnable = ENABLE_CURRENT_LIMIT;
        currentLimits.SupplyCurrentLimit = CURRENT_LIMIT_AMPS;
        currentLimits.SupplyTimeThreshold = CURRENT_LIMIT_TIMEOUT_SECONDS;
        DRIVE_MOTOR.getConfigurator().apply(currentLimits);

        STEER_MOTOR.setSmartCurrentLimit(STEER_CURRENT_LIMIT_AMPS);

        setBrakeMode();
        
        MagEncPWMInput = new DigitalInput(encoderDIOChannel);
        magEnc = new DutyCycleEncoder(MagEncPWMInput);

        pid = new PIDController(kP, kI, kD);
        pid.enableContinuousInput(-180.0, 180.0); // Enabled continuous input wrapping for angles

        WHEEL_OFFSET = offset;
    }

    public void setBrakeMode() {
        DRIVE_MOTOR.setNeutralMode(NeutralModeValue.Brake);
        STEER_MOTOR.setIdleMode(IdleMode.kBrake);
    }

    public void setOffset(double offset) {
        WHEEL_OFFSET = offset;
    }

    public void setCoastMode() {
        DRIVE_MOTOR.setNeutralMode(NeutralModeValue.Coast);
        STEER_MOTOR.setIdleMode(IdleMode.kCoast);
    }

    public double closestAngle(double startAngle, double targetAngle) {
        double error = targetAngle % 360.0 - startAngle % 360.0;

        if (Math.abs(error) > 180.0) {
            error = -(Math.signum(error) * 360.0) + error;
            if (error > 180.0) {
                error -= 360;
            }
        }

        return error;
    }

    public void setWheelAngle(double target, double gyroAngle) {
        currentAngle = ((magEnc.get() - WHEEL_OFFSET) * 360.0) - gyroAngle;
        angleError = closestAngle(currentAngle, target);
        flippedAngleError = closestAngle(currentAngle, target + 180.0);

        if (Math.abs(angleError) <= Math.abs(flippedAngleError)) {
            driveDirectionFlipped = false;
            command = pid.calculate(currentAngle, currentAngle + angleError);
        } else {
            driveDirectionFlipped = true;
            command = pid.calculate(currentAngle, currentAngle + flippedAngleError);
        }

        command = -command / (180 * kP); 
        STEER_MOTOR.set(command);
    }

    public void setSteerPower(double pwr) {
        STEER_MOTOR.set(pwr);
    }

    public void setDrivePower(double pwr) {
        if (driveDirectionFlipped == true) {
            pwr = -pwr;
        }
        DRIVE_MOTOR.set(-pwr);
    }

    public double getEncValue() {
        return magEnc.get();
    }
    
    public double getAngle() {
        return magEnc.get();
    }

    public double getWheelAngle() {
        return (magEnc.get() - WHEEL_OFFSET) * 360.0;
    }

    public double getError() {
        return angleError;
    }

    public double getFlipError() {
        return flippedAngleError;
    }
}