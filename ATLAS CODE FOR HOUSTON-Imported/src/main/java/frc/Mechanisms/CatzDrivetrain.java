package frc.Mechanisms;

import edu.wpi.first.wpilibj.Timer;
import frc.robot.Robot;

public class CatzDrivetrain {
    public final CatzSwerveModule RT_FRNT_MODULE;
    public final CatzSwerveModule RT_BACK_MODULE;
    public final CatzSwerveModule LT_FRNT_MODULE;
    public final CatzSwerveModule LT_BACK_MODULE;

    private final int RT_FRNT_DRIVE_ID = 1;
    private final int RT_BACK_DRIVE_ID = 3;
    private final int LT_BACK_DRIVE_ID = 5;
    private final int LT_FRNT_DRIVE_ID = 7;

    private final int RT_FRNT_STEER_ID = 2;
    private final int RT_BACK_STEER_ID = 4;
    private final int LT_BACK_STEER_ID = 6;
    private final int LT_FRNT_STEER_ID = 8;

    private final int RT_FRNT_ENC_PORT = 6;
    private final int RT_BACK_ENC_PORT = 7;
    private final int LT_BACK_ENC_PORT = 8;
    private final int LT_FRNT_ENC_PORT = 9;

    private final double RT_FRNT_OFFSET = 0.000;
    private final double RT_BACK_OFFSET = 0.000;
    private final double LT_BACK_OFFSET = 0.000;
    private final double LT_FRNT_OFFSET = 0.000;

    private final double NOT_FIELD_RELATIVE = 0.0;

    private double steerAngle = 0.0;
    private double drivePower = 0.0;
    private double turnPower = 0.0;
    private double gyroAngle = 0.0;

    public double dataJoystickAngle;
    public double dataJoystickPower;
    public double front;

    public CatzDrivetrain() {
        RT_FRNT_MODULE = new CatzSwerveModule(RT_FRNT_DRIVE_ID, RT_FRNT_STEER_ID, RT_FRNT_ENC_PORT, RT_FRNT_OFFSET);
        RT_BACK_MODULE = new CatzSwerveModule(RT_BACK_DRIVE_ID, RT_BACK_STEER_ID, RT_BACK_ENC_PORT, RT_BACK_OFFSET);
        LT_BACK_MODULE = new CatzSwerveModule(LT_BACK_DRIVE_ID, LT_BACK_STEER_ID, LT_BACK_ENC_PORT, LT_BACK_OFFSET);
        LT_FRNT_MODULE = new CatzSwerveModule(LT_FRNT_DRIVE_ID, LT_FRNT_STEER_ID, LT_FRNT_ENC_PORT, LT_FRNT_OFFSET);

        // Removed magEnc.reset() calls here to preserve absolute encoder zero offsets
        // on boot.
    }

    public void cmdProcSwerve(double leftJoyX, double leftJoyY, double rightJoyX, double navXAngle) {
        steerAngle = calcJoystickAngle(leftJoyX, leftJoyY);
        drivePower = Math.hypot(-leftJoyX, leftJoyY); // Removed * 5 so PercentOutput scales correctly [0.0 to 1.0]
        turnPower = rightJoyX;

        gyroAngle = navXAngle;

        if (drivePower >= 0.1) {
            if (Math.abs(turnPower) >= 0.1) {
                translateTurn(steerAngle, drivePower, turnPower, gyroAngle);
            } else {
                drive(steerAngle, drivePower, gyroAngle);
            }
        } else if (Math.abs(turnPower) >= 0.1) {
            rotateInPlace(turnPower);
        } else {
            setSteerPower(0.0);
            setDrivePower(0.0);
        }
    }

    public void drive(double joystickAngle, double joystickPower, double gyroAngle) {
        LT_FRNT_MODULE.setWheelAngle(joystickAngle+270, gyroAngle);
        LT_BACK_MODULE.setWheelAngle(joystickAngle+90, gyroAngle);
        RT_FRNT_MODULE.setWheelAngle(joystickAngle+90, gyroAngle);
        RT_BACK_MODULE.setWheelAngle(joystickAngle, gyroAngle);

        setDrivePower(joystickPower);
    }

    public void rotateInPlace(double pwr) {
        pwr *= 0.8;
        LT_FRNT_MODULE.setWheelAngle(-45.0, NOT_FIELD_RELATIVE);
        LT_BACK_MODULE.setWheelAngle(45.0, NOT_FIELD_RELATIVE);
        RT_FRNT_MODULE.setWheelAngle(-135.0, NOT_FIELD_RELATIVE);
        RT_BACK_MODULE.setWheelAngle(-135.0, NOT_FIELD_RELATIVE);

        LT_FRNT_MODULE.setDrivePower(-pwr);
        LT_BACK_MODULE.setDrivePower(pwr);
        RT_FRNT_MODULE.setDrivePower(pwr);
        RT_BACK_MODULE.setDrivePower(-pwr);
    }

    public void translateTurn(double joystickAngle, double translatePower, double turnPercentage, double gyroAngle) {
        double turnAngle = turnPercentage * -45.0;

        if (Math.abs(closestAngle(joystickAngle, 0.0 - gyroAngle)) <= 45.0) {
            front = 1.0;
            LT_FRNT_MODULE.setWheelAngle(joystickAngle+90 + turnAngle, gyroAngle);
            RT_FRNT_MODULE.setWheelAngle(joystickAngle+90 + turnAngle, gyroAngle);

            LT_BACK_MODULE.setWheelAngle(joystickAngle+90 - turnAngle, gyroAngle);
            RT_BACK_MODULE.setWheelAngle(joystickAngle - turnAngle, gyroAngle);
        } else if (Math.abs(closestAngle(joystickAngle, 90.0 - gyroAngle)) < 45.0) {
            front = 2.0;
            LT_FRNT_MODULE.setWheelAngle(joystickAngle+90 + turnAngle, gyroAngle);
            LT_BACK_MODULE.setWheelAngle(joystickAngle+90 + turnAngle, gyroAngle);

            RT_FRNT_MODULE.setWheelAngle(joystickAngle+90 - turnAngle, gyroAngle);
            RT_BACK_MODULE.setWheelAngle(joystickAngle - turnAngle, gyroAngle);
        } else if (Math.abs(closestAngle(joystickAngle, 180.0 - gyroAngle)) <= 45.0) {
            front = 3.0;
            LT_BACK_MODULE.setWheelAngle(joystickAngle+90 + turnAngle, gyroAngle);
            RT_BACK_MODULE.setWheelAngle(joystickAngle + turnAngle, gyroAngle);

            LT_FRNT_MODULE.setWheelAngle(joystickAngle+90 - turnAngle, gyroAngle);
            RT_FRNT_MODULE.setWheelAngle(joystickAngle+90 - turnAngle, gyroAngle);
        } else if (Math.abs(closestAngle(joystickAngle, -90.0 - gyroAngle)) < 45.0) {
            front = 4.0;
            RT_FRNT_MODULE.setWheelAngle(joystickAngle+90 + turnAngle, gyroAngle);
            RT_BACK_MODULE.setWheelAngle(joystickAngle + turnAngle, gyroAngle);

            LT_FRNT_MODULE.setWheelAngle(joystickAngle+90 - turnAngle, gyroAngle);
            RT_BACK_MODULE.setWheelAngle(joystickAngle+90 - turnAngle, gyroAngle);
        }

        LT_FRNT_MODULE.setDrivePower(translatePower);
        LT_BACK_MODULE.setDrivePower(translatePower);
        RT_FRNT_MODULE.setDrivePower(translatePower);
        RT_BACK_MODULE.setDrivePower(translatePower);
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

    public void setSteerPower(double pwr) {
        LT_FRNT_MODULE.setSteerPower(pwr);
        LT_BACK_MODULE.setSteerPower(pwr);
        RT_FRNT_MODULE.setSteerPower(pwr);
        RT_BACK_MODULE.setSteerPower(pwr);
    }

    public void setDrivePower(double pwr) {
        LT_FRNT_MODULE.setDrivePower(pwr);
        LT_BACK_MODULE.setDrivePower(pwr);
        RT_FRNT_MODULE.setDrivePower(pwr);
        RT_BACK_MODULE.setDrivePower(pwr);
    }

    public void setBrakeMode() {
        LT_FRNT_MODULE.setBrakeMode();
        LT_BACK_MODULE.setBrakeMode();
        RT_FRNT_MODULE.setBrakeMode();
        RT_BACK_MODULE.setBrakeMode();
    }

    public void setCoastMode() {
        LT_FRNT_MODULE.setCoastMode();
        LT_BACK_MODULE.setCoastMode();
        RT_FRNT_MODULE.setCoastMode();
        RT_BACK_MODULE.setCoastMode();
    }

    public double getGyroAngle() {
        return Robot.navX.getAngle();
    }

    public double[] getOffsetAverages() {
        System.out.println("Calculation starting..");
        double[] offsetAverages = new double[4];
        for (int i = 0; i < 100; i++) {
            offsetAverages[0] += LT_FRNT_MODULE.getAngle();
            offsetAverages[1] += LT_BACK_MODULE.getAngle();
            offsetAverages[2] += RT_FRNT_MODULE.getAngle();
            offsetAverages[3] += RT_BACK_MODULE.getAngle();
            Timer.delay(0.001);
        }

        for (int i = 0; i < offsetAverages.length; i++) {
            offsetAverages[i] /= 100.0;
        }

        System.out.println("Done calculating");
        return offsetAverages;
    }

    public double calcJoystickAngle(double xJoy, double yJoy) {
        if (Math.abs(xJoy) < 0.05 && Math.abs(yJoy) < 0.05) {
            return 0.0; // Deadband protection
        }
        double angle = Math.atan2(yJoy, xJoy) * (180.0 / Math.PI);
        return angle;
    }
}