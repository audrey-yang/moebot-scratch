package frc.robot.subsystem;

import com.ctre.phoenix6.hardware.CANcoder;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystem.ISwerveModule;

import lombok.Getter;
import org.littletonrobotics.junction.Logger;

import static edu.wpi.first.units.Units.*;

public class SwerveModule extends SubsystemBase implements ISwerveModule {
    private SparkMax driveMotor;
    private PIDController drivePIDController;
    private SparkMax pivotMotor;
    private PIDController pivotPIDController;
    private CANcoder pivotAbsEncoder;

    @Getter public Translation2d location;
    @Getter public Angle offset;
    @Getter public SwerveModuleState state = new SwerveModuleState();

    public SwerveModule(
            Translation2d location,
            Angle offset,
            SparkMax driveMotor,
            SparkMax pivotMotor,
            CANcoder pivotAbsEncoder
    ) {
        this.location = location;
        this.driveMotor = driveMotor;
        this.drivePIDController = new PIDController(0.5, 0, 0);
        this.pivotMotor = pivotMotor;
        this.pivotPIDController = new PIDController(0.5, 0.001, 0.003);
        this.pivotAbsEncoder = pivotAbsEncoder;
    }

    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(state.speedMetersPerSecond, state.angle);
    }

    public void setState(SwerveModuleState newState) {
        state = newState;
        drive(state.speedMetersPerSecond);
        pivotTo(state.angle.getMeasure());
        Logger.recordOutput(location.toString(), state);
    }

    private void drive(double power) {
        driveMotor.set(power * 0.2);
    }

    private void pivotTo(Angle target) {
        pivotPIDController.setSetpoint(target.in(Degrees));
        pivot();
    }

    private void pivot() {
        double error = pivotPIDController.calculate(
                pivotAbsEncoder.getAbsolutePosition().getValue().in(Degrees)
        );
        pivotMotor.set(error);
    }
}