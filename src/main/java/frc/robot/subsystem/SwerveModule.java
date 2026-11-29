package frc.robot.subsystem;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.simulation.BatterySim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystem.ISwerveModule;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.math.system.plant.LinearSystemId;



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

    SparkMaxSim driveMotorSim, pivotMotorSim;
    CANcoderSimState pivotEncoderSim;
    private final double sdsDriveGearing = 6.75;
    private final double sdsPivotGearing = 150.0 / 7.0;
    private final DCMotorSim driveMotorSystem = new DCMotorSim(
        LinearSystemId.createDCMotorSystem(DCMotor.getNEO(1), 0.025, sdsDriveGearing), DCMotor.getNEO(1)
    );
    private final DCMotorSim pivotMotorSystem = new DCMotorSim(
        LinearSystemId.createDCMotorSystem(DCMotor.getNEO(1), 0.025, sdsPivotGearing), DCMotor.getNEO(1)
    );

    public SwerveModule(
            Translation2d location,
            Angle offset,
            SparkMax driveMotor,
            SparkMax pivotMotor,
            CANcoder pivotAbsEncoder
    ) {
        this.location = location;
        this.offset = offset;
        this.driveMotor = driveMotor;
        this.drivePIDController = new PIDController(0.5, 0, 0);
        this.pivotMotor = pivotMotor;
        this.pivotPIDController = new PIDController(0.5, 0.001, 0.003);
        this.pivotAbsEncoder = pivotAbsEncoder;
        this.driveMotorSim = new SparkMaxSim(driveMotor, DCMotor.getNEO(1));
        this.pivotMotorSim = new SparkMaxSim(pivotMotor, DCMotor.getNEO(1));
        this.pivotEncoderSim = new CANcoderSimState(pivotAbsEncoder);
    }

    public SwerveModulePosition getPosition() {
        double wheelRadiusInches = 2;
        double wheelRotations = driveMotor.getEncoder().getPosition() / sdsDriveGearing;
        double distanceTraveledMeters = wheelRotations * Math.PI * Units.inchesToMeters(wheelRadiusInches);

        Rotation2d currentRotation = Rotation2d.fromDegrees(
                pivotAbsEncoder.getPosition().getValue().in(Degrees)
        );
        return new SwerveModulePosition(distanceTraveledMeters, currentRotation);
    }

    public void setState(SwerveModuleState newState) {
        state = newState;
        drive(state.speedMetersPerSecond);
        pivotTo(state.angle.getMeasure());
        Logger.recordOutput(location.toString(), state);
    }

    private void drive(double power) {
        driveMotor.set(power);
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

    public void updateSimState() {
        double dt = 0.02;
        double busVoltage = RoboRioSim.getVInVoltage();

        // Read motor voltage
        double driveVoltage = driveMotor.getAppliedOutput() * busVoltage;
        double pivotVoltage = pivotMotor.getAppliedOutput() * busVoltage;

        // Set simulation input
        driveMotorSystem.setInputVoltage(driveVoltage);
        pivotMotorSystem.setInputVoltage(pivotVoltage);

        // Advance the simulation
        driveMotorSystem.update(dt);
        pivotMotorSystem.update(dt);

        Logger.recordOutput("Drive angular velocity SIM", driveMotorSystem.getAngularVelocityRPM());
        Logger.recordOutput("Pivot angular velocity SIM", pivotMotorSystem.getAngularVelocityRPM());

        // Write the new positions back
        driveMotorSim.iterate(driveMotorSystem.getAngularVelocityRPM() * sdsDriveGearing, busVoltage, dt);
        pivotMotorSim.iterate(pivotMotorSystem.getAngularVelocityRPM() * sdsPivotGearing, busVoltage, dt);
        pivotEncoderSim.setSupplyVoltage(busVoltage);
        pivotEncoderSim.setRawPosition(pivotMotorSystem.getAngularPosition().minus(offset));
        pivotEncoderSim.setVelocity(pivotMotorSystem.getAngularVelocity());

        // Update battery voltage
        RoboRioSim.setVInVoltage(
                BatterySim.calculateDefaultBatteryLoadedVoltage(
                        driveMotorSystem.getCurrentDrawAmps(),
                        pivotMotorSystem.getCurrentDrawAmps()
                )
        );

    }
}