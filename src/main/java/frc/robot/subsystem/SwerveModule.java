package frc.robot.subsystem;

import lombok.Getter;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import com.revrobotics.spark.SparkMax;
// import com.revrobotics.RelativeEncoder;
import com.ctre.phoenix6.hardware.CANcoder;

public class SwerveModule extends SubsystemBase {

    private SparkMax driveMotor;
    // private RelativeEncoder driveREncoder;
    private SparkMax pivotMotor;
    // private RelativeEncoder pivotREncoder;
    private CANcoder pivotAEncoder;
    @Getter
    private Translation2d location;

    public SwerveModule(
            SparkMax driveMotor,
            SparkMax pivotMotor,
            CANcoder pivotEncoder,
            Translation2d moduleLocation
    ) {
        this.driveMotor = driveMotor;
        // driveREncoder = driveMotor.getEncoder();
        this.pivotMotor = pivotMotor;
        // pivotREncoder = pivotMotor.getEncoder();
        pivotAEncoder = pivotEncoder;
        location = moduleLocation;
    }

    public void setState(SwerveModuleState state) {
        drive(state.speedMetersPerSecond);
        pivot(state.angle.getDegrees());
        System.out.println(location);
        System.out.println(state.speedMetersPerSecond);
        System.out.println(state.angle.getDegrees());
        System.out.println("---");
    }

    private void drive(double power) {
        driveMotor.set(power);
    }

    private void pivot(double power) {
        pivotMotor.set(power);
    }
}