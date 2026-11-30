package frc.robot.subsystem;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;

public interface ISwerveModule {
    public Translation2d getLocation();
    public SwerveModulePosition getPosition();
    public SwerveModuleState getState();
    public void setState(SwerveModuleState state);
    public void updateSimState();
}