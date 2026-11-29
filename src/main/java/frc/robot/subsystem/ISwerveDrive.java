package frc.robot.subsystem;

import edu.wpi.first.math.kinematics.ChassisSpeeds;

public interface ISwerveDrive {
    public void drive(ChassisSpeeds speeds);
    public void drive(double xSpeed, double ySpeed, double pivotSpeed);
    public void updateSimState();
}