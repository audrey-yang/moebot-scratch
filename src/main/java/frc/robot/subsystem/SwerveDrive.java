package frc.robot.subsystem;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class SwerveDrive extends SubsystemBase {
    private SwerveModule modFL, modFR, modBL, modBR;
    SwerveDriveKinematics kinematics;

    public SwerveDrive(
            SwerveModule modFL,
            SwerveModule modFR,
            SwerveModule modBL,
            SwerveModule modBR
    ) {
        this.modFL = modFL;
        this.modFR = modFR;
        this.modBL = modBL;
        this.modBR = modBR;

        kinematics = new SwerveDriveKinematics(
                modFL.getLocation(),
                modFR.getLocation(),
                modBL.getLocation(),
                modBR.getLocation()
        );
    }

    public void drive(ChassisSpeeds speeds) {
        SwerveModuleState[] moduleStates = kinematics.toSwerveModuleStates(speeds);
        modFL.setState(moduleStates[0]);
        modFR.setState(moduleStates[1]);
        modBL.setState(moduleStates[2]);
        modBR.setState(moduleStates[3]);
    }
}