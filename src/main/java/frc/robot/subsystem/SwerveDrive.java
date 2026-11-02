package frc.robot.subsystem;

import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

import java.util.Arrays;

import static edu.wpi.first.units.Units.Degrees;

public class SwerveDrive extends SubsystemBase implements ISwerveDrive {
    private ISwerveModule modFL, modFR, modBL, modBR;
    private Pigeon2 pigeon;
    SwerveDriveKinematics kinematics;
    public SwerveDrivePoseEstimator estimator;
    SwerveModuleState[] moduleStates;

    public SwerveDrive(
            ISwerveModule modFL,
            ISwerveModule modFR,
            ISwerveModule modBL,
            ISwerveModule modBR,
            Pigeon2 pigeon
    ) {
        this.modFL = modFL;
        this.modFR = modFR;
        this.modBL = modBL;
        this.modBR = modBR;
        this.pigeon = pigeon;

        kinematics = new SwerveDriveKinematics(
                modFL.getLocation(),
                modFR.getLocation(),
                modBL.getLocation(),
                modBR.getLocation()
        );
        moduleStates = new SwerveModuleState[]{
                modFL.getState(),
                modFR.getState(),
                modBL.getState(),
                modBR.getState()
        };
        estimator = new SwerveDrivePoseEstimator(
                kinematics,
                pigeon.getRotation2d(),
                getModulePositions(),
                new Pose2d(new Translation2d(0, 0), new Rotation2d(0))
        );
    }

    public void drive(ChassisSpeeds speeds) {
        moduleStates = kinematics.toSwerveModuleStates(speeds);
        modFL.setState(moduleStates[0]);
        modFR.setState(moduleStates[1]);
        modBL.setState(moduleStates[2]);
        modBR.setState(moduleStates[3]);
        estimator.update(pigeon.getRotation2d(), getModulePositions());
        Logger.recordOutput("Pose", estimator.getEstimatedPosition());
    }

    public SwerveModulePosition[] getModulePositions() {
        return Arrays.stream(new ISwerveModule[]{modFL, modFR, modBL, modBR}).map(
                module -> module.getPosition()
        ).toArray(SwerveModulePosition[]::new);
    }
}