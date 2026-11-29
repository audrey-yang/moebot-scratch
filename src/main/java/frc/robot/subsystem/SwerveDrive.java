package frc.robot.subsystem;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.sim.Pigeon2SimState;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

import java.util.Arrays;

public class SwerveDrive extends SubsystemBase implements ISwerveDrive {
    private final ISwerveModule modFL, modFR, modBL, modBR;
    private final Pigeon2 pigeon;
    SwerveDriveKinematics kinematics;
    public SwerveDrivePoseEstimator estimator;
    SwerveModuleState[] moduleStates;

    private SwerveModulePosition[] oldModulePositionsSim = new SwerveModulePosition[]{
            new SwerveModulePosition(),
            new SwerveModulePosition(),
            new SwerveModulePosition(),
            new SwerveModulePosition()
    }, currentModulePositionsSim;
    private Pigeon2SimState pigeonSim;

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
        this.pigeonSim = pigeon.getSimState();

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
        Logger.recordOutput("FL state", moduleStates[0]);
        Logger.recordOutput("FR state", moduleStates[1]);
        Logger.recordOutput("BL state", moduleStates[2]);
        Logger.recordOutput("BR state", moduleStates[3]);
        Logger.recordOutput("ChassisSpeeds", speeds);
        Logger.recordOutput("Pose", estimator.getEstimatedPosition());
    }

    public void drive(double xSpeed, double ySpeed, double pivotSpeed) {
        ChassisSpeeds speeds = ChassisSpeeds.fromFieldRelativeSpeeds(
                xSpeed, ySpeed, pivotSpeed, pigeon.getRotation2d()
        );
        drive(speeds);
    }

    public SwerveModulePosition[] getModulePositions() {
        return Arrays.stream(new ISwerveModule[]{modFL, modFR, modBL, modBR}).map(
                ISwerveModule::getPosition
        ).toArray(SwerveModulePosition[]::new);
    }

    public void updateSimState() {
        currentModulePositionsSim = getModulePositions().clone();
        Twist2d twist = kinematics.toTwist2d(oldModulePositionsSim, currentModulePositionsSim);
        pigeonSim.addYaw(Units.radiansToDegrees(twist.dtheta));
        oldModulePositionsSim = getModulePositions().clone();
        modFL.updateSimState();
        modFR.updateSimState();
        modBL.updateSimState();
        modBR.updateSimState();
    }
}