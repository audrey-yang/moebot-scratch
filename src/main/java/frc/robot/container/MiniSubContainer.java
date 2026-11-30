package frc.robot.container;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.measure.Angle;
import frc.robot.subsystem.ISwerveDrive;
import frc.robot.subsystem.ISwerveModule;
import frc.robot.subsystem.SwerveDrive;
import frc.robot.subsystem.SwerveModule;
import lombok.Data;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;

@Data
public class MiniSubContainer {
    double wheelToCenter = 14.5; // bad name

    SparkMax driveMotorFL = new SparkMax(1, SparkLowLevel.MotorType.kBrushless);
    SparkMax pivotMotorFL = new SparkMax(20, SparkLowLevel.MotorType.kBrushless);
    Translation2d locFL = new Translation2d(Inches.of(wheelToCenter), Inches.of(wheelToCenter));
    Angle steeringOffsetFL = Degrees.of(45);
    CANcoder absEncoderFL = new CANcoder(31);
    ISwerveModule swerveModuleFL = new SwerveModule(locFL, steeringOffsetFL, driveMotorFL, pivotMotorFL, absEncoderFL);

    SparkMax driveMotorFR = new SparkMax(3, SparkLowLevel.MotorType.kBrushless);
    SparkMax pivotMotorFR = new SparkMax(2, SparkLowLevel.MotorType.kBrushless);
    Translation2d locFR = new Translation2d(Inches.of(wheelToCenter), Inches.of(-wheelToCenter));
    Angle steeringOffsetFR = Degrees.of(-45);
    CANcoder absEncoderFR = new CANcoder(32);
    ISwerveModule swerveModuleFR = new SwerveModule(locFR, steeringOffsetFR, driveMotorFR, pivotMotorFR, absEncoderFR);

    SparkMax driveMotorBL = new SparkMax(19, SparkLowLevel.MotorType.kBrushless);
    SparkMax pivotMotorBL = new SparkMax(18, SparkLowLevel.MotorType.kBrushless);
    Translation2d locBL = new Translation2d(Inches.of(-wheelToCenter), Inches.of(wheelToCenter));
    Angle steeringOffsetBL = Degrees.of(135);
    CANcoder absEncoderBL = new CANcoder(34);
    ISwerveModule swerveModuleBL = new SwerveModule(locBL, steeringOffsetBL, driveMotorBL, pivotMotorBL, absEncoderBL);

    SparkMax driveMotorBR = new SparkMax(17, SparkLowLevel.MotorType.kBrushless);
    SparkMax pivotMotorBR = new SparkMax(16, SparkLowLevel.MotorType.kBrushless);
    Translation2d locBR = new Translation2d(Inches.of(-wheelToCenter), Inches.of(-wheelToCenter));
    Angle steeringOffsetBR = Degrees.of(-135);
    CANcoder absEncoderBR = new CANcoder(33);
    ISwerveModule swerveModuleBR = new SwerveModule(locBR, steeringOffsetBR, driveMotorBR, pivotMotorBR, absEncoderBR);

    Pigeon2 pigeon2 = new Pigeon2(0);

    ISwerveDrive swerveDrive = new SwerveDrive(
            swerveModuleFL,
            swerveModuleFR,
            swerveModuleBL,
            swerveModuleBR,
            pigeon2
    );

    public MiniSubContainer() {
        SparkMaxConfig brakeConfig = new SparkMaxConfig();
        brakeConfig.idleMode(SparkBaseConfig.IdleMode.kBrake);
        driveMotorFL.configure(brakeConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        driveMotorFR.configure(brakeConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        driveMotorBL.configure(brakeConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        driveMotorBR.configure(brakeConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

        pivotMotorFL.configure(brakeConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        pivotMotorFR.configure(brakeConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        pivotMotorBL.configure(brakeConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        pivotMotorFR.configure(brakeConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    public void updateSimState() {
        swerveDrive.updateSimState();
    }
}