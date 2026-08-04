package frc.robot.container;

import com.ctre.phoenix6.hardware.CANcoder;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.subsystem.SwerveDrive;
import frc.robot.subsystem.SwerveModule;

public class RobotContainer {

    private final SparkMax driveMotorFL = new SparkMax(0, SparkLowLevel.MotorType.kBrushless);
    private final SparkMax pivotMotorFL = new SparkMax(1, SparkLowLevel.MotorType.kBrushless);
    private final CANcoder pivotEncoderFL = new CANcoder(2);
    public final SwerveModule modFL = new SwerveModule(
            driveMotorFL, pivotMotorFL, pivotEncoderFL, new Translation2d(14, 14));

    private final SparkMax driveMotorFR = new SparkMax(3, SparkLowLevel.MotorType.kBrushless);
    private final SparkMax pivotMotorFR = new SparkMax(4, SparkLowLevel.MotorType.kBrushless);
    private final CANcoder pivotEncoderFR = new CANcoder(5);
    public final SwerveModule modFR = new SwerveModule(
            driveMotorFR, pivotMotorFR, pivotEncoderFR, new Translation2d(14, -14));

    private final SparkMax driveMotorBL = new SparkMax(6, SparkLowLevel.MotorType.kBrushless);
    private final SparkMax pivotMotorBL = new SparkMax(7, SparkLowLevel.MotorType.kBrushless);
    private final CANcoder pivotEncoderBL = new CANcoder(8);
    public final SwerveModule modBL = new SwerveModule(
            driveMotorBL, pivotMotorBL, pivotEncoderBL, new Translation2d(-14, 14));

    private final SparkMax driveMotorBR = new SparkMax(9, SparkLowLevel.MotorType.kBrushless);
    private final SparkMax pivotMotorBR = new SparkMax(10, SparkLowLevel.MotorType.kBrushless);
    private final CANcoder pivotEncoderBR = new CANcoder(11);
    public final SwerveModule modBR = new SwerveModule(
            driveMotorBR, pivotMotorBR, pivotEncoderBR, new Translation2d(-14, -14));

    public final SwerveDrive swerveDrive = new SwerveDrive(modFL, modFR, modBL, modBR);

    public RobotContainer() {}
}