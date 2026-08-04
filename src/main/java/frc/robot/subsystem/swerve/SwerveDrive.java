import java.io.File;
import edu.wpi.first.wpilibj.Filesystem;
import swervelib.parser.SwerveParser;
import swervelib.SwerveDrive as SwerveBase;
import edu.wpi.first.math.util.Units;

public class SwerveDrive extends SwerveBase {
    public SwerveDrive() {
        double maximumSpeed = Units.feetToMeters(4.5);
        File swerveJsonDirectory = new File(Filesystem.getDeployDirectory(), "swerve");
        this = new SwerveParser(directory).createSwerveDrive(maximumSpeed);
    }
}