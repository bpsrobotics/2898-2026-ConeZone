package frc.robot.subsystems;

import java.util.HashMap;
import java.util.Map;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.*;

public class Pathfinder extends SubsystemBase {
    private static final Pathfinder INSTANCE = new Pathfinder();
    public Map<String, Pose2d> keyPoses = new HashMap<>();
    private PathConstraints constraints = new PathConstraints(5.0, 1.0, 2.0, 3.0);

    public Pathfinder() {
        RobotConfig config = null;
        keyPoses.put("Top left tower station", new Pose2d(3.8, 6.8, new Rotation2d(90.0)));
        keyPoses.put("Center left tower station", new Pose2d(1.9, 4.1, new Rotation2d(180.0)));
        keyPoses.put("Bottom left tower station", new Pose2d(3.8, 1.4, new Rotation2d(270.0)));
        keyPoses.put("Top center tower station", new Pose2d(8.35, 6.8, new Rotation2d(90.0)));
        keyPoses.put("Bottom center tower station", new Pose2d(8.35, 1.4, new Rotation2d(270.0)));
        keyPoses.put("Top right tower station", new Pose2d(12.85, 6.8, new Rotation2d(90.0)));
        keyPoses.put("Center right tower station", new Pose2d(14.8, 4.1, new Rotation2d(0.0)));
        keyPoses.put("Bottom right tower station", new Pose2d(12.85, 1.4, new Rotation2d(0.0)));
        try {
            config = RobotConfig.fromGUISettings();
        } catch (Exception e) {
            e.printStackTrace();
        }

        AutoBuilder.configure(
                () -> Drivetrain.INSTANCE.getFieldPose(),
                (pose) -> {
                    Drivetrain.INSTANCE.resetOdometry(pose);
                },
                () -> Drivetrain.INSTANCE.getRobotVelocity(),
                (speeds, feedforwards) -> Drivetrain.INSTANCE.drive(speeds, false),
                new PPHolonomicDriveController(
                        new PIDConstants(5.0, 0.0, 0.0),
                        new PIDConstants(5.0, 0.0, 0.0)),
                config,
                () -> {
                    var alliance = DriverStation.getAlliance();
                    if (alliance.isPresent()) {
                        return alliance.get() == DriverStation.Alliance.Red;
                    }
                    return false;
                },
                this);
    }

    public static Pathfinder getInstance() {
        return Pathfinder.INSTANCE;
    }

    public PathConstraints getConstraints() {
        return this.constraints;
    }

    public Command pathfindThenFollowPath(String path, PathConstraints constraints) {

        PathPlannerPath loadedPath;

        try {
            loadedPath = PathPlannerPath.fromPathFile(path);
        } catch (Exception e) {
            SmartDashboard.putString("Pathfinder status:", "Error:" + e.getMessage());
            return null;
        }

        return AutoBuilder.pathfindThenFollowPath(loadedPath, constraints);
    }

    public Command pathfindCommandTo(Pose2d targetPose) {
        return AutoBuilder.pathfindToPose(targetPose, this.constraints);
    }
}
