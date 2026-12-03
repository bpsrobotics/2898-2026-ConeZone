package frc.robot.subsystems.PathPlanning;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.subsystems.Drivetrain;

public class PathPlanning extends SubsystemBase {
    public static AutoBuilder auto = new AutoBuilder();

    public PathPlanning() {
        RobotConfig config = null;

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

    Command pathfindThenFollowPath(String path, PathConstraints constraints) {

        PathPlannerPath loadedPath;

        try {
            loadedPath = PathPlannerPath.fromPathFile(path);
        } catch (Exception e) {
            SmartDashboard.putString("Pathfinder status:", "Error:" + e.getMessage());
            return null;
        }

        return AutoBuilder.pathfindThenFollowPath(loadedPath, constraints);
    }

    Command pathfindCommandTo(Pose2d targetPose, PathConstraints constraints) {
        return AutoBuilder.pathfindToPose(targetPose, constraints);
    }
}
