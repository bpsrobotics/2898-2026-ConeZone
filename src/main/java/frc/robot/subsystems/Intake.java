package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.math.MathUtil;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import static frc.robot.subsystems.IntakeConstants.*;

import com.revrobotics.PersistMode;

public class Intake extends SubsystemBase {
    private static final Intake INSTANCE = new Intake();
    private final SparkMax intakeMotor = new SparkMax(INTAKE_MOTOR_ID, MotorType.kBrushless);
    private final SparkMaxConfig intakeMotorConfig = new SparkMaxConfig();

    /**
     * Initialize intake and configure intake motor to correct reset and persist
     * modes.
     */
    public Intake() {
        intakeMotorConfig.idleMode(IdleMode.kCoast)
                .smartCurrentLimit(30);

        intakeMotor.configure(intakeMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    }

    /**
     * Sets speed of intake. Takes a double from -1.0 to 1.0 and scales the maximum
     * speed of the motor accordingly.
     * Please note that the input is clamped to a valid value via the
     * MathUtils.clamp method.
     * 
     * @author Infinaut
     */
    public void setSpeed(double speed) {
        double temp = MathUtil.clamp(speed, -1.0, 1.0);
        intakeMotor.set(temp);
    }

    public Command rotateAt(double speed) {
        return run(() -> {
            setSpeed(speed);
        });
    }

    public void stop() {
        setSpeed(0.0);
    }

    public static Intake getInstance() {
        return Intake.INSTANCE;
    }
}
