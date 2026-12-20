package frc.robot.subsystems

import com.revrobotics.spark.SparkLowLevel.MotorType
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode
import edu.wpi.first.units.Units
import edu.wpi.first.units.measure.Time
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import edu.wpi.first.wpilibj2.command.SubsystemBase
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine
import frc.robot.utils.DashboardMeasure
import frc.robot.utils.InvertibleDigitalInput
import frc.robot.utils.NetworkTableDashboard
import frc.robot.utils.SparkWrapper
import frc.robot.utils.convert
import frc.robot.utils.degreesPerSecond
import frc.robot.utils.sec
import frc.robot.utils.volts

object Arm : SubsystemBase() {
    object Constants {
        const val MOTOR_ID = 15
        const val PRESENCE_SENSOR_ID = 1
    }

    private val motor =
        SparkWrapper(Constants.MOTOR_ID, MotorType.kBrushless) {
            smartCurrentLimit(30)
            idleMode(IdleMode.kBrake)
            inverted(true)
        }

    private val presenceSensor =
        InvertibleDigitalInput(
            Constants.PRESENCE_SENSOR_ID,
            inverted = true,
        )

    private val sysId =
        SysIdRoutine(
            SysIdRoutine.Config(),
            SysIdRoutine.Mechanism(
                { voltage -> motor.setVoltage(voltage.convert(Units.Volts)) },
                { log ->
                    val entry = log.motor("arm")
                    entry.voltage(motor.lastControl.volts)
                    motor.position?.let(entry::angularPosition)
                    motor.velocity?.let(entry::angularVelocity)
                },
                this,
            ),
        )

    init {
        defaultCommand = stop()
    }

    override fun periodic() {
        NetworkTableDashboard.putBoolean("Arm/presence", presenceSensor.get())
    }

    fun stop(): Command = runOnce { motor.stopMotor() }

    fun runIntake(power: Double): Command = runEnd({ motor.set(power) }, { motor.stopMotor() })

    fun runIntake(power: () -> Double): Command =
        runEnd({ motor.set(power()) }, { motor.stopMotor() })

    private val intakeSpinUpTimeout by DashboardMeasure(Units.Seconds, 0.3.sec, "Arm")

    fun runIntakeUntilPresent(power: Double, stallTimeout: Time? = null): Command {
        val spinUp =
            Commands.waitUntil { motor.velocity?.let { it > 0.degreesPerSecond } == true }
                .withTimeout(intakeSpinUpTimeout)
        val waitForStall = Commands.waitUntil {
            motor.velocity?.let { it <= 0.degreesPerSecond } == true
        }
        return Commands.deadline(
            spinUp.andThen(stallTimeout?.let(waitForStall::withTimeout) ?: waitForStall),
            runIntake(power),
        )
    }

    fun runIntakeUntilGone(power: Double): Command =
        runIntake(power).until { !presenceSensor.get() }

    fun sysIdQuasistatic(direction: SysIdRoutine.Direction): Command =
        sysId.quasistatic(direction).finallyDo(Runnable { motor.stopMotor() })

    fun sysIdDynamic(direction: SysIdRoutine.Direction): Command =
        sysId.dynamic(direction).finallyDo(Runnable { motor.stopMotor() })
}
