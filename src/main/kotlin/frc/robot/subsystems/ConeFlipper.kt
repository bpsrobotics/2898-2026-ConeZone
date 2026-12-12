package frc.robot.subsystems

import com.revrobotics.spark.SparkLowLevel.MotorType
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.SubsystemBase
import frc.robot.utils.SparkWrapper
import frc.robot.utils.degreesPerSecond

object ConeFlipper : SubsystemBase() {
    object Constants {
        const val MOTOR_ID = 16
    }

    private val motor =
        SparkWrapper(Constants.MOTOR_ID, MotorType.kBrushless) {
            smartCurrentLimit(10)
            inverted(true)
        }

    init {
        defaultCommand = stow()
    }

    fun stow(): Command =
        this.run { motor.set(-1.0) }
            .until {
                val velocity = motor.velocity
                velocity != null && velocity >= 0.1.degreesPerSecond
            }

    fun extend(): Command = this.run { motor.set(0.7) }
}
