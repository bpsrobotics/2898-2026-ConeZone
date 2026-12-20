package frc.robot.utils

import edu.wpi.first.networktables.NetworkTableInstance
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser
import org.junit.jupiter.api.Assertions.assertArrayEquals
import org.junit.jupiter.api.Assertions.assertEquals
import org.junit.jupiter.api.Test

class NetworkTableDashboardTest {
    @Test
    fun chooserAcceptsSelectionsFromBothElasticProtocols() {
        NetworkTableInstance.create().use { instance ->
            NetworkTableDashboard.setNetworkTableInstance(instance)
            try {
                SendableChooser<Int>().use { chooser ->
                    chooser.setDefaultOption("None", 0)
                    chooser.addOption("Left Tower", 1)
                    chooser.addOption("Right Tower", 2)
                    NetworkTableDashboard.putData("Auto Chooser", chooser)

                    val table = instance.getTable("Auto Chooser")
                    assertArrayEquals(
                        arrayOf("None", "Left Tower", "Right Tower"),
                        table.getEntry("options").getStringArray(emptyArray<String>()),
                    )
                    assertEquals("None", table.getEntry("selected/value").getString(""))

                    table.getEntry("selected/tune").setString("Left Tower")
                    NetworkTableDashboard.updateValues()
                    NetworkTableDashboard.updateValues()
                    assertEquals(1, chooser.selected)
                    assertEquals("Left Tower", table.getEntry("selected/value").getString(""))

                    table.getEntry("selected").setString("Right Tower")
                    NetworkTableDashboard.updateValues()
                    NetworkTableDashboard.updateValues()
                    assertEquals(2, chooser.selected)
                    assertEquals("Right Tower", table.getEntry("active").getString(""))
                    assertEquals("Right Tower", table.getEntry("selected/value").getString(""))
                }
            } finally {
                NetworkTableDashboard.setNetworkTableInstance(NetworkTableInstance.getDefault())
            }
        }
    }
}
