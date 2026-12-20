// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
package frc.robot.utils

import edu.wpi.first.networktables.NetworkTableEntry
import edu.wpi.first.networktables.NetworkTableInstance
import edu.wpi.first.util.sendable.Sendable
import edu.wpi.first.util.sendable.SendableRegistry
import edu.wpi.first.wpilibj.smartdashboard.SendableBuilderImpl
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser
import java.util.function.Consumer
import java.util.function.Supplier

/** SmartDashboard-style access to entries and sendables at the NetworkTables root. */
object NetworkTableDashboard {
    @Volatile private var table = NetworkTableInstance.getDefault().getTable("/")
    private val sendables = mutableMapOf<String, Sendable>()
    private val listenerTasks = mutableListOf<Runnable>()

    @Synchronized
    fun setNetworkTableInstance(instance: NetworkTableInstance) {
        table = instance.getTable("/")
        sendables.clear()
    }

    @Synchronized
    fun putData(key: String, data: Sendable) {
        val path = key.trimStart('/')
        if (sendables[path] === data) return

        val dataTable = table.getSubTable(path)
        val builder = if (data is SendableChooser<*>) ChooserBuilder() else SendableBuilderImpl()
        builder.setTable(dataTable)
        SendableRegistry.publish(data, builder)
        builder.startListeners()
        dataTable.getEntry(".name").setString(path)
        sendables[path] = data
    }

    fun putData(value: Sendable) {
        val name = SendableRegistry.getName(value)
        if (name.isNotEmpty()) putData(name, value)
    }

    @Synchronized
    fun getData(key: String): Sendable =
        requireNotNull(sendables[key.trimStart('/')]) { "No sendable published at $key" }

    fun getEntry(key: String): NetworkTableEntry = table.getEntry(key.trimStart('/'))

    fun containsKey(key: String): Boolean = table.containsKey(key.trimStart('/'))

    fun getKeys(types: Int = 0): Set<String> = table.getKeys(types)

    fun setPersistent(key: String) = getEntry(key).setPersistent()

    fun clearPersistent(key: String) = getEntry(key).clearPersistent()

    fun isPersistent(key: String): Boolean = getEntry(key).isPersistent

    fun putBoolean(key: String, value: Boolean): Boolean = getEntry(key).setBoolean(value)

    fun setDefaultBoolean(key: String, defaultValue: Boolean): Boolean =
        getEntry(key).setDefaultBoolean(defaultValue)

    fun getBoolean(key: String, defaultValue: Boolean): Boolean =
        getEntry(key).getBoolean(defaultValue)

    fun putNumber(key: String, value: Double): Boolean = getEntry(key).setDouble(value)

    fun setDefaultNumber(key: String, defaultValue: Double): Boolean =
        getEntry(key).setDefaultDouble(defaultValue)

    fun getNumber(key: String, defaultValue: Double): Double = getEntry(key).getDouble(defaultValue)

    fun putString(key: String, value: String): Boolean = getEntry(key).setString(value)

    fun setDefaultString(key: String, defaultValue: String): Boolean =
        getEntry(key).setDefaultString(defaultValue)

    fun getString(key: String, defaultValue: String): String = getEntry(key).getString(defaultValue)

    fun putBooleanArray(key: String, value: BooleanArray): Boolean =
        getEntry(key).setBooleanArray(value)

    fun setDefaultBooleanArray(key: String, defaultValue: BooleanArray): Boolean =
        getEntry(key).setDefaultBooleanArray(defaultValue)

    fun getBooleanArray(key: String, defaultValue: BooleanArray): BooleanArray =
        getEntry(key).getBooleanArray(defaultValue)

    fun putBooleanArray(key: String, value: Array<Boolean>): Boolean =
        getEntry(key).setBooleanArray(value)

    fun setDefaultBooleanArray(key: String, defaultValue: Array<Boolean>): Boolean =
        getEntry(key).setDefaultBooleanArray(defaultValue)

    fun getBooleanArray(key: String, defaultValue: Array<Boolean>): Array<Boolean> =
        getEntry(key).getBooleanArray(defaultValue)

    fun putNumberArray(key: String, value: DoubleArray): Boolean =
        getEntry(key).setDoubleArray(value)

    fun setDefaultNumberArray(key: String, defaultValue: DoubleArray): Boolean =
        getEntry(key).setDefaultDoubleArray(defaultValue)

    fun getNumberArray(key: String, defaultValue: DoubleArray): DoubleArray =
        getEntry(key).getDoubleArray(defaultValue)

    fun putNumberArray(key: String, value: Array<Double>): Boolean =
        getEntry(key).setDoubleArray(value)

    fun setDefaultNumberArray(key: String, defaultValue: Array<Double>): Boolean =
        getEntry(key).setDefaultDoubleArray(defaultValue)

    fun getNumberArray(key: String, defaultValue: Array<Double>): Array<Double> =
        getEntry(key).getDoubleArray(defaultValue)

    fun putStringArray(key: String, value: Array<String>): Boolean =
        getEntry(key).setStringArray(value)

    fun setDefaultStringArray(key: String, defaultValue: Array<String>): Boolean =
        getEntry(key).setDefaultStringArray(defaultValue)

    fun getStringArray(key: String, defaultValue: Array<String>): Array<String> =
        getEntry(key).getStringArray(defaultValue)

    fun putRaw(key: String, value: ByteArray): Boolean = getEntry(key).setRaw(value)

    fun setDefaultRaw(key: String, defaultValue: ByteArray): Boolean =
        getEntry(key).setDefaultRaw(defaultValue)

    fun getRaw(key: String, defaultValue: ByteArray): ByteArray = getEntry(key).getRaw(defaultValue)

    fun postListenerTask(task: Runnable) {
        synchronized(listenerTasks) { listenerTasks.add(task) }
    }

    @Synchronized
    fun updateValues() {
        val tasks =
            synchronized(listenerTasks) { listenerTasks.toList().also { listenerTasks.clear() } }
        tasks.forEach(Runnable::run)
        sendables.values.forEach(SendableRegistry::update)
    }

    private class ChooserBuilder : SendableBuilderImpl() {
        override fun addStringProperty(
            key: String,
            getter: Supplier<String>?,
            setter: Consumer<String>?,
        ) {
            super.addStringProperty(key, getter, setter)
            // Elastic 2027 reads and writes the same chooser through the new topic names.
            when (key) {
                "active" -> super.addStringProperty("selected/value", getter, null)
                "selected" -> super.addStringProperty("selected/tune", null, setter)
            }
        }
    }
}
