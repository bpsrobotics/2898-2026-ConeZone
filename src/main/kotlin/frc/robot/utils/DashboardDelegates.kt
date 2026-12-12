package frc.robot.utils

import edu.wpi.first.networktables.NetworkTableEntry
import edu.wpi.first.units.Measure
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser
import kotlin.reflect.KClass
import kotlin.reflect.KProperty
import edu.wpi.first.units.Unit as WpiUnit

fun mergePaths(parent: String, prop: String): String = if (parent == "") prop else "$parent/$prop"

class DashboardBooleanDelegate(
    private val entry: NetworkTableEntry,
    private val initialValue: Boolean,
    persist: Boolean = false,
) {
    operator fun getValue(thisRef: Any?, property: KProperty<*>): Boolean =
        entry.getBoolean(initialValue)

    operator fun setValue(thisRef: Any?, property: KProperty<*>, value: Boolean) {
        entry.setBoolean(value)
    }

    init {
        if (persist) {
            entry.setDefaultBoolean(initialValue)
            entry.setPersistent()
        } else {
            entry.setBoolean(initialValue)
            entry.clearPersistent()
        }
    }
}

@Suppress("unused")
class DashboardBoolean(
    private val initialValue: Boolean,
    private val path: String = "",
    private val persist: Boolean = false,
) {
    operator fun provideDelegate(thisRef: Any?, property: KProperty<*>): DashboardBooleanDelegate =
        DashboardBooleanDelegate(
            NetworkTableDashboard.getEntry(mergePaths(path, property.name)),
            initialValue,
            persist,
        )
}

class DashboardNumberPublisherDelegate(
    private val entry: NetworkTableEntry,
    private var value: Double,
    persist: Boolean = false,
) {
    operator fun getValue(thisRef: Any?, property: KProperty<*>): Double = value

    operator fun setValue(thisRef: Any?, property: KProperty<*>, value: Double) {
        this.value = value
        entry.setDouble(value)
    }

    init {
        if (persist) {
            entry.setDefaultDouble(value)
            entry.setPersistent()
        } else {
            entry.setDouble(value)
            entry.clearPersistent()
        }
    }
}

@Suppress("unused")
class DashboardNumberPublisher(
    private val value: Double,
    private val path: String = "",
    private val persist: Boolean = false,
) {
    operator fun provideDelegate(thisRef: Any?, property: KProperty<*>): DashboardNumberDelegate =
        DashboardNumberDelegate(
            NetworkTableDashboard.getEntry(mergePaths(path, property.name)),
            value,
            persist,
        )
}

class DashboardNumberDelegate(
    private val entry: NetworkTableEntry,
    private val initialValue: Double,
    persist: Boolean = false,
) {
    operator fun getValue(thisRef: Any?, property: KProperty<*>): Double =
        entry.getDouble(initialValue)

    operator fun setValue(thisRef: Any?, property: KProperty<*>, value: Double) {
        entry.setDouble(value)
    }

    init {
        if (persist) {
            entry.setDefaultDouble(initialValue)
            entry.setPersistent()
        } else {
            entry.setDouble(initialValue)
            entry.clearPersistent()
        }
    }
}

@Suppress("unused")
class DashboardNumber(
    private val initialValue: Double,
    private val path: String = "",
    private val persist: Boolean = false,
) {
    operator fun provideDelegate(thisRef: Any?, property: KProperty<*>): DashboardNumberDelegate =
        DashboardNumberDelegate(
            NetworkTableDashboard.getEntry(mergePaths(path, property.name)),
            initialValue,
            persist,
        )
}

/**
 * A [DashboardNumber]-style delegate for WPILib [Measure] values, stored in NetworkTables as a
 * double in [unit]. Fully general across dimensions, e.g.:
 * ```
 * var maxSpeed: LinearVelocity by DashboardMeasure(Units.MetersPerSecond, 15.1.feetPerSecond)
 * ```
 */
class DashboardMeasureDelegate<U : WpiUnit, M : Measure<U>>(
    private val entry: NetworkTableEntry,
    private val unit: U,
    private val initialValue: M,
    persist: Boolean = false,
) {
    // Safe: every concrete WPILib unit overrides of() to return its own measure type
    // (e.g. LinearVelocityUnit.of returns LinearVelocity).
    @Suppress("UNCHECKED_CAST") private fun fromDouble(value: Double): M = unit.of(value) as M

    operator fun getValue(thisRef: Any?, property: KProperty<*>): M =
        fromDouble(entry.getDouble(initialValue.`in`(unit)))

    operator fun setValue(thisRef: Any?, property: KProperty<*>, value: M) {
        entry.setDouble(value.`in`(unit))
    }

    init {
        if (persist) {
            entry.setDefaultDouble(initialValue.`in`(unit))
            entry.setPersistent()
        } else {
            entry.setDouble(initialValue.`in`(unit))
            entry.clearPersistent()
        }
    }
}

@Suppress("unused")
class DashboardMeasure<U : WpiUnit, M : Measure<U>>(
    private val unit: U,
    private val initialValue: M,
    private val path: String = "",
    private val persist: Boolean = false,
) {
    operator fun provideDelegate(
        thisRef: Any?,
        property: KProperty<*>,
    ): DashboardMeasureDelegate<U, M> =
        DashboardMeasureDelegate(
            NetworkTableDashboard.getEntry(mergePaths(path, property.name)),
            unit,
            initialValue,
            persist,
        )
}

class DashboardStringDelegate(
    private val entry: NetworkTableEntry,
    private val initialValue: String,
    persist: Boolean = false,
) {
    operator fun getValue(thisRef: Any?, property: KProperty<*>): String =
        entry.getString(initialValue)

    operator fun setValue(thisRef: Any?, property: KProperty<*>, value: String) {
        entry.setString(value)
    }

    init {
        if (persist) {
            entry.setDefaultString(initialValue)
            entry.setPersistent()
        } else {
            entry.setString(initialValue)
            entry.clearPersistent()
        }
    }
}

@Suppress("unused")
class DashboardString(
    private val initialValue: String,
    private val path: String = "",
    private val persist: Boolean = false,
) {
    operator fun provideDelegate(thisRef: Any?, property: KProperty<*>): DashboardStringDelegate =
        DashboardStringDelegate(
            NetworkTableDashboard.getEntry(mergePaths(path, property.name)),
            initialValue,
            persist,
        )
}

class DashboardEnumDelegate<T : Enum<T>>(
    key: String,
    enumClass: KClass<T>,
    initialValue: T,
    persist: Boolean = false,
) {
    val chooser = SendableChooser<T>()

    init {
        for (item in enumClass.java.enumConstants) {
            chooser.addOption(item.name, item)
        }
        chooser.setDefaultOption(initialValue.name, initialValue)
        NetworkTableDashboard.putData(key, chooser)
        if (persist) NetworkTableDashboard.setPersistent(key)
        else NetworkTableDashboard.clearPersistent(key)
    }

    operator fun getValue(thisRef: Any?, property: KProperty<*>): T {
        return chooser.selected
    }
}

@Suppress("unused")
class DashboardEnum<T : Enum<T>>(
    private val enumClass: KClass<T>,
    private val initialValue: T,
    private val path: String = "",
    private val persist: Boolean = false,
) {
    operator fun provideDelegate(thisRef: Any?, property: KProperty<*>) =
        DashboardEnumDelegate(mergePaths(path, property.name), enumClass, initialValue, persist)
}

class DashboardSelectDelegate<T>(
    key: String,
    values: Map<String, T>,
    initialValue: String,
    persist: Boolean = false,
) {
    val chooser = SendableChooser<T>()

    init {
        for ((key, value) in values) {
            chooser.addOption(key, value)
        }
        chooser.setDefaultOption(initialValue, values[initialValue]!!)
        if (persist) NetworkTableDashboard.setPersistent(key)
        else NetworkTableDashboard.clearPersistent(key)
    }

    operator fun getValue(thisRef: Any?, property: KProperty<*>): T = chooser.selected
}

@Suppress("unused")
class DashboardSelect<T>(
    private val values: Map<String, T>,
    private val initialValue: String,
    private val path: String = "",
    private val persist: Boolean = false,
) {
    operator fun provideDelegate(thisRef: Any?, property: KProperty<*>) =
        DashboardSelectDelegate(mergePaths(path, property.name), values, initialValue, persist)
}
