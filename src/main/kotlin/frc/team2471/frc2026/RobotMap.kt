@file:Suppress("unused")

package frc.team2471.frc2026

import com.ctre.phoenix6.CANBus
import org.team2471.frc.lib.hardware.CANDevice.Companion.bus
import org.wpilib.hardware.bus.CANPort

object AnalogSensors {
}

object DigitalSensors {
    const val INTAKE_STOP_SENSOR_0 = 9
    const val INTAKE_STOP_SENSOR_1 = 1
}

object Sparks { // SPARK REV motors
}

object Bus {
    val canSpeedStatus = CANBus.setSystemcoreCANSpeed(CANPort.CAN_S2, CANBus.CANSpeed.CANFD_CTRE) // Tell S2 on Systemcore to run CTRE FD. MUST be called BEFORE the S2 CANBus is created.
    // CAN ports on Systemcore
    val CAN_0 = CANBus(CANPort.CAN_S0)
    val CAN_1 = CANBus(CANPort.CAN_S1)
    val CAN_2 = CANBus(CANPort.CAN_S2)
    val CAN_3 = CANBus(CANPort.CAN_S3)
    val CAN_4 = CANBus(CANPort.CAN_S4)

    val TURRET_CAN = CANBus("Ken A Vore")
    val INTAKE_CAN = CANBus("Intake A Vore")
}

object Talons { // TalonFX CTRE motors
    val FRONT_RIGHT_DRIVE = 23
    val FRONT_RIGHT_STEER = 22

    val FRONT_LEFT_DRIVE = 16
    val FRONT_LEFT_STEER = 15

    val BACK_RIGHT_DRIVE = 1
    val BACK_RIGHT_STEER = 24

    val BACK_LEFT_DRIVE = 10
    val BACK_LEFT_STEER = 11



    val INTAKE_DEPLOY_0 = 21 bus Bus.CAN_1
    val INTAKE_DEPLOY_1 = (if (Robot.isCompBot) 20 else -1) bus Bus.CAN_1
    val INTAKE_ROLLER_0 = 12 bus Bus.CAN_1
    val INTAKE_ROLLER_1 = 13 bus Bus.CAN_1

    val SHOOTER_HOOD = 6 bus Bus.CAN_1

    // if electrical problem, add 1 (they started at 1 smh)
    val SHOOTER_0 = 4 bus Bus.CAN_1
    val SHOOTER_1 = 5 bus Bus.CAN_1

    val TURRET_0 = 7 bus Bus.CAN_1
    val TURRET_1 = 8 bus Bus.CAN_1

    val SPIN_0 = 2 bus Bus.CAN_1
    val SPIN_1 = 3 bus Bus.CAN_1
    val SIDETAKE = 19 bus Bus.CAN_1
    val UPTAKE = 18 bus Bus.CAN_1
}

object CANCoders {
    val FRONT_RIGHT = 31
    val FRONT_LEFT = 30
    val BACK_RIGHT = 32
    val BACK_LEFT = 33

    val TURRET_0 = 35 bus Bus.CAN_1
    val TURRET_1 = 36 bus Bus.CAN_1

    val HOOD = 37 bus Bus.CAN_1
}

object PWMPort {
}

object ServoPort {
}

object CANSensors {
    val PIGEON = 34
    val TURRET_PIGEON = 37 bus Bus.CAN_1
}

object I2CPort {
}