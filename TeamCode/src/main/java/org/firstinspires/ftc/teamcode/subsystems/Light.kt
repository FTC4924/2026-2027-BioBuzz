package org.firstinspires.ftc.teamcode.subsystems

import com.acmerobotics.dashboard.telemetry.TelemetryPacket
import com.acmerobotics.roadrunner.Action
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.DigitalChannel

class Light(hardwareMap: HardwareMap) {

    init {
        // Below has to be in init for some reason
        val limitSwitch = hardwareMap.get(DigitalChannel::class.java, "switch")
        limitSwitch.setMode(DigitalChannel.Mode.INPUT)
    }

    /**
     * @param position the position of the scoringArm in that state, -1 means we don't currently
     * know the position of the scoringArm
     */
    enum class LightPosition(val position: Double) {
        //WARNING!!!! PLEASE When using actuonix linear servos minum is o.25 and max is .75 NOT 0 and 1
        Green(0.50),
        Red(0.20),
        Yellow( 0.40)

    }


    var lightPosition = LightPosition.Green        // keeps track of our state. Start in locked!

    // initialize our servo, pin, and map it from the hardware file
    private val light = hardwareMap.get(Servo::class.java, "light")



    //Whenever we are moving the pin, we use this class to set the state
    inner class SetState(private val state: LightPosition) : Action {
        private var initialized = false

        @Suppress("PARAMETER_NAME_CHANGED_ON_OVERRIDE")
        override fun run(packet: TelemetryPacket): Boolean {
            if (!initialized) {
                lightPosition = state // keep track of what state we are in
                light.position = state.position
                initialized = true
            }
            return false
        }
    }

    fun Green(): Action = SetState(LightPosition.Green)
    fun Red(): Action = SetState (LightPosition.Red)
    fun Yellow(): Action = SetState (LightPosition.Yellow)

}