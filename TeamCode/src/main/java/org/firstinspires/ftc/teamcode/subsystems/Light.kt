package org.firstinspires.ftc.teamcode.subsystems

import com.acmerobotics.dashboard.telemetry.TelemetryPacket
import com.acmerobotics.roadrunner.Action
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.DigitalChannel

class Light(hardwareMap: HardwareMap) {

    val pinChecker: PinChecker = PinChecker(hardwareMap)

    private val hardwareMap: HardwareMap = hardwareMap
    /**
     * @param position the position of the scoringArm in that state, -1 means we don't currently
     * know the position of the scoringArm
     */
    enum class LightPosition(val position: Double) {
        Green(0.515),
        Red(0.28),
        Yellow( 0.36)
    }

     class PinChecker(hardwareMap: HardwareMap){
         val limitSwitch = hardwareMap.get(DigitalChannel::class.java, "switch")

         init {
             limitSwitch.setMode(DigitalChannel.Mode.INPUT)
         }

         enum class PinCheckerState() {
             JustPressed,
             Held,
             JustReleased,
             UnHeld
         }

         var state = PinCheckerState.UnHeld

         fun update() {
             if (!limitSwitch.state) {
                 if (state == PinCheckerState.UnHeld) state = PinCheckerState.JustPressed
                 else if (state == PinCheckerState.JustPressed) state = PinCheckerState.Held
             } else {
                 if (state == PinCheckerState.Held) state = PinCheckerState.JustReleased
                 else if (state == PinCheckerState.JustReleased) state = PinCheckerState.UnHeld
             }
         }

         var isHeld: Boolean = false

    }

    var lightPosition = LightPosition.Green        // keeps track of our state. Start in locked!

    // initialize our servo, pin, and map it from the hardware file
    private val light = hardwareMap.get(Servo::class.java, "light")

    init {
        light.position = 0.0
    }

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