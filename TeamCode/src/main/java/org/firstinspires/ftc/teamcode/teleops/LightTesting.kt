package org.firstinspires.ftc.teamcode.teleops

import com.acmerobotics.roadrunner.Action
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive
import org.firstinspires.ftc.teamcode.subsystems.Light

@TeleOp
class LightTesting : OpMode() {
    private lateinit var drive: MecanumDrive
    private lateinit var g1: PandaGamepad
    private lateinit var g2: PandaGamepad
    private lateinit var light: Light
    private var runningActions: MutableList<Action> = ArrayList()
    private var lastTime: Double = 0.0

    override fun init() {
        g1 = PandaGamepad(gamepad1)
        g2 = PandaGamepad(gamepad2)
        light = Light(hardwareMap)
    }

    override fun start() {
        lastTime = runtime
    }

    fun getDeltaTime(): Double {
        val newTime = runtime
        val deltaTime: Double = newTime - lastTime
        lastTime = newTime
        return deltaTime
    }

    override fun loop() {

        //update delta time
        val deltaTime = getDeltaTime()

        //update gamepad values
        g1.update()
        g2.update()

        //run and update actions
        val packet = PandaTelemetryPacket(telemetry)

        val newActions: MutableList<Action> = ArrayList()
        for (action in runningActions) {
            action.preview(packet.fieldOverlay())
            //telemetry.addLine(action.toString())
            if (action.run(packet)) {
                newActions.add(action)
            }
        }
        runningActions = newActions

        telemetry.addData("seconds/loop", deltaTime)

        if (g1.dpadRight.justPressed()) {
            runningActions.add(light.Yellow())
        }
        if (g1.dpadLeft.justPressed()) {
            runningActions.add(light.Red())
        }


        }
    }
