package org.firstinspires.ftc.teamcode.autonomous
import com.acmerobotics.roadrunner.Action
import com.acmerobotics.roadrunner.Pose2d
import com.acmerobotics.roadrunner.SequentialAction
import com.acmerobotics.roadrunner.SleepAction
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import org.firstinspires.ftc.teamcode.LocationShare
import org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive
import org.firstinspires.ftc.teamcode.subsystems.Catapult
import org.firstinspires.ftc.teamcode.subsystems.Collection
import org.firstinspires.ftc.teamcode.subsystems.Pin
import org.firstinspires.ftc.teamcode.subsystems.Transfer
import org.firstinspires.ftc.teamcode.teleops.PandaGamepad
import org.firstinspires.ftc.teamcode.teleops.PandaTelemetryPacket


@Autonomous
class ShootHive : OpMode() {
    private lateinit var g1: PandaGamepad
    private lateinit var g2: PandaGamepad
    var beginPose = Pose2d (0.00,0.0,Math.toRadians(0.0))
    val shootPose = Pose2d (-48.0,-15.0,Math.toRadians(-23.0))
    lateinit var catapult: Catapult
    private lateinit var drive: MecanumDrive
    lateinit var transfer: Transfer
    lateinit var collection: Collection
    private lateinit var pin: Pin
    var finished = false
    lateinit var autoAction: Action


    override fun init() {
        catapult = Catapult(hardwareMap)
        drive = MecanumDrive(hardwareMap, beginPose)
        pin = Pin(hardwareMap)
        collection = Collection(hardwareMap)
        transfer = Transfer (hardwareMap)
        g1 = PandaGamepad(gamepad1)
        g2 = PandaGamepad(gamepad2)
        telemetry.addLine("Which side of field?\nD-pad Left for left\nD-pad Right for right" ,)

        autoAction = SequentialAction(
           transfer.loadBucket(),
            pin.Locked(),
            SleepAction(0.75),
            catapult.Light(),
            SleepAction(5.0),
            pin.Shoot(),
            SleepAction(2.5),
            catapult.Release(),
            pin.Locked(),


            )
    }
    var q0Answered: Boolean = false
    var q1Answered: Boolean = false
    var WaitTime: Double = 0.0
    override fun init_loop() {
        super.init_loop()
        val packet = PandaTelemetryPacket(telemetry)
        var StartX: Double
        var StartY: Double
        var StartHead: Double
        if(!q0Answered) {
            if (g1.dpadLeft.justPressed()) {
                telemetry.clear()
                StartX = 72.0 //this is a PLACEHOLDER value
                StartY = 36.0 //this is a PLACEHOLDER value
                StartHead = 90.0 //this is a PLACEHOLDER value
                q0Answered = true
            } else if (g1.dpadRight.justPressed()) {
                telemetry.clear()
                StartX = -72.0 //PLACEHOLDER value
                StartY = 36.0 //PLACEHOLDER value
                StartHead = -90.0 //PLACEHOLDER value
                q0Answered = true
            }
            if (q0Answered) {
                telemetry.addLine("How long to wait?\n D-Pad Up Increases wait\n D-Pad Down Decreases wait")
                telemetry.addData("Wait Time", WaitTime)
            }

        }
        if(!q1Answered) {
            if (g1.dpadUp.justPressed()) {
                WaitTime += 1
                telemetry.addData("Wait Time", WaitTime)
            }
            if(g1.dpadDown.justPressed()){
                WaitTime+= -1
                telemetry.addData("Wait Time", WaitTime)
            }
        }
    }

    override fun loop() {
        val packet = PandaTelemetryPacket(telemetry)
        if (!finished) {
            if (!autoAction.run(packet)) finished = true
        }
        drive.updatePoseEstimate()

        telemetry.addData("x", drive.localizer.pose.position.x)
        telemetry.addData("y", drive.localizer.pose.position.y)
        telemetry.addData("heading (deg)", Math.toDegrees(drive.localizer.pose.heading.toDouble()))
    }
    override fun stop() {
        LocationShare.robotLocation = drive.localizer.pose
    }

}
