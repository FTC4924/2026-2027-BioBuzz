package org.firstinspires.ftc.teamcode.autonomous
import com.acmerobotics.roadrunner.Action
import com.acmerobotics.roadrunner.Pose2d
import com.acmerobotics.roadrunner.SequentialAction
import com.acmerobotics.roadrunner.SleepAction
import com.acmerobotics.roadrunner.Vector2d
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import org.firstinspires.ftc.teamcode.LocationShare
import org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive
import org.firstinspires.ftc.teamcode.subsystems.Catapult
import org.firstinspires.ftc.teamcode.subsystems.Collection
import org.firstinspires.ftc.teamcode.subsystems.Pin
import org.firstinspires.ftc.teamcode.subsystems.Ramp_Decode
import org.firstinspires.ftc.teamcode.subsystems.Shooter
import org.firstinspires.ftc.teamcode.subsystems.Transfer
import org.firstinspires.ftc.teamcode.teleops.PandaTelemetryPacket


@Autonomous
class MoveNShootHive : OpMode() {

    val beginPose = Pose2d (0.0,0.0,Math.toRadians(135.0))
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

        autoAction = SequentialAction(
           transfer.loadBucket(),
            pin.Locked(),
            SleepAction(0.75),
            catapult.Light(),
            SleepAction(1.0),
            pin.Shoot(),
            SleepAction(2.5),
            catapult.Release(),
            pin.Locked(),
            drive.actionBuilder(beginPose)
                .strafeTo(Vector2d(3.0, -0.0))
                .build()
        )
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
