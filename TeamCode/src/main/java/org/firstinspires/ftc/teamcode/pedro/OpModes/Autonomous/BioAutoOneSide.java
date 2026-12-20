package org.firstinspires.ftc.teamcode.pedro.OpModes.Autonomous;


import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.subsystems.Intake;
import org.firstinspires.ftc.teamcode.pedro.subsystems.Shooter;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name="AutoRedLotus")
public class BioAutoOneSide extends OpMode {

    private Follower follower;

    private Intake intake;
    private Shooter shooter;


    private final PoseFactory p = PoseFactory.degrees();

    // ---------------------- Poses ----------------------
    private Pose pre_start_pose = p.of(58.36, 8.27, 90);
    private Pose startPose = p.of(57.86, 17.47, 90);
    private Pose preHuman_pose = p.of(24.36, 9.05, 180);
    private Pose human_take_pose = p.of(12.27, 8.93, 180);
    private Pose shoot2_pose = p.of(58.63, 123.46, 270); // control point (cp4) : (18.26, 89.2)
    private Pose preFlower_pose = p.of(46.7, 122.25, 90); // control point (cp1): (53.05, 110.04)
    private Pose flower_pose = p.of(46.93, 131.22, 90);
    private Pose shoot3_pose = p.of(59.3, 123.06, 270); // control point (cp2): (47.88, 109.87)
    private Pose park_pose = p.of(10.15, 98.67, 0); // control point (cp3): (35.39, 86.51)

    // ---------------------- Control points ----------------------
    private Pose cp1 = p.of(53.05, 110.04, 90); // Shoot --> Preflower
    private Pose cp2 = p.of(47.88, 109.87, 270); // Taking flowers --> Shoot
    private Pose cp3 = p.of(35.39, 86.51, 90); // Shoot --> Parking

    private Pose cp4 = p.of(18.26, 89.2, 270); // Taking from human zone --> Shoot in opposite

    private Pose cp5 = p.of(0, 24.3, 90); // Shoot (from starting point) --> Preflower

    private Pose cp6 = p.of(4.77, 54.68, 90);

    // ---------------------- Paths (Original path plan) ----------------------
    private Path Pre_Start_to_Start() {
        return line(pre_start_pose, startPose).linear(pre_start_pose, startPose);
    }
    private Path Start_to_PreHuman() {
        return line(startPose, preHuman_pose).linear(startPose, preHuman_pose);
    }

    private Path PreHuman_toHuman() {
        return line(preHuman_pose, human_take_pose).linear(preHuman_pose, human_take_pose);
    }

    private Path Human_to_shoot2() {
        return curve(human_take_pose, cp4, shoot2_pose).linear(human_take_pose, shoot2_pose);
    }

    private Path shoot2_to_PreFlower() {
        return curve(shoot2_pose, cp1, preFlower_pose).linear(shoot2_pose, preFlower_pose);
    }

    private Path Preflower_to_Flower() {
        return line(preFlower_pose, flower_pose).linear(preFlower_pose, flower_pose);
    }

    private Path Flower_to_shoot3() {
        return curve(flower_pose, cp2, shoot3_pose).linear(flower_pose, shoot3_pose);
    }

    private Path Shoot3_to_Park() {
        return curve(shoot3_pose, cp3, park_pose).linear(shoot3_pose, park_pose);
    }


    // --------------------- Second Scenery development -----------------------
    private Path Human_To_Shoot1() {
        return line(human_take_pose, startPose).linear(preHuman_pose, startPose);
    }

    private Path Start_to_Preflower() {
        return curve(startPose, cp5, preFlower_pose).linear(startPose, preFlower_pose);
    }

    private Path Start_to_Park() {
        return curve(startPose, cp6, park_pose).linear(startPose, park_pose);
    }

    // --------------------------- Quant Scenery Dev RED ALLIANCE second side
    private Pose Second_start_pose = p.of(59.64, 133.53, 270);
    private Pose shoot3_pose_red = p.of(59.8, 122.01, 270);

    private Pose SHoot_Red_toPark = p.of(8.89, 117.35, 0);

    private Path PreStart_to_Shoot() {
        return line(Second_start_pose, shoot3_pose_red).linear(Second_start_pose, shoot3_pose_red);
    }
    private Path Shoot3_to_ParkRED() {
        return line(shoot3_pose_red, SHoot_Red_toPark).linear(shoot3_pose_red, SHoot_Red_toPark);
    }

    // ----------------------------------- Exception Scenery Dev Blue ALLIANCE second side --------------
    private Pose Exception_start_pose = p.of(133.17, 8.45, 180);
    private Pose Exception_park_pose = p.of(132.75, 21.57, 180);

    private Path Start_to_Park_Exception() {
        return line(Exception_start_pose, Exception_park_pose).linear(Exception_start_pose, Exception_park_pose);
    }


    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(Second_start_pose);

        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
    }

    @Override
    public void start() {
        schedule(
                autoRoutine7RedLotus()
        );
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());

        telemetry.addData("Current RPM", shooter.getRPM());
        telemetry.addData("Is ready to shoot: ", shooter.isReady()? "Yes": "Not yet");
        telemetry.update();
    }

    // ---------------------- Original action plan ------------------------
    private Command autoRoutine() {
        return sequential(
                Shoot(),
                follow(follower, Start_to_PreHuman()),
                parallel(
                        follow(follower, PreHuman_toHuman()),
                        TakeBalls()
                ),
                follow(follower, Human_to_shoot2()),
                Shoot(),
                follow(follower, shoot2_to_PreFlower()),
                parallel(
                        follow(follower, Preflower_to_Flower()),
                        TakeBalls()
                ),
                parallel(
                        follow(follower, Flower_to_shoot3()),
                        SpinUp()
                ),
                Shoot(),
                follow(follower, Shoot3_to_Park())
        );
    }

    // -------------------------- Second scenery development ---------------------------
    private Command autoRoutine2() {
        return sequential(
                Shoot(),
                follow(follower, Start_to_PreHuman()),
                parallel(
                        follow(follower, PreHuman_toHuman()),
                        TakeBalls()
                ),
                parallel(
                        follow(follower, Human_To_Shoot1()),
                        SpinUp()
                ),
                Shoot(),
                follow(follower, Start_to_Preflower()),
                parallel(
                        follow(follower, Preflower_to_Flower()),
                        TakeBalls()
                ),
                parallel(
                        follow(follower, Flower_to_shoot3()),
                        SpinUp()
                ),
                Shoot(),
                follow(follower, Shoot3_to_Park())
        );
    }

    // ------------------- Scenery without flower One Side ---------------------------
    private Command autoRoutine3() {
        return sequential(
                follow(follower, Pre_Start_to_Start()),
                Shoot(),
                follow(follower, Start_to_PreHuman()),
                parallel(
                        follow(follower, PreHuman_toHuman()),
                        TakeBalls()
                ),
                parallel(
                        follow(follower, Human_To_Shoot1()),
                        SpinUp()
                ),
                Shoot(),

                follow(follower, Start_to_Park())
        );
    }

    // ----------------------- Scenery without flower two sides -----------------------
    private Command autoRoutine4() {
        return sequential(
                follow(follower, Pre_Start_to_Start()),
                Shoot(),
                follow(follower, Start_to_PreHuman()),
                parallel(
                        follow(follower, PreHuman_toHuman()),
                        TakeBalls()
                ),
                parallel(
                        follow(follower, Human_to_shoot2()),
                        SpinUp()
                ),
                Shoot(),
                follow(follower, Shoot3_to_Park())
        );
    }

    // QUANT Auto shoot --> park
    private Command autoRoutine5QUANT() {
        return sequential(
                waitMs(21000),
                follow(follower, PreStart_to_Shoot()),
                Shoot(),
                follow(follower, Shoot3_to_ParkRED())
        );
    }

    // Auto Exception shoot -> park
    private Command autoRoutine6Exception() {
        return sequential(
                follow(follower, Start_to_Park_Exception())
        );
    }

    // PlayOff Venom & RedLotus Auto
    private Command autoRoutine7RedLotus() {
        return sequential(
                follow(follower, PreStart_to_Shoot()),
                Shoot(),
                follow(follower, Shoot3_to_ParkRED())
        );
    }

    private Command Shoot() {
        return sequential(
                SpinUp(),
                Feed()
        );
    }

    // ------------------ The original way to feed the shooter --------------------
    private Command Feed() {
        return sequential(
                Command.build()
                        .setStart(() -> intake.feedOn())
                        .setDone(() -> true),
                waitMs(2500),
                Command.build()
                        .setStart(() -> {
                            intake.feedOff();
                            shooter.stop();
                        })
                        .setDone(() -> true)
        );

    }
    // ----------------------- Test way to feed the shooter --------------------------------
    private Command Feed_Test() {
        return sequential(
                Command.build()
                        .setStart(() -> intake.feedOn())
                        .setDone(() -> true),
                waitMs(1500),
                Command.build()
                        .setStart(() -> {
                            intake.feedOff();
                        })
                        .setDone(() -> true),
                waitMs(500),
                Command.build()
                        .setStart(() -> intake.feedOn())
                        .setDone(() -> true),
                waitMs(1000),
                Command.build()
                        .setStart(() -> {
                            intake.feedOff();
                            shooter.stop();
                        })
        );


    }

    private Command TakeBalls() {
        return sequential(
                Command.build()
                        .setStart(() -> shooter.stop())
                        .setDone(() -> true),
                Command.build()
                        .setStart(() -> intake.spin())
                        .setDone(() -> true),
                waitMs(2500),
                Command.build()
                        .setStart(() -> intake.stop())
                        .setDone(() -> true)
        );

    }

    private Command SpinUp() {
        return Command.build()
                .setStart(() -> shooter.setRPM())
                .setDone(() -> shooter.isReady());
    }

    private Command DriveStop() {
        return Command.build()
                .setStart(() -> {
                    follower.stop();
                })
                .setDone(() -> true);
    }

}



