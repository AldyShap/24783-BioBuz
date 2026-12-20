package org.firstinspires.ftc.teamcode.subsystems;

import static org.mockito.Mockito.verify;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.pedro.subsystems.Intake;
import org.firstinspires.ftc.teamcode.pedro.subsystems.Stopper;
import org.junit.Before;
import org.junit.Test;
import org.mockito.Mock;
import org.mockito.MockitoAnnotations;

public class IntakeSubsystemTest {
    @Mock
    private DcMotor intakeMotor;
    @Mock
    private Stopper stopper;
    private Intake intake;

    @Before
    public void setup() {
        MockitoAnnotations.openMocks(this);

        intake = new Intake(
                intakeMotor,
                stopper
        );
    }

    @Test
    public void spin_shouldSetPowerAndStopperPosition() {
        intake.spin();

        verify(intakeMotor).setPower(1.0);
        verify(stopper).set_stopper_position();
    }

    @Test
    public void feedOn_shouldSetPowerAndFeedPosition() {
        intake.feedOn();

        verify(intakeMotor).setPower(1.0);
        verify(stopper).set_feed_position();
    }


}
