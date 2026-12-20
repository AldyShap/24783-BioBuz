package org.firstinspires.ftc.teamcode.Utilities;

import org.junit.Test;
import org.junit.Assert;

//import static org.junit.jupiter.api.Assertions.*;
import org.firstinspires.ftc.teamcode.pedro.OpModes.Controllers.VelocityController;
public class VelocityControllerTest {

    @Test
    public void controllerReturnsExpectedOutput() {
        // Arrange
        VelocityController controller = new VelocityController(
                0.0005,
                0.05,
                0.0002,
                0.00025,
                2500.0,
                3500.0
        );

        // Act
        double output = controller.calculate(2500, 2000);

        // Assert
        Assert.assertTrue(Double.isFinite(output));
    }
}
