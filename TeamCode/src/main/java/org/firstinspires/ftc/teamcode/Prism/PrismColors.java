package org.firstinspires.ftc.teamcode.Prism;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// Run once over I2C to save the LED looks to the Prism, then switch artboards with PWM.
// A = gold snakes on teal (artboard 0), B = flashing red (artboard 1), X = solid teal (artboard 2)
@TeleOp(name = "Prism Artboards")
public class PrismColors extends OpMode {

    private final Color gold = new Color(255, 115, 0);
    private final Color teal = new Color(0, 200, 180);
    private GoBildaPrismDriver prism;

    @Override
    public void init() {
        prism = hardwareMap.get(GoBildaPrismDriver.class, "prism");
        prism.setStripLength(12); // two daisy chained strips, 0-5 and 6-11
    }

    @Override
    public void loop() {
        if (gamepad1.aWasPressed()) {
            // second strip is mounted the other way, so its direction is opposite
            save(GoBildaPrismDriver.Artboard.ARTBOARD_0, snake(0, 5, Direction.Backward), snake(6, 11, Direction.Forward));
        }
        if (gamepad1.dpadUpWasPressed()) {
            // save the snakes again once both layers have finished writing
            prism.saveCurrentAnimationsToArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_0);
        }
        if (gamepad1.yWasPressed()) {
            // reload the saved snakes so both layers start together
            prism.loadAnimationsFromArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_0);
        }
        if (gamepad1.bWasPressed()) {
            // 400ms cycle, 200ms red, 200ms off
            save(GoBildaPrismDriver.Artboard.ARTBOARD_1, new PrismAnimations.Blink(Color.RED, Color.TRANSPARENT, 400, 200));
        }
        if (gamepad1.xWasPressed()) {
            // brightness 100, LEDs 0 to 11
            save(GoBildaPrismDriver.Artboard.ARTBOARD_2, new PrismAnimations.Solid(teal, 100, 0, 11));
        }
    }

    // length 9, spacing 3, repeat after 15, speed 0.13, 7 gold snakes on teal
    private PrismAnimations.Snakes snake(int start, int stop, Direction direction) {
        PrismAnimations.Snakes snake = new PrismAnimations.Snakes(11, 3, 15, teal, 0.3f, direction,
                gold, gold, gold, gold, gold, gold, gold);
        snake.setStartIndex(start);
        snake.setStopIndex(stop);
        return snake;
    }

    // each animation goes on its own layer
    private void save(GoBildaPrismDriver.Artboard artboard, PrismAnimations.AnimationBase... animations) {
        prism.clearAllAnimations();
        for (int i = 0; i < animations.length; i++) {
            prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.values()[i], animations[i]);
        }
        prism.saveCurrentAnimationsToArtboard(artboard);
        telemetry.addData("Saved", artboard);
    }
}
