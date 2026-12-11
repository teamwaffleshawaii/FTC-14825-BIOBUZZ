package com.example.meepmeeptesting;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

import java.awt.Image;
import java.io.IOException;

import javax.imageio.ImageIO;

/** Visualizes the current RedOffset and BlueOffset autonomous routes. */
public class MeepMeepTesting {
    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(700);

        // Match the fast-crossing limits used by the Offset autonomous routines.
        RoadRunnerBotEntity redOffsetBot = new DefaultBotBuilder(meepMeep)
                .setConstraints(95, 90, Math.PI * 1.5, Math.PI * 1.5, 14.5)
                .build();
        RoadRunnerBotEntity blueOffsetBot = new DefaultBotBuilder(meepMeep)
                .setConstraints(95, 90, Math.PI * 1.5, Math.PI * 1.5, 14.5)
                .build();

        // Red Offset: shoot preload, cross to flower, shoot, then park.
        redOffsetBot.runAction(redOffsetBot.getDrive().actionBuilder(
                        new Pose2d(60, -36, Math.toRadians(180)))
                .strafeToLinearHeading(new Vector2d(48, -42), Math.toRadians(150))
                .strafeToLinearHeading(new Vector2d(0, -33), Math.toRadians(0))
                .strafeToLinearHeading(new Vector2d(-66, -23), Math.toRadians(17))
                .splineTo(new Vector2d(-38, -27), Math.toRadians(180))
                .strafeToLinearHeading(new Vector2d(-66, -23), Math.toRadians(180))
                .strafeToLinearHeading(new Vector2d(-40, -30), Math.toRadians(180))
                .strafeToLinearHeading(new Vector2d(-45, -10), Math.toRadians(-1))
                .strafeToLinearHeading(new Vector2d(-55, -25), Math.toRadians(17))
                .strafeToLinearHeading(new Vector2d(-50, -40), Math.toRadians(90))
                .strafeToLinearHeading(new Vector2d(-47, -50), Math.toRadians(90))
                .build());

        // Blue Offset: mirrored Red Offset route.
        blueOffsetBot.runAction(blueOffsetBot.getDrive().actionBuilder(
                        new Pose2d(-60, 36, Math.toRadians(0)))
                .strafeToLinearHeading(new Vector2d(-48, 36), Math.toRadians(330))
                .strafeToLinearHeading(new Vector2d(0, 38), Math.toRadians(180))
                .splineToLinearHeading(new Pose2d(38, 20, Math.toRadians(200)), Math.toRadians(-10))
                .splineTo(new Vector2d(38, 36), Math.toRadians(0))
                .strafeToLinearHeading(new Vector2d(61, 23), Math.toRadians(0))
                .splineToLinearHeading(new Pose2d(40, 36, Math.toRadians(0)), Math.toRadians(180))
                .strafeToLinearHeading(new Vector2d(45, 10), Math.toRadians(179))
                .strafeToLinearHeading(new Vector2d(55, 25), Math.toRadians(197))
                .strafeToLinearHeading(new Vector2d(50, 40), Math.toRadians(270))
                .strafeToLinearHeading(new Vector2d(47, 50), Math.toRadians(270))
                .build());

        Image fieldImage;
        try (java.io.InputStream imageStream =
                     MeepMeepTesting.class.getResourceAsStream("/biobuzz.png")) {
            if (imageStream == null) {
                throw new IOException("biobuzz.png is missing from src/main/resources.");
            }
            fieldImage = ImageIO.read(imageStream);
            if (fieldImage == null) {
                throw new IOException("biobuzz.png could not be read as an image.");
            }
        } catch (IOException e) {
            throw new RuntimeException("Could not load the BIOBUZZ field image.", e);
        }

        meepMeep.setBackground(fieldImage)
                .setDarkMode(true)
                .setBackgroundAlpha(1.0f)
                .addEntity(redOffsetBot)
                .addEntity(blueOffsetBot)
                .start();
    }
}
