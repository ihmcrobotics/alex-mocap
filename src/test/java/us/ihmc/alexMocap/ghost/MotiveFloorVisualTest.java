package us.ihmc.alexMocap.ghost;

import org.junit.jupiter.api.Test;
import us.ihmc.alexMocap.frames.GravityAlignedWorldFrame;
import us.ihmc.alexMocap.frames.TiltMeasurement;
import us.ihmc.euclid.referenceFrame.ReferenceFrame;
import us.ihmc.euclid.referenceFrame.tools.ReferenceFrameTools;
import us.ihmc.euclid.transform.RigidBodyTransform;
import us.ihmc.scs2.definition.visual.VisualDefinition;

import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The floor grid, whose only interesting property is that it leans.
 * <p>
 * A grid drawn flat at the visualizer's own {@code z = 0} would look correct in every screenshot and
 * would hide the one thing it exists to show. The tests below pin the geometry that makes the tilt
 * visible: a grid line {@code d} metres out on a floor tilted by {@code θ} sits {@code d sin θ}
 * above the inertial origin, not on it.
 * </p>
 */
public class MotiveFloorVisualTest
{
   private static final double HALF_EXTENT = 3.0;
   private static final double SPACING = 0.5;

   /** Nothing about a name; Euclid rejects duplicate frame names under one parent. */
   private static final AtomicInteger FRAME_INDEX = new AtomicInteger();

   private static RigidBodyTransform motiveToInertial(TiltMeasurement tilt)
   {
      ReferenceFrame inertialFrame = ReferenceFrameTools.constructARootFrame("floorTestInertialFrame" + FRAME_INDEX.get());
      GravityAlignedWorldFrame world = new GravityAlignedWorldFrame(tilt, inertialFrame, "_floorTest" + FRAME_INDEX.getAndIncrement());

      RigidBodyTransform transform = new RigidBodyTransform();
      world.getMotiveWorld().getTransformToDesiredFrame(transform, inertialFrame);

      return transform;
   }

   @Test
   public void testTheGridIsASlabPlusOneBoxPerLine()
   {
      List<VisualDefinition> visuals = MotiveFloorVisual.create(motiveToInertial(TiltMeasurement.assumedLevel("test")), HALF_EXTENT, SPACING, false);

      // floor(3.0 / 0.5) = 6 lines each side of centre, so 13 positions, two boxes each: 26 lines,
      // plus the slab underneath them.
      assertEquals(27, visuals.size());
   }

   @Test
   public void testALevelFloorLiesFlatOnTheInertialOrigin()
   {
      List<VisualDefinition> visuals = MotiveFloorVisual.create(motiveToInertial(TiltMeasurement.assumedLevel("test")), HALF_EXTENT, SPACING, false);

      for (VisualDefinition visual : visuals)
         assertEquals(0.0, visual.getOriginPose().getTranslation().getZ(), 1.0e-12, "a level floor must not lift anything off z = 0");
   }

   @Test
   public void testATiltedFloorLeansByTheMeasuredAngle()
   {
      double tiltDegrees = 2.0;
      TiltMeasurement tilt = TiltMeasurement.fromTiltAngles(Math.toRadians(tiltDegrees), 0.0, TiltMeasurement.Method.PRECISION_LEVEL, "test");

      List<VisualDefinition> visuals = MotiveFloorVisual.create(motiveToInertial(tilt), HALF_EXTENT, SPACING, true);

      double largestHeight = 0.0;

      for (VisualDefinition visual : visuals)
         largestHeight = Math.max(largestHeight, Math.abs(visual.getOriginPose().getTranslation().getZ()));

      // The outermost line, 3 m out on a floor tilted 2°, is 3 sin 2° = 104.7 mm off the inertial
      // origin. If the offset were appended AFTER the transform instead of before it, every line
      // would sit at z = 0 and the grid would draw level at a tilted pose -- which is the exact
      // failure this visual exists to prevent, and it is invisible in a screenshot.
      assertEquals(HALF_EXTENT * Math.sin(Math.toRadians(tiltDegrees)), largestHeight, 1.0e-9);
      assertTrue(largestHeight > 0.1, "3 m at 2 degrees is 104.7 mm; got " + largestHeight);
   }

   @Test
   public void testAnAssumedTiltIsDrawnAmberAndAMeasuredOneGrey()
   {
      List<VisualDefinition> assumed = MotiveFloorVisual.create(motiveToInertial(TiltMeasurement.assumedLevel("test")), HALF_EXTENT, SPACING, false);
      List<VisualDefinition> measured = MotiveFloorVisual.create(motiveToInertial(TiltMeasurement.assumedLevel("test")), HALF_EXTENT, SPACING, true);

      // A guess has to look like a guess. An assumed floor draws exactly as crisply as a surveyed
      // one, so colour is the only thing carrying the distinction into the picture.
      assertEquals(MotiveFloorVisual.ASSUMED_SLAB_COLOR, assumed.get(0).getMaterialDefinition().getDiffuseColor());
      assertEquals(MotiveFloorVisual.MEASURED_SLAB_COLOR, measured.get(0).getMaterialDefinition().getDiffuseColor());

      assertEquals(MotiveFloorVisual.ASSUMED_LINE_COLOR, assumed.get(1).getMaterialDefinition().getDiffuseColor());
      assertEquals(MotiveFloorVisual.MEASURED_LINE_COLOR, measured.get(1).getMaterialDefinition().getDiffuseColor());
   }

   @Test
   public void testNonPositiveSpacingLeavesTheBareSlabRatherThanLooping()
   {
      List<VisualDefinition> visuals = MotiveFloorVisual.create(motiveToInertial(TiltMeasurement.assumedLevel("test")), HALF_EXTENT, 0.0, false);

      assertEquals(1, visuals.size(), "spacing 0 must not be an infinite loop or a division by zero");
   }

   @Test
   public void testNonPositiveExtentDrawsNothing()
   {
      assertEquals(List.of(), MotiveFloorVisual.create(motiveToInertial(TiltMeasurement.assumedLevel("test")), 0.0, SPACING, false));
      assertEquals(List.of(), MotiveFloorVisual.create(motiveToInertial(TiltMeasurement.assumedLevel("test")), Double.NaN, SPACING, false));
   }

   @Test
   public void testEachCallReturnsFreshInstancesSoTeardownCanRemoveThem()
   {
      RigidBodyTransform transform = motiveToInertial(TiltMeasurement.assumedLevel("test"));

      List<VisualDefinition> first = MotiveFloorVisual.create(transform, HALF_EXTENT, SPACING, false);
      List<VisualDefinition> second = MotiveFloorVisual.create(transform, HALF_EXTENT, SPACING, false);

      // SCS2's environment manager keys its scene-graph node map on the VisualDefinition instance,
      // so removeStaticVisuals only works on the very objects that were added. This is a reminder
      // in test form: the list handed to addStaticVisuals is the one that must be retained.
      for (int i = 0; i < first.size(); i++)
         assertTrue(first.get(i) != second.get(i), "visual " + i + " was shared between two calls");
   }
}
