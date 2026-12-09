package us.ihmc.alexMocap.ghost;

import org.junit.jupiter.api.Test;
import us.ihmc.alexMocap.ghost.MocapGhostPipeline.PinMode;
import us.ihmc.yoVariables.registry.YoRegistry;
import us.ihmc.yoVariables.variable.YoBoolean;
import us.ihmc.yoVariables.variable.YoDouble;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The pin state machine: the mode matrix, and the debounce that keeps the ghost from flickering
 * between two worlds at the exact moment someone is watching it.
 */
public class GhostPinModeTest
{
   private static final int DWELL = GroundContactDetector.DEFAULT_DWELL_TICKS;

   // ------------------------------------------------------------------------------------------
   // The mode matrix
   // ------------------------------------------------------------------------------------------

   @Test
   public void testExplicitModesIgnoreTheContactDetector()
   {
      for (boolean onGround : new boolean[] {false, true})
      {
         assertTrue(MocapGhostPipeline.decidePinned(PinMode.PINNED, onGround, true), "PINNED must pin regardless of contact");
         assertFalse(MocapGhostPipeline.decidePinned(PinMode.FREE, onGround, true), "FREE must free regardless of contact");
      }
   }

   @Test
   public void testAutoPinsWhileFloatingAndFreesOnTheGround()
   {
      assertTrue(MocapGhostPipeline.decidePinned(PinMode.AUTO, false, true), "floating -> pinned");
      assertFalse(MocapGhostPipeline.decidePinned(PinMode.AUTO, true, true), "on the ground -> free");
   }

   @Test
   public void testPinningDegradesToFreeWhenThereIsNothingToPinTo()
   {
      // Pinning to the origin would draw the ghost at the centre of the room and read as a
      // catastrophic mocap failure, when the actual fault is one unresolved YoVariable.
      assertFalse(MocapGhostPipeline.decidePinned(PinMode.PINNED, false, false));
      assertFalse(MocapGhostPipeline.decidePinned(PinMode.AUTO, false, false));
   }

   // ------------------------------------------------------------------------------------------
   // The debounce
   // ------------------------------------------------------------------------------------------

   @Test
   public void testAnUnresolvedDetectorReportsFloatingWhichPinsTheGhost()
   {
      GroundContactDetector detector = new GroundContactDetector(List.of(), List.of(), GroundContactDetector.DEFAULT_LOAD_THRESHOLD, DWELL);

      assertFalse(detector.isResolved());

      for (int i = 0; i < 10 * DWELL; i++)
         detector.update();

      assertFalse(detector.isOnGround(), "With no signals the safe answer is 'floating', which pins the ghost.");
      assertTrue(MocapGhostPipeline.decidePinned(PinMode.AUTO, detector.isOnGround(), true));
   }

   @Test
   public void testContactMustDwellBeforeItCounts()
   {
      YoRegistry registry = new YoRegistry("test");
      YoBoolean footHitGround = new YoBoolean("lHasFootHitGroundFiltered", registry);
      GroundContactDetector detector = new GroundContactDetector(List.of(footHitGround), List.of(), 0.15, DWELL);

      footHitGround.set(true);

      for (int i = 0; i < DWELL - 1; i++)
      {
         detector.update();
         assertFalse(detector.isOnGround(), "released after only " + (i + 1) + " of " + DWELL + " ticks");
      }

      detector.update();
      assertTrue(detector.isOnGround(), "should have released on tick " + DWELL);
   }

   @Test
   public void testLiftOffMustAlsoDwell()
   {
      // Symmetric on purpose. An asymmetric dwell would let a foot flicker off the ground and re-pin
      // the ghost mid-step, which looks exactly like a mocap dropout.
      YoRegistry registry = new YoRegistry("test");
      YoBoolean footHitGround = new YoBoolean("lHasFootHitGroundFiltered", registry);
      GroundContactDetector detector = new GroundContactDetector(List.of(footHitGround), List.of(), 0.15, DWELL);

      footHitGround.set(true);

      for (int i = 0; i < DWELL; i++)
         detector.update();

      assertTrue(detector.isOnGround());

      footHitGround.set(false);

      for (int i = 0; i < DWELL - 1; i++)
      {
         detector.update();
         assertTrue(detector.isOnGround(), "re-pinned after only " + (i + 1) + " of " + DWELL + " ticks off the ground");
      }

      detector.update();
      assertFalse(detector.isOnGround());
   }

   @Test
   public void testASingleTickBlipDoesNotChangeState()
   {
      // The mutation that matters: drop the dwell and this test must fail.
      YoRegistry registry = new YoRegistry("test");
      YoBoolean footHitGround = new YoBoolean("lHasFootHitGroundFiltered", registry);
      GroundContactDetector detector = new GroundContactDetector(List.of(footHitGround), List.of(), 0.15, DWELL);

      for (int blip = 0; blip < 50; blip++)
      {
         footHitGround.set(true);
         detector.update();
         footHitGround.set(false);
         detector.update();

         assertFalse(detector.isOnGround(), "a one-tick contact spike released the ghost on blip " + blip);
      }

      // ...and the raw signal did chatter, so the test is exercising the filter rather than a
      // detector that never saw anything.
      footHitGround.set(true);
      detector.update();
      assertTrue(detector.isRawOnGround());
      assertFalse(detector.isOnGround());
   }

   @Test
   public void testLoadFractionCrossesTheThreshold()
   {
      YoRegistry registry = new YoRegistry("test");
      YoDouble leftLoad = new YoDouble("lFootLoadPercentage", registry);
      YoDouble rightLoad = new YoDouble("rFootLoadPercentage", registry);
      GroundContactDetector detector = new GroundContactDetector(List.of(), List.of(leftLoad, rightLoad), 0.15, DWELL);

      assertTrue(detector.isResolved());
      assertEquals(2, detector.getSignalCount());

      // Hanging in a gantry: a few percent of body weight brushing a foot is not standing.
      leftLoad.set(0.05);
      rightLoad.set(0.02);

      for (int i = 0; i < 3 * DWELL; i++)
         detector.update();

      assertFalse(detector.isOnGround());

      // Taking its own weight on one foot.
      leftLoad.set(0.95);

      for (int i = 0; i < DWELL; i++)
         detector.update();

      assertTrue(detector.isOnGround());
   }

   @Test
   public void testEitherFootCountsAsGround()
   {
      YoRegistry registry = new YoRegistry("test");
      YoBoolean left = new YoBoolean("lHasFootHitGroundFiltered", registry);
      YoBoolean right = new YoBoolean("rHasFootHitGroundFiltered", registry);
      GroundContactDetector detector = new GroundContactDetector(List.of(left, right), List.of(), 0.15, DWELL);

      // Single support is still standing. Requiring both would re-pin the ghost every swing phase.
      right.set(true);

      for (int i = 0; i < DWELL; i++)
         detector.update();

      assertTrue(detector.isOnGround());
   }

   @Test
   public void testDiscoveryFindsTheDefaultSuffixesAndIgnoresOtherVariables()
   {
      YoRegistry root = new YoRegistry("root");
      YoRegistry controller = new YoRegistry("controller");
      root.addChild(controller);

      new YoBoolean("leftHasFootHitGroundFiltered", controller);
      new YoBoolean("rightHasFootHitGroundFiltered", controller);
      new YoDouble("leftFootLoadPercentage", controller);

      // Decoys: the raw unfiltered boolean and an unrelated variable that happens to be nearby.
      new YoBoolean("leftFootHitGround", controller);
      new YoBoolean("walkCSG", controller);
      new YoDouble("leftAlphaFootLoadFiltering", controller);

      GroundContactDetector detector = GroundContactDetector.discover(root,
                                                                      GroundContactDetector.DEFAULT_CONTACT_BOOLEAN_SUFFIX,
                                                                      GroundContactDetector.DEFAULT_LOAD_SUFFIX,
                                                                      GroundContactDetector.DEFAULT_LOAD_THRESHOLD,
                                                                      DWELL);

      assertTrue(detector.isResolved());
      assertEquals(3, detector.getSignalCount(), "should find two filtered booleans and one load fraction, and nothing else");
   }

   @Test
   public void testDiscoveryOnAnEmptyRegistryIsUnresolvedRatherThanThrowing()
   {
      GroundContactDetector detector = GroundContactDetector.discover(new YoRegistry("empty"),
                                                                      GroundContactDetector.DEFAULT_CONTACT_BOOLEAN_SUFFIX,
                                                                      GroundContactDetector.DEFAULT_LOAD_SUFFIX,
                                                                      GroundContactDetector.DEFAULT_LOAD_THRESHOLD,
                                                                      DWELL);

      assertFalse(detector.isResolved());
      assertEquals(0, detector.getSignalCount());
   }
}
