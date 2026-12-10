package us.ihmc.alexMocap.ghost;

import alex_mocap_msgs.MocapMarkerArray;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Timeout;
import us.ihmc.alexMocap.core.MarkerId;
import us.ihmc.alexMocap.core.MocapFrame;
import us.ihmc.alexMocap.mocap.MarkerLabeling;
import us.ihmc.jros2.ROS2Node;
import us.ihmc.jros2.ROS2Publisher;

import java.util.List;
import java.util.concurrent.TimeUnit;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * End to end over real DDS: a published {@link MocapMarkerArray} becomes a {@link MocapFrame}.
 * <p>
 * The provenance assertions are the point. A model-solved marker reaching the pipeline as a visible
 * observation is the one failure in this path that produces no error, no warning and a
 * <i>better</i>-looking residual than the correct answer, so it is worth a test that fails loudly.
 * </p>
 */
public class MocapMarkerArraySubscriberTest
{
   private static final String[] NAMES = {"PELVIS_LINK_M0", "PELVIS_LINK_M1", "PELVIS_LINK_M2", "PELVIS_LINK_M3"};
   private static final int[] MOTIVE_IDS = {65536, 65537, 65538, 65539};
   private static final int UNLABELLED_MOTIVE_ID = 999999;

   private static final long TIMEOUT_MILLISECONDS = 10_000L;

   /**
    * A topic nobody else is using.
    * <p>
    * These tests run on the real DDS domain from {@code ~/.ihmc/jros2.properties}, which on a
    * bringup machine is the same domain a live Motive bridge publishes {@code mocap_markers} on. A
    * test that subscribes to the production topic then receives real markers mixed with its own and
    * fails on assertions about what arrived -- which reads as a code regression and is not one.
    * </p>
    */
   private static final java.util.concurrent.atomic.AtomicInteger TOPIC_INDEX = new java.util.concurrent.atomic.AtomicInteger();

   private static String uniqueTopic()
   {
      return "mocap_markers_subscriber_test_" + TOPIC_INDEX.getAndIncrement();
   }

   @Test
   @Timeout(value = 60, unit = TimeUnit.SECONDS)
   public void testObservedMarkersArriveVisibleAndExact()
   {
      String topic = uniqueTopic();
      try (ROS2Node node = new ROS2Node("mocap_subscriber_test_observed");
           MocapMarkerArraySubscriber subscriber = new MocapMarkerArraySubscriber(labeling(), false, false, node, false, topic))
      {
         ROS2Publisher<MocapMarkerArray> publisher = node.createPublisher(AlexMocapROS2API.topic(topic));

         MocapMarkerArray message = new MocapMarkerArray();
         double[][] positions = {{1.5, -0.25, 0.875}, {1.6, -0.25, 0.875}, {1.6, -0.15, 0.875}, {1.5, -0.15, 0.9}};
         byte[] provenance = {MocapMarkerArray.PROVENANCE_OBSERVED,
                              MocapMarkerArray.PROVENANCE_OBSERVED,
                              MocapMarkerArray.PROVENANCE_OBSERVED,
                              MocapMarkerArray.PROVENANCE_OBSERVED};

         pack(message, 1L, 1, MOTIVE_IDS, positions, provenance);

         MocapFrame frame = publishUntilRead(publisher, message, subscriber);

         assertEquals(4, frame.getVisibleCount());

         for (int i = 0; i < NAMES.length; i++)
         {
            assertTrue(frame.get(i).isVisible(), NAMES[i] + " should be visible");

            // Exact: the consumer's conditioning thresholds are tenths of a millimetre.
            assertEquals(positions[i][0], frame.get(i).getPosition().getX(), 0.0);
            assertEquals(positions[i][1], frame.get(i).getPosition().getY(), 0.0);
            assertEquals(positions[i][2], frame.get(i).getPosition().getZ(), 0.0);
         }

         // Counters are cumulative, they are written from the DDS thread, and messages stay in flight
         // after the read that satisfied us -- so any assertion relating two of them races. Assert the
         // race-free thing instead: OBSERVED is the only provenance seen, and nothing was rejected.
         assertTrue(subscriber.getProvenanceCount(MocapMarkerArray.PROVENANCE_OBSERVED) > 0L);
         assertEquals(0L, subscriber.getProvenanceCount(MocapMarkerArray.PROVENANCE_POINT_CLOUD_SOLVED));
         assertEquals(0L, subscriber.getProvenanceCount(MocapMarkerArray.PROVENANCE_MODEL_SOLVED));
         assertEquals(0L, subscriber.getProvenanceCount(MocapMarkerArray.PROVENANCE_UNKNOWN));
         assertEquals(0L, subscriber.getRejectedByProvenanceCount());
      }
   }

   @Test
   @Timeout(value = 60, unit = TimeUnit.SECONDS)
   public void testModelSolvedMarkersAreRefusedByDefaultAndCounted()
   {
      String topic = uniqueTopic();
      try (ROS2Node node = new ROS2Node("mocap_subscriber_test_refuse");
           MocapMarkerArraySubscriber subscriber = new MocapMarkerArraySubscriber(labeling(), false, false, node, false, topic))
      {
         ROS2Publisher<MocapMarkerArray> publisher = node.createPublisher(AlexMocapROS2API.topic(topic));

         MocapMarkerArray message = new MocapMarkerArray();
         double[][] positions = {{1.5, -0.25, 0.875}, {1.6, -0.25, 0.875}, {1.6, -0.15, 0.875}, {1.5, -0.15, 0.9}};

         // Marker 3 is the one Motive invented. Note its position is entirely plausible -- that is
         // precisely why nothing downstream can catch it, and why it has to be refused here.
         byte[] provenance = {MocapMarkerArray.PROVENANCE_OBSERVED,
                              MocapMarkerArray.PROVENANCE_OBSERVED,
                              MocapMarkerArray.PROVENANCE_OBSERVED,
                              MocapMarkerArray.PROVENANCE_MODEL_SOLVED};

         pack(message, 2L, 1, MOTIVE_IDS, positions, provenance);

         MocapFrame frame = publishUntilRead(publisher, message, subscriber);

         assertEquals(3, frame.getVisibleCount(), "The model-solved marker must not become a visible observation.");
         assertTrue(frame.get(0).isVisible());
         assertFalse(frame.get(3).isVisible(), "Marker 3 was invented by Motive's asset solver; registering against it biases the pose invisibly.");

         assertTrue(subscriber.getProvenanceCount(MocapMarkerArray.PROVENANCE_MODEL_SOLVED) > 0L);
         assertTrue(subscriber.getRejectedByProvenanceCount() > 0L, "The cost of the filter has to be a number, not a silent drop.");
         assertFalse(subscriber.isAccepted(MocapMarkerArray.PROVENANCE_MODEL_SOLVED));
      }
   }

   @Test
   @Timeout(value = 60, unit = TimeUnit.SECONDS)
   public void testModelSolvedMarkersAreAcceptedWhenDeliberatelyEnabled()
   {
      // The filter is configurable so its cost can be measured against a real capture rather than
      // argued about. This pins that the switch actually does something.
      String topic = uniqueTopic();
      try (ROS2Node node = new ROS2Node("mocap_subscriber_test_accept");
           MocapMarkerArraySubscriber subscriber = new MocapMarkerArraySubscriber(labeling(), true, true, node, false, topic))
      {
         ROS2Publisher<MocapMarkerArray> publisher = node.createPublisher(AlexMocapROS2API.topic(topic));

         MocapMarkerArray message = new MocapMarkerArray();
         double[][] positions = {{1.5, -0.25, 0.875}, {1.6, -0.25, 0.875}, {1.6, -0.15, 0.875}, {1.5, -0.15, 0.9}};
         byte[] provenance = {MocapMarkerArray.PROVENANCE_OBSERVED,
                              MocapMarkerArray.PROVENANCE_POINT_CLOUD_SOLVED,
                              MocapMarkerArray.PROVENANCE_MODEL_SOLVED,
                              MocapMarkerArray.PROVENANCE_MODEL_SOLVED};

         pack(message, 3L, 1, MOTIVE_IDS, positions, provenance);

         MocapFrame frame = publishUntilRead(publisher, message, subscriber);

         assertEquals(4, frame.getVisibleCount());
         assertEquals(0L, subscriber.getRejectedByProvenanceCount());
      }
   }

   @Test
   @Timeout(value = 60, unit = TimeUnit.SECONDS)
   public void testNotSeenAndUnknownAreNeverAcceptedEvenWithEverythingElseEnabled()
   {
      String topic = uniqueTopic();
      try (ROS2Node node = new ROS2Node("mocap_subscriber_test_unknown");
           MocapMarkerArraySubscriber subscriber = new MocapMarkerArraySubscriber(labeling(), true, true, node, false, topic))
      {
         ROS2Publisher<MocapMarkerArray> publisher = node.createPublisher(AlexMocapROS2API.topic(topic));

         MocapMarkerArray message = new MocapMarkerArray();
         double[][] positions = {{1.5, -0.25, 0.875}, {1.6, -0.25, 0.875}, {1.6, -0.15, 0.875}, {1.5, -0.15, 0.9}};
         byte[] provenance = {MocapMarkerArray.PROVENANCE_OBSERVED,
                              MocapMarkerArray.PROVENANCE_UNKNOWN,
                              MocapMarkerArray.PROVENANCE_NOT_SEEN,
                              MocapMarkerArray.PROVENANCE_OBSERVED};

         pack(message, 4L, 1, MOTIVE_IDS, positions, provenance);

         MocapFrame frame = publishUntilRead(publisher, message, subscriber);

         assertEquals(2, frame.getVisibleCount());
         assertFalse(frame.get(1).isVisible(), "UNKNOWN means nobody checked; treating it as observed is the guess the format exists to avoid.");
         assertFalse(frame.get(2).isVisible());
      }
   }

   @Test
   @Timeout(value = 60, unit = TimeUnit.SECONDS)
   public void testMalformedMessagesAreDroppedAndUnlabelledIdsAreCounted()
   {
      String topic = uniqueTopic();
      try (ROS2Node node = new ROS2Node("mocap_subscriber_test_malformed");
           MocapMarkerArraySubscriber subscriber = new MocapMarkerArraySubscriber(labeling(), false, false, node, false, topic))
      {
         ROS2Publisher<MocapMarkerArray> publisher = node.createPublisher(AlexMocapROS2API.topic(topic));

         // Three ids, three positions, but only two provenance entries.
         MocapMarkerArray malformed = new MocapMarkerArray();
         malformed.setTimestampNanoseconds(5L);
         malformed.setFrameNumber(1);

         for (int i = 0; i < 3; i++)
         {
            malformed.getMotiveId().add(MOTIVE_IDS[i]);
            geometry_msgs.Point point = malformed.getPosition().add();
            point.setX(i);
            point.setY(0.0);
            point.setZ(0.0);
         }

         malformed.getProvenance().add(MocapMarkerArray.PROVENANCE_OBSERVED);
         malformed.getProvenance().add(MocapMarkerArray.PROVENANCE_OBSERVED);

         long deadline = System.currentTimeMillis() + 2_000L;

         while (System.currentTimeMillis() < deadline)
            publisher.publish(malformed);

         assertTrue(subscriber.getMalformedMessageCount() > 0, "A message whose parallel sequences disagree must be dropped and counted.");
         assertFalse(subscriber.getSource().read(new MocapFrame(labeling().getMarkers())), "A malformed message must never reach the pipeline.");

         // Now a well-formed frame that also carries a marker Motive labelled but we do not track.
         // Unlabelled markers are normal -- Motive streams point-cloud markers alongside the asset's.
         MocapMarkerArray good = new MocapMarkerArray();
         int[] idsWithStranger = {MOTIVE_IDS[0], MOTIVE_IDS[1], MOTIVE_IDS[2], UNLABELLED_MOTIVE_ID};
         double[][] positions = {{0.0, 0.0, 1.0}, {0.1, 0.0, 1.0}, {0.1, 0.1, 1.0}, {9.0, 9.0, 9.0}};
         byte[] provenance = {MocapMarkerArray.PROVENANCE_OBSERVED,
                              MocapMarkerArray.PROVENANCE_OBSERVED,
                              MocapMarkerArray.PROVENANCE_OBSERVED,
                              MocapMarkerArray.PROVENANCE_OBSERVED};

         pack(good, 6L, 2, idsWithStranger, positions, provenance);

         MocapFrame frame = publishUntilRead(publisher, good, subscriber);

         assertEquals(3, frame.getVisibleCount(), "The unlabelled marker must not occupy a slot in the marker set.");
         assertTrue(subscriber.getSource().getUnlabelledMarkerCount() > 0);
      }
   }

   private static MarkerLabeling labeling()
   {
      List<MarkerId> markerSet = MarkerId.createDenseSet(NAMES);
      MarkerLabeling.Builder builder = MarkerLabeling.against(markerSet);

      for (int i = 0; i < NAMES.length; i++)
         builder.add(MOTIVE_IDS[i], NAMES[i]);

      return builder.build();
   }

   private static void pack(MocapMarkerArray message, long timestampNanoseconds, int frameNumber, int[] motiveIds, double[][] positions, byte[] provenance)
   {
      message.setTimestampNanoseconds(timestampNanoseconds);
      message.setFrameNumber(frameNumber);

      message.getMotiveId().clear();
      message.getPosition().clear();
      message.getProvenance().clear();

      for (int i = 0; i < motiveIds.length; i++)
      {
         message.getMotiveId().add(motiveIds[i]);

         geometry_msgs.Point point = message.getPosition().add();
         point.setX(positions[i][0]);
         point.setY(positions[i][1]);
         point.setZ(positions[i][2]);

         message.getProvenance().add(provenance[i]);
      }
   }

   /** Best-effort QoS, so republish until one lands. Mirrors what the real consumer tolerates. */
   private static MocapFrame publishUntilRead(ROS2Publisher<MocapMarkerArray> publisher, MocapMarkerArray message, MocapMarkerArraySubscriber subscriber)
   {
      MocapFrame frame = new MocapFrame(subscriber.getSource().getMarkers());
      long deadline = System.currentTimeMillis() + TIMEOUT_MILLISECONDS;

      while (System.currentTimeMillis() < deadline)
      {
         publisher.publish(message);

         if (subscriber.getSource().read(frame))
            return frame;
      }

      throw new AssertionError("No frame reached the pipeline within " + TIMEOUT_MILLISECONDS + " ms. " + subscriber.summary());
   }
}
