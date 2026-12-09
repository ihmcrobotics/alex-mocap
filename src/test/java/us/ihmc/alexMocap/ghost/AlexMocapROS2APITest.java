package us.ihmc.alexMocap.ghost;

import alex_mocap_msgs.MocapMarkerArray;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Timeout;
import us.ihmc.jros2.ROS2Node;
import us.ihmc.jros2.ROS2Publisher;
import us.ihmc.jros2.ROS2Subscription;

import java.util.Random;
import java.util.concurrent.TimeUnit;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Validates the mocap marker stream contract end to end, over real DDS.
 * <p>
 * This exists so that a publisher written on the mocap machine has something to have been checked
 * against before anyone stands a robot up. The interesting assertion is not that the message
 * compiles -- it is that a marker's position survives the round trip <b>bit for bit</b>, because
 * the consumer's refusal thresholds are set in tenths of a millimetre and a float somewhere in the
 * transport would sit an order of magnitude above them while still looking entirely plausible.
 * </p>
 */
public class AlexMocapROS2APITest
{
   private static final long SEED = 20260811L;
   private static final int MARKER_COUNT = 28;
   private static final long TIMEOUT_MILLISECONDS = 10_000L;

   @Test
   @Timeout(value = 60, unit = TimeUnit.SECONDS)
   public void testMarkerFrameSurvivesTheRoundTripExactly()
   {
      Random random = new Random(SEED);

      int[] motiveIds = new int[MARKER_COUNT];
      double[] x = new double[MARKER_COUNT];
      double[] y = new double[MARKER_COUNT];
      double[] z = new double[MARKER_COUNT];
      byte[] provenance = new byte[MARKER_COUNT];

      // Every provenance the taxonomy defines, in the first five slots, so that a narrowing bug or a
      // value that failed to serialise shows up here rather than in a capture. The rest are random.
      byte[] allProvenances = {MocapMarkerArray.PROVENANCE_NOT_SEEN,
                               MocapMarkerArray.PROVENANCE_OBSERVED,
                               MocapMarkerArray.PROVENANCE_POINT_CLOUD_SOLVED,
                               MocapMarkerArray.PROVENANCE_MODEL_SOLVED,
                               MocapMarkerArray.PROVENANCE_UNKNOWN};

      for (int i = 0; i < MARKER_COUNT; i++)
      {
         // The packed form Motive uses for markers belonging to an asset: (modelId << 16) | markerId.
         // Worth exercising rather than 0..27, because it is the form that overflows a short and the
         // form a publisher is most likely to actually send.
         motiveIds[i] = ((i / 4 + 1) << 16) | (i % 4);

         // Metres, and roughly where a marker on a standing robot in a capture volume would be, so
         // that a units mix-up anywhere would show as a wildly wrong magnitude rather than as noise.
         x[i] = 4.0 * random.nextDouble() - 2.0;
         y[i] = 4.0 * random.nextDouble() - 2.0;
         z[i] = 2.0 * random.nextDouble();

         provenance[i] = i < allProvenances.length ? allProvenances[i] : allProvenances[random.nextInt(allProvenances.length)];
      }

      long timestampNanoseconds = 1_754_918_400_123_456_789L;   // large enough to overflow an int
      int frameNumber = 1_234_567;

      // Not the production topic: on a bringup machine a live Motive bridge is publishing
      // mocap_markers on this very domain, and its frames would arrive mixed with ours.
      var topic = AlexMocapROS2API.topic("mocap_markers_api_round_trip_test");

      try (ROS2Node node = AlexMocapROS2API.createMocapROS2Node())
      {
         ROS2Publisher<MocapMarkerArray> publisher = node.createPublisher(topic);
         ROS2Subscription<MocapMarkerArray> subscription = node.createSubscription(topic);

         assertTrue(subscription.waitForPublisher(TIMEOUT_MILLISECONDS),
                    "The subscription never matched the publisher. Both are on this node, so this is a transport or QoS "
                    + "mismatch rather than anything to do with the message.");

         MocapMarkerArray sent = new MocapMarkerArray();
         packFrame(sent, timestampNanoseconds, frameNumber, motiveIds, x, y, z, provenance);

         MocapMarkerArray received = new MocapMarkerArray();

         // Best-effort, so a single publish may genuinely be dropped. Republish until one lands or we
         // run out of patience; that is the same posture the real consumer takes.
         long deadline = System.currentTimeMillis() + TIMEOUT_MILLISECONDS;
         boolean gotOne = false;

         while (System.currentTimeMillis() < deadline && !gotOne)
         {
            publisher.publish(sent);
            gotOne = subscription.readLatest(received) > 0;
         }

         assertTrue(gotOne, "No MocapMarkerArray arrived within " + TIMEOUT_MILLISECONDS + " ms.");

         assertEquals(timestampNanoseconds,
                      received.getTimestampNanoseconds(),
                      "The timestamp did not survive. It is a uint64 carrying nanoseconds since the epoch, so anything "
                      + "that narrows it to an int silently truncates every real timestamp.");
         assertEquals(frameNumber, received.getFrameNumber());

         assertEquals(MARKER_COUNT, received.getMotiveId().size());
         assertEquals(MARKER_COUNT, received.getPosition().size());
         assertEquals(MARKER_COUNT, received.getProvenance().size());

         for (int i = 0; i < MARKER_COUNT; i++)
         {
            assertEquals(motiveIds[i], received.getMotiveId().get(i), "motive_id[" + i + "]");

            // Exact equality, deliberately. The consumer's conditioning thresholds live in tenths of a
            // millimetre; a transport that quietly went through a float would land near 1e-7 m and pass
            // any tolerance loose enough to be written without thinking about it.
            assertEquals(x[i], received.getPosition().get(i).getX(), 0.0, "position[" + i + "].x");
            assertEquals(y[i], received.getPosition().get(i).getY(), 0.0, "position[" + i + "].y");
            assertEquals(z[i], received.getPosition().get(i).getZ(), 0.0, "position[" + i + "].z");

            assertEquals(provenance[i], received.getProvenance().get(i), "provenance[" + i + "]");
         }
      }
   }

   /**
    * Pins the reuse contract the publisher document tells the other side to rely on: the same message
    * instance, cleared and refilled, must produce an independent frame each time.
    * <p>
    * Without the {@code clear()} calls the sequences accumulate, and the failure is a frame that grows
    * by 28 markers per tick until it hits the 256 cap -- several seconds in, and nowhere near the code
    * that caused it.
    * </p>
    */
   @Test
   public void testReusingOneMessageInstanceDoesNotAccumulateMarkers()
   {
      MocapMarkerArray message = new MocapMarkerArray();

      int[] motiveIds = {1, 2, 3};
      double[] x = {0.1, 0.2, 0.3};
      double[] y = {0.4, 0.5, 0.6};
      double[] z = {0.7, 0.8, 0.9};
      byte[] provenance = {MocapMarkerArray.PROVENANCE_OBSERVED,
                           MocapMarkerArray.PROVENANCE_MODEL_SOLVED,
                           MocapMarkerArray.PROVENANCE_POINT_CLOUD_SOLVED};

      for (int frame = 0; frame < 5; frame++)
      {
         packFrame(message, frame, frame, motiveIds, x, y, z, provenance);

         assertEquals(3, message.getMotiveId().size(), "frame " + frame + ": motive_id grew");
         assertEquals(3, message.getPosition().size(), "frame " + frame + ": position grew");
         assertEquals(3, message.getProvenance().size(), "frame " + frame + ": provenance grew");
      }

      // And the last frame's contents are the last frame's, not the first frame's.
      assertEquals(0.3, message.getPosition().get(2).getX(), 0.0);
      assertEquals(MocapMarkerArray.PROVENANCE_MODEL_SOLVED, message.getProvenance().get(1));
   }

   /**
    * Packs a frame exactly the way {@code MOCAP_STREAMING.md} tells a publisher to. If this method and
    * that document ever disagree, the document is the one that matters -- it is what the other side
    * reads.
    */
   private static void packFrame(MocapMarkerArray message,
                                 long timestampNanoseconds,
                                 int frameNumber,
                                 int[] motiveIds,
                                 double[] x,
                                 double[] y,
                                 double[] z,
                                 byte[] provenance)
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
         point.setX(x[i]);
         point.setY(y[i]);
         point.setZ(z[i]);

         message.getProvenance().add(provenance[i]);
      }
   }
}
