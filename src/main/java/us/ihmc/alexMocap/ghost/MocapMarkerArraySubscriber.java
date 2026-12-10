package us.ihmc.alexMocap.ghost;

import alex_mocap_msgs.MocapMarkerArray;
import us.ihmc.alexMocap.mocap.MarkerLabeling;
import us.ihmc.alexMocap.mocap.NatNetMocapSource;
import us.ihmc.jros2.ROS2Node;
import us.ihmc.jros2.ROS2Subscription;
import us.ihmc.log.LogTools;

import java.util.concurrent.atomic.AtomicLong;
import java.util.concurrent.atomic.AtomicLongArray;

/**
 * Drives {@link NatNetMocapSource} from the {@code mocap_markers} ROS 2 topic.
 * <p>
 * This is the adapter alex-mocap deliberately left unwritten: {@code NatNetMocapSource} does not
 * speak any wire protocol and does not open a socket, it is driven by whoever has the client. Here
 * the client is a ROS 2 subscription, and the publisher lives on the mocap machine.
 * </p>
 *
 * <h2>Provenance is filtered here, and only here</h2>
 * <p>
 * The message carries how each position was arrived at -- observed, point-cloud-solved,
 * model-solved, unknown -- and this class decides which of those become visible markers. Everything
 * else is written as NaN, which {@code onFrameReceived} already treats as a dropout, so a rejected
 * marker travels down the same tested path as one Motive never saw.
 * </p>
 * <p>
 * The default accepts {@code OBSERVED} only. A model-solved marker is not a measurement: Motive
 * inferred it from the asset pose it estimated from the <i>other</i> markers, using Motive's stored
 * layout, which is the thing this project's calibration exists to replace. Registering against it
 * biases the pose by about {@code delta / (N r)} in rotation while making the residual smaller and
 * the conditioning better -- the failure signature this project keeps running into. The filter is
 * configurable rather than hard-coded so that the cost of accepting them can be measured against a
 * real capture instead of argued about.
 * </p>
 *
 * <h2>Threading</h2>
 * <p>
 * {@link #onMessage} runs on the DDS listener thread and touches only this object's scratch arrays,
 * its counters, and {@code NatNetMocapSource}, which synchronises internally. Nothing else in the
 * ghost is reachable from here. The consumer runs on a different thread entirely and pulls with
 * {@code read}.
 * </p>
 * <p>
 * Allocation-free after construction, because it runs at Motive's frame rate for the length of a
 * session.
 * </p>
 */
public class MocapMarkerArraySubscriber implements AutoCloseable
{
   /** Must match the sequence bound in {@code MocapMarkerArray.msg}. */
   public static final int MAXIMUM_MARKERS = 256;

   private static final int PROVENANCE_COUNT = 5;
   private static final int MAXIMUM_LOGGED_MALFORMED = 3;

   private final ROS2Node node;
   private final ROS2Subscription<MocapMarkerArray> subscription;
   private final NatNetMocapSource source;
   private final boolean ownsNode;

   /** Indexed by the provenance byte. A marker whose provenance is not accepted is written as NaN. */
   private final boolean[] accepted = new boolean[PROVENANCE_COUNT];

   private final MocapMarkerArray message = new MocapMarkerArray();
   private final int[] motiveIds = new int[MAXIMUM_MARKERS];
   private final double[] positionsXYZ = new double[3 * MAXIMUM_MARKERS];

   private final AtomicLong lastReceiptNanoTime = new AtomicLong(Long.MIN_VALUE);
   private final AtomicLong messagesReceived = new AtomicLong();
   private final AtomicLong malformedMessageCount = new AtomicLong();
   private final AtomicLong messageGapCount = new AtomicLong();
   private final AtomicLong rejectedByProvenanceCount = new AtomicLong();
   private final AtomicLong lastFrameNumber = new AtomicLong(-1L);

   /** Per-provenance marker tallies, so "how are the clusters actually being tracked" is answerable. */
   private final AtomicLongArray provenanceCounts = new AtomicLongArray(PROVENANCE_COUNT);

   /**
    * @param labeling         Motive id to marker name, normally read with
    *                         {@code MarkerLabelingIO.read}.
    * @param acceptSolved     whether {@code POINT_CLOUD_SOLVED} positions are registered against.
    *                         These are real triangulations with an uncertain <i>label</i>, unlike
    *                         model-solved ones, which are not measurements at all.
    * @param acceptModeSolved whether {@code MODEL_SOLVED} positions are registered against. Leave
    *                         this false unless you are deliberately measuring what it costs.
    */
   public MocapMarkerArraySubscriber(MarkerLabeling labeling, boolean acceptSolved, boolean acceptModeSolved)
   {
      this(labeling, acceptSolved, acceptModeSolved, AlexMocapROS2API.DEFAULT_TOPIC_NAME, AlexMocapROS2API.DOMAIN_ID_FROM_JROS2_PROPERTIES);
   }

   /**
    * @param topicName the topic to subscribe to. Configurable because it is the one end of this
    *                  contract that can be moved without the publishing machine changing anything.
    * @param domainId  the ROS 2 domain, or {@link AlexMocapROS2API#DOMAIN_ID_FROM_JROS2_PROPERTIES}.
    */
   public MocapMarkerArraySubscriber(MarkerLabeling labeling, boolean acceptSolved, boolean acceptModeSolved, String topicName, int domainId)
   {
      this(labeling, acceptSolved, acceptModeSolved, AlexMocapROS2API.createMocapROS2Node(domainId), true, topicName);
   }

   public MocapMarkerArraySubscriber(MarkerLabeling labeling, boolean acceptSolved, boolean acceptModeSolved, ROS2Node node, boolean ownsNode)
   {
      this(labeling, acceptSolved, acceptModeSolved, node, ownsNode, AlexMocapROS2API.DEFAULT_TOPIC_NAME);
   }

   public MocapMarkerArraySubscriber(MarkerLabeling labeling,
                                     boolean acceptSolved,
                                     boolean acceptModeSolved,
                                     ROS2Node node,
                                     boolean ownsNode,
                                     String topicName)
   {
      this.node = node;
      this.ownsNode = ownsNode;
      this.source = new NatNetMocapSource(labeling);

      accepted[MocapMarkerArray.PROVENANCE_OBSERVED] = true;
      accepted[MocapMarkerArray.PROVENANCE_POINT_CLOUD_SOLVED] = acceptSolved;
      accepted[MocapMarkerArray.PROVENANCE_MODEL_SOLVED] = acceptModeSolved;

      // NOT_SEEN and UNKNOWN are never accepted. UNKNOWN in particular is a stream nobody labelled,
      // and treating it as observed would be exactly the guess the message format exists to avoid.

      subscription = node.createSubscription(AlexMocapROS2API.topic(topicName), this::onMessage);

      LogTools.info("Mocap marker subscriber up on '" + subscription.getTopicName() + "', accepting: OBSERVED" + (acceptSolved ? ", POINT_CLOUD_SOLVED" : "")
                    + (acceptModeSolved ? ", MODEL_SOLVED" : "") + ".");
   }

   private void onMessage(us.ihmc.jros2.ROS2MessageReader<MocapMarkerArray> reader)
   {
      if (reader.readLatest(message) <= 0)
         return;

      int markerCount = message.getMotiveId().size();

      if (markerCount != message.getPosition().size() || markerCount != message.getProvenance().size() || markerCount > MAXIMUM_MARKERS)
      {
         long malformed = malformedMessageCount.incrementAndGet();

         if (malformed <= MAXIMUM_LOGGED_MALFORMED)
         {
            LogTools.warn("Dropping a malformed MocapMarkerArray: motive_id=" + markerCount + ", position=" + message.getPosition().size() + ", provenance="
                          + message.getProvenance().size() + ", cap=" + MAXIMUM_MARKERS
                          + ". The three sequences are parallel and must agree; see MOCAP_STREAMING.md.");
         }

         return;
      }

      long frameNumber = Integer.toUnsignedLong(message.getFrameNumber());
      long previousFrameNumber = lastFrameNumber.getAndSet(frameNumber);

      // A gap is the network losing a frame; a repeated or frozen counter is Motive. Best-effort QoS
      // means gaps are expected rather than alarming -- the number is here to attribute them, not to
      // raise an alarm.
      if (previousFrameNumber >= 0 && frameNumber > previousFrameNumber + 1)
         messageGapCount.incrementAndGet();

      int rejected = 0;

      for (int i = 0; i < markerCount; i++)
      {
         motiveIds[i] = message.getMotiveId().get(i);

         byte provenance = message.getProvenance().get(i);
         int p = 3 * i;

         if (provenance >= 0 && provenance < PROVENANCE_COUNT)
            provenanceCounts.incrementAndGet(provenance);

         if (provenance >= 0 && provenance < PROVENANCE_COUNT && accepted[provenance])
         {
            geometry_msgs.Point point = message.getPosition().get(i);

            positionsXYZ[p] = point.getX();
            positionsXYZ[p + 1] = point.getY();
            positionsXYZ[p + 2] = point.getZ();
         }
         else
         {
            // NaN rather than skipping the marker: onFrameReceived already treats a non-finite
            // position as a dropout, so a refused marker takes the same path as one Motive never saw
            // instead of needing a second notion of absence.
            positionsXYZ[p] = Double.NaN;
            positionsXYZ[p + 1] = Double.NaN;
            positionsXYZ[p + 2] = Double.NaN;
            rejected++;
         }
      }

      if (rejected > 0)
         rejectedByProvenanceCount.addAndGet(rejected);

      source.onFrameReceived(message.getTimestampNanoseconds(), motiveIds, positionsXYZ, markerCount);

      messagesReceived.incrementAndGet();
      lastReceiptNanoTime.set(System.nanoTime());
   }

   /**
    * The stream, for the consumer to pull from.
    * <p>
    * Loop as {@code while (!source.isFinished()) if (source.read(frame)) ...}: {@code read} returning
    * false means "nothing new right now", not "the stream ended".
    * </p>
    */
   public NatNetMocapSource getSource()
   {
      return source;
   }

   /** {@code System.nanoTime()} at the last accepted message, or {@link Long#MIN_VALUE} if none. */
   public long getLastReceiptNanoTime()
   {
      return lastReceiptNanoTime.get();
   }

   /** Seconds since the last accepted message, or {@link Double#POSITIVE_INFINITY} if none has arrived. */
   public double getSecondsSinceLastMessage()
   {
      long last = lastReceiptNanoTime.get();

      if (last == Long.MIN_VALUE)
         return Double.POSITIVE_INFINITY;

      return 1.0e-9 * (System.nanoTime() - last);
   }

   public boolean hasEverReceivedAMessage()
   {
      return lastReceiptNanoTime.get() != Long.MIN_VALUE;
   }

   public long getMessagesReceived()
   {
      return messagesReceived.get();
   }

   public long getMalformedMessageCount()
   {
      return malformedMessageCount.get();
   }

   public long getMessageGapCount()
   {
      return messageGapCount.get();
   }

   /** Markers dropped because their provenance was not accepted. The cost of the filter, as a number. */
   public long getRejectedByProvenanceCount()
   {
      return rejectedByProvenanceCount.get();
   }

   /** Cumulative marker count for one provenance value, e.g. {@code MocapMarkerArray.PROVENANCE_MODEL_SOLVED}. */
   public long getProvenanceCount(byte provenance)
   {
      if (provenance < 0 || provenance >= PROVENANCE_COUNT)
         return 0L;

      return provenanceCounts.get(provenance);
   }

   public boolean isAccepted(byte provenance)
   {
      return provenance >= 0 && provenance < PROVENANCE_COUNT && accepted[provenance];
   }

   /** One line naming the marker mix, for a startup banner or a periodic health line. */
   public String summary()
   {
      return "MocapMarkerArraySubscriber[messages=" + messagesReceived.get() + ", observed=" + provenanceCounts.get(MocapMarkerArray.PROVENANCE_OBSERVED)
             + ", pointCloudSolved=" + provenanceCounts.get(MocapMarkerArray.PROVENANCE_POINT_CLOUD_SOLVED) + ", modelSolved="
             + provenanceCounts.get(MocapMarkerArray.PROVENANCE_MODEL_SOLVED) + ", unknown=" + provenanceCounts.get(MocapMarkerArray.PROVENANCE_UNKNOWN)
             + ", notSeen=" + provenanceCounts.get(MocapMarkerArray.PROVENANCE_NOT_SEEN) + ", rejected=" + rejectedByProvenanceCount.get() + ", gaps="
             + messageGapCount.get() + ", malformed=" + malformedMessageCount.get() + ", droppedByConsumer=" + source.getDroppedFrameCount() + "]";
   }

   @Override
   public void close()
   {
      source.close();

      if (ownsNode)
         node.close();
   }
}
