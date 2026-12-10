package us.ihmc.alexMocap.ghost;

import alex_mocap_msgs.MocapMarkerArray;
import us.ihmc.jros2.ROS2Node;
import us.ihmc.jros2.ROS2QoSProfile;
import us.ihmc.jros2.ROS2Topic;

/**
 * The ROS 2 surface of the live mocap stream: one topic carrying labelled marker positions from
 * whatever is talking to Motive, consumed by {@code AlexMocapSCS2Visualizer}'s ghost.
 * <p>
 * The publisher lives on the mocap machine and is not part of this repository. The contract it has
 * to honour -- Z-up, metres, no tilt correction applied, and never a model-solved position flagged
 * as visible -- is written down beside the message definition, in
 * {@code alex-mocap/ros2/alex_mocap_msgs/MOCAP_STREAMING.md}. Keep that document and this class
 * in step; it is the only thing the other side reads.
 * </p>
 *
 * @see alex_mocap_msgs.MocapMarkerArray
 */
public class AlexMocapROS2API
{
   public static final ROS2Topic<?> ROOT = new ROS2Topic<>();

   /**
    * Labelled marker positions, one message per Motive frame.
    * <p>
    * Best-effort, deliberately. Motive streams at 100-200 Hz and the consumer keeps only the latest
    * frame anyway ({@code NatNetMocapSource} stages one frame and drops the rest by design), so a
    * reliable profile would spend retransmissions re-delivering data that is already stale by the
    * time it lands. A dropped frame costs one tick of a held ghost pose; a late frame costs a
    * reconstruction that describes where the robot used to be.
    * </p>
    */
   public static final String DEFAULT_TOPIC_NAME = "mocap_markers";

   public static final ROS2Topic<MocapMarkerArray> MOCAP_MARKERS_TOPIC = topic(DEFAULT_TOPIC_NAME);

   /**
    * Use whatever domain {@code ~/.ihmc/jros2.properties} declares.
    * <p>
    * The default, and deliberately not 0. A machine's jros2.properties is the one place its domain
    * is written down, and a ghost that silently overrode it would be on a different domain from
    * everything else the same operator is running.
    * </p>
    */
   public static final int DOMAIN_ID_FROM_JROS2_PROPERTIES = -1;

   /**
    * The marker topic under another name, for when the publisher was not told to use ours.
    * <p>
    * Same type and same QoS -- only the name moves. Renaming the topic is the one thing that can be
    * settled from this side without the other machine changing anything, which at a bringup is
    * occasionally the difference between collecting data and not.
    * </p>
    */
   public static ROS2Topic<MocapMarkerArray> topic(String topicName)
   {
      if (topicName == null || topicName.isBlank())
         return MOCAP_MARKERS_TOPIC;

      return ROOT.appendedWith(topicName.trim()).withType(MocapMarkerArray.class).withQoS(ROS2QoSProfile.BEST_EFFORT);
   }

   /**
    * A node for subscribing to the mocap stream.
    * <p>
    * Its own node rather than a shared one: the ghost is an observer that must be startable and
    * killable without touching whatever else the process is doing, and giving it a distinct name
    * makes it visible in {@code ros2 node list} when the question is "is anything even listening".
    * </p>
    */
   public static ROS2Node createMocapROS2Node()
   {
      return createMocapROS2Node(DOMAIN_ID_FROM_JROS2_PROPERTIES);
   }

   /**
    * @param domainId the ROS 2 domain, or {@link #DOMAIN_ID_FROM_JROS2_PROPERTIES} to take whatever
    *                 {@code ~/.ihmc/jros2.properties} says.
    *                 <p>
    *                 Worth being able to set, because a domain mismatch is the most silent failure
    *                 in this whole path: discovery simply never matches, no error is raised
    *                 anywhere, and the ghost sits at {@code WAITING_FOR_MOCAP} looking exactly like
    *                 a publisher that is not running. ROS 2's own default is 0 and IHMC machines are
    *                 routinely not on 0, so the two sides disagreeing is the expected case at a
    *                 first bringup rather than an unlikely one.
    *                 </p>
    */
   public static ROS2Node createMocapROS2Node(int domainId)
   {
      if (domainId < 0)
         return new ROS2Node("alex_mocap_ghost");

      return new ROS2Node("alex_mocap_ghost", domainId);
   }

   private AlexMocapROS2API()
   {
   }
}
