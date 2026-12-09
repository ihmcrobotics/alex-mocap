package us.ihmc.alexMocap.ghost;

import us.ihmc.alexMocap.core.MarkerCluster;
import us.ihmc.alexMocap.core.MarkerId;
import us.ihmc.alexMocap.core.MarkerObservation;
import us.ihmc.alexMocap.core.MocapFrame;
import us.ihmc.alexMocap.frames.GravityAlignedWorldFrame;
import us.ihmc.alexMocap.mocap.MarkerLabeling;
import us.ihmc.euclid.referenceFrame.FramePoint3D;
import us.ihmc.euclid.referenceFrame.ReferenceFrame;
import us.ihmc.yoVariables.registry.YoRegistry;
import us.ihmc.yoVariables.variable.YoBoolean;
import us.ihmc.yoVariables.variable.YoDouble;
import us.ihmc.yoVariables.variable.YoInteger;

import java.util.ArrayList;
import java.util.List;

/**
 * Marker-only foot touchdown/liftoff detector: ground truth for <em>when</em> a foot reached the
 * floor, independent of the estimator and independent of F6's calibrated pose reconstruction.
 *
 * <h2>Why this is not {@link us.ihmc.alexMocap.runtime.LinkPoseEstimator}</h2>
 * <p>
 * F6 answers "what is this link's full 6-DOF pose", which needs a calibrated marker layout
 * ({@code ClusterLayout}, F4) and at least three non-collinear visible markers to solve a Kabsch
 * registration every tick. Touchdown timing needs neither: it is a question about the height of
 * whichever foot markers happen to be visible, at whatever instant that height stops decreasing.
 * Foot markers are also the ones most likely to be briefly occluded right at the moment of
 * contact (by the foot itself, the floor, or another link), which is exactly when a Kabsch solve
 * needing 3+ markers is least reliable. This class needs exactly one visible marker to report a
 * height, so it degrades gracefully where F6 would refuse the whole cluster.
 * </p>
 *
 * <h2>What this does NOT need</h2>
 * <ul>
 * <li><b>World-origin (translation) registration between Motive and the robot.</b> A constant
 * origin offset shifts every reported height by the same constant, which shifts the reported
 * touchdown <i>height</i> but not the touchdown <i>time</i> -- and time is what this class
 * reports. Threshold and hysteresis are in relative units against whatever this session's
 * {@code Wg} happens to call zero.</li>
 * <li><b>The calibrated marker-to-link offset.</b> Any consistent point on the foot cluster works;
 * a marker mounted 3 cm above the sole just shifts the calibrated threshold by a constant, which
 * {@link #DEFAULT_HEIGHT_THRESHOLD_METERS} already has slack for and which an operator can tune
 * empirically against a known stance.</li>
 * </ul>
 * <p>
 * What it DOES still need is the gravity/tilt correction: without it, a tilted Motive world makes
 * a flat floor read as a slope, and a foot could cross the height threshold purely from where in
 * the capture volume it stands, not because it moved. See {@link GravityAlignedWorldFrame}.
 * </p>
 *
 * <h2>Debounce, matching this codebase's convention</h2>
 * <p>
 * Symmetric-looking but asymmetric-by-value Schmitt trigger (enter/stay thresholds a few mm apart)
 * plus a consecutive-tick dwell, the same shape as
 * {@code us.ihmc.stateEstimation.invariantEstimator.FootSwitchContactProbabilityProvider} and
 * {@code TouchdownReseedLatch} on the estimator side. A marker cluster's height near the floor is
 * noisier than a filtered force signal, so a single-tick crossing must not flip the state.
 * </p>
 */
public class MarkerFootTouchdownDetector
{
   /** Height (m) below which the tracked point counts as "on the ground" once debounced. */
   public static final double DEFAULT_HEIGHT_THRESHOLD_METERS = 0.03;

   /** Hysteresis band (m): liftoff requires rising above threshold + this, touchdown below threshold - this. */
   public static final double DEFAULT_HYSTERESIS_METERS = 0.01;

   /** Consecutive ticks the crossing must hold before the debounced state flips, either direction. */
   public static final int DEFAULT_DWELL_TICKS = 10;

   private final String footName;
   private final List<MarkerId> markers;
   private final ReferenceFrame motiveWorld;
   private final ReferenceFrame gravityAlignedWorld;

   private final double touchdownHeight;
   private final double liftoffHeight;
   private final int dwellTicks;

   // Allocated once at the cluster size; the per-tick loop only writes into these, never allocates.
   private final FramePoint3D[] markerPointScratch;

   private boolean onGround = false;
   private int consecutiveCrossingTicks = 0;
   private long touchdownCount = 0;
   private long liftoffCount = 0;
   private double lastEventTimeSeconds = Double.NaN;

   private final YoDouble yoMinHeight;
   private final YoDouble yoVisibleMarkerCount;
   private final YoBoolean yoOnGround;
   private final YoBoolean yoRawBelowThreshold;
   private final YoInteger yoTouchdownCount;
   private final YoInteger yoLiftoffCount;
   private final YoDouble yoLastEventTimeSeconds;
   private final YoDouble[] yoMarkerHeights;

   /**
    * @param cluster             the foot's marker cluster. Only {@link MarkerCluster#getMarkers()}
    *                            is used -- the calibrated layout (F4) is deliberately not required.
    * @param world               supplies both {@code W} (raw marker frame) and {@code Wg}
    *                            (gravity-aligned, tilt-corrected) -- see class javadoc for why only
    *                            the rotation half of this matters here.
    * @param registry            parent registry; a child registry named
    *                            {@code "<linkName>MarkerTouchdownDetector"} is created and added to it, so
    *                            every YoVariable here is recorded by SCS2 like any other.
    */
   public MarkerFootTouchdownDetector(MarkerCluster cluster, GravityAlignedWorldFrame world, YoRegistry registry)
   {
      this(cluster, world, DEFAULT_HEIGHT_THRESHOLD_METERS, DEFAULT_HYSTERESIS_METERS, DEFAULT_DWELL_TICKS, registry);
   }

   public MarkerFootTouchdownDetector(MarkerCluster cluster,
                                      GravityAlignedWorldFrame world,
                                      double heightThresholdMeters,
                                      double hysteresisMeters,
                                      int dwellTicks,
                                      YoRegistry registry)
   {
      if (hysteresisMeters < 0.0)
         throw new IllegalArgumentException("hysteresisMeters must be >= 0, was " + hysteresisMeters);
      if (dwellTicks < 1)
         throw new IllegalArgumentException("dwellTicks must be >= 1, was " + dwellTicks);

      this.footName = cluster.getLinkName();
      this.markers = cluster.getMarkers();
      this.motiveWorld = world.getMotiveWorld();
      this.gravityAlignedWorld = world.getGravityAlignedWorld();
      this.touchdownHeight = heightThresholdMeters - hysteresisMeters;
      this.liftoffHeight = heightThresholdMeters + hysteresisMeters;
      this.dwellTicks = dwellTicks;

      markerPointScratch = new FramePoint3D[markers.size()];
      for (int i = 0; i < markerPointScratch.length; i++)
         markerPointScratch[i] = new FramePoint3D();

      YoRegistry childRegistry = new YoRegistry(footName + "MarkerTouchdownDetector");

      yoMinHeight = new YoDouble(footName + "MarkerMinHeight", childRegistry);
      yoVisibleMarkerCount = new YoDouble(footName + "MarkerVisibleCount", childRegistry);
      yoOnGround = new YoBoolean(footName + "MarkerOnGround", childRegistry);
      yoRawBelowThreshold = new YoBoolean(footName + "MarkerRawBelowThreshold", childRegistry);
      yoTouchdownCount = new YoInteger(footName + "MarkerTouchdownCount", childRegistry);
      yoLiftoffCount = new YoInteger(footName + "MarkerLiftoffCount", childRegistry);
      yoLastEventTimeSeconds = new YoDouble(footName + "MarkerLastEventTimeSeconds", childRegistry);
      yoLastEventTimeSeconds.set(Double.NaN);

      yoMarkerHeights = new YoDouble[markers.size()];
      for (int i = 0; i < markers.size(); i++)
         yoMarkerHeights[i] = new YoDouble(footName + "MarkerHeight_" + markers.get(i).getName(), childRegistry);

      registry.addChild(childRegistry);
   }

   /**
    * Builds the detector's {@link MarkerCluster} from a {@link MarkerLabeling} instead of a
    * hardcoded marker list, so re-mounting the physical markers (which renumbers every Motive
    * streaming id) never touches this code -- only the {@code .labels} file changes.
    * <p>
    * Uses the same cluster-inference rule {@code MarkerLabelingIO} documents and
    * {@code CalibrationRunner.inferClusters} implements for F6: everything in a marker's name
    * before the <b>last</b> underscore is taken as the URDF link name. A marker labelled
    * {@code LEFT_FOOT_LINK_M0} belongs to the {@code LEFT_FOOT_LINK} cluster regardless of which
    * Motive id currently feeds it.
    * </p>
    *
    * @param linkName the URDF link to build a cluster for, e.g. {@code "LEFT_FOOT_LINK"}. Must
    *                 match the naming convention exactly -- see class javadoc.
    * @param labeling read from the session's {@code .labels} file
    *                 ({@code MarkerLabelingIO.read(path)}); this method only reads marker
    *                 <i>names</i> out of it; it does not care which Motive id currently feeds them.
    * @throws IllegalArgumentException if fewer than {@link MarkerCluster#MINIMUM_MARKERS} markers
    *                                  in the labelling belong to {@code linkName} -- this is the
    *                                  same "fail loud at startup" the naming-rule violation in
    *                                  {@code MarkerLabelingIO} already gives for a malformed name,
    *                                  extended to a link that the current physical mounting simply
    *                                  did not label enough markers for.
    */
   public static MarkerFootTouchdownDetector fromLabeling(String linkName, MarkerLabeling labeling, GravityAlignedWorldFrame world, YoRegistry registry)
   {
      return new MarkerFootTouchdownDetector(clusterForLink(linkName, labeling), world, registry);
   }

   public static MarkerFootTouchdownDetector fromLabeling(String linkName,
                                                           MarkerLabeling labeling,
                                                           GravityAlignedWorldFrame world,
                                                           double heightThresholdMeters,
                                                           double hysteresisMeters,
                                                           int dwellTicks,
                                                           YoRegistry registry)
   {
      return new MarkerFootTouchdownDetector(clusterForLink(linkName, labeling), world, heightThresholdMeters, hysteresisMeters, dwellTicks, registry);
   }

   /** The name-prefix grouping rule, applied to one link at a time against an already-read labelling. */
   private static MarkerCluster clusterForLink(String linkName, MarkerLabeling labeling)
   {
      List<MarkerId> matching = new ArrayList<>();

      for (MarkerId marker : labeling.getMarkers())
      {
         String name = marker.getName();
         int lastUnderscore = name.lastIndexOf('_');

         if (lastUnderscore > 0 && name.substring(0, lastUnderscore).equals(linkName))
            matching.add(marker);
      }

      if (matching.size() < MarkerCluster.MINIMUM_MARKERS)
         throw new IllegalArgumentException("Link '" + linkName + "' has " + matching.size() + " marker(s) named '" + linkName
               + "_*' in this labelling; " + MarkerCluster.MINIMUM_MARKERS + " is the minimum for a cluster. Check the .labels file -- either the "
               + "physical markers for this link were not (re-)labelled, or the link name does not match the naming convention "
               + "('" + linkName + "_M0', etc.).");

      return new MarkerCluster(linkName, matching);
   }

   /**
    * One tick: reads this cluster's markers out of {@code frame}, updates the debounced on-ground
    * state, and publishes every YoVariable. Never throws -- an all-occluded cluster is reported as
    * zero visible markers and the debounced state simply holds, which is the same "assume nothing
    * changed" behaviour {@link GroundContactDetector} uses when it cannot resolve.
    *
    * @param frame           this tick's mocap frame.
    * @param timeSeconds     the session/replay time to stamp an event with, if one fires this tick.
    * @return true if the debounced on-ground state flipped this tick (a touchdown or a liftoff).
    */
   public boolean update(MocapFrame frame, double timeSeconds)
   {
      double minHeight = Double.POSITIVE_INFINITY;
      int visibleCount = 0;

      for (int i = 0; i < markers.size(); i++)
      {
         MarkerObservation observation = frame.get(markers.get(i));

         if (!observation.isVisible())
         {
            yoMarkerHeights[i].setToNaN();
            continue;
         }

         FramePoint3D point = markerPointScratch[i];
         point.setIncludingFrame(motiveWorld, observation.getPosition());
         point.changeFrame(gravityAlignedWorld);

         double height = point.getZ();
         yoMarkerHeights[i].set(height);

         if (height < minHeight)
            minHeight = height;
         visibleCount++;
      }

      yoVisibleMarkerCount.set(visibleCount);

      if (visibleCount == 0)
      {
         // Nothing to update the debounced state from this tick; hold, exactly like an unresolved
         // GroundContactDetector holds "assume floating" rather than guessing.
         yoMinHeight.setToNaN();
         yoRawBelowThreshold.set(false);
         consecutiveCrossingTicks = 0;
         return false;
      }

      yoMinHeight.set(minHeight);

      boolean crossingTowardGround = !onGround && minHeight < touchdownHeight;
      boolean crossingTowardAir = onGround && minHeight > liftoffHeight;
      yoRawBelowThreshold.set(minHeight < touchdownHeight);

      boolean flipped = false;

      if (crossingTowardGround || crossingTowardAir)
      {
         if (++consecutiveCrossingTicks >= dwellTicks)
         {
            onGround = !onGround;
            consecutiveCrossingTicks = 0;
            flipped = true;

            lastEventTimeSeconds = timeSeconds;
            yoLastEventTimeSeconds.set(timeSeconds);

            if (onGround)
            {
               touchdownCount++;
               yoTouchdownCount.set((int) touchdownCount);
            }
            else
            {
               liftoffCount++;
               yoLiftoffCount.set((int) liftoffCount);
            }
         }
      }
      else
      {
         consecutiveCrossingTicks = 0;
      }

      yoOnGround.set(onGround);
      return flipped;
   }

   public boolean isOnGround()
   {
      return onGround;
   }

   public String getFootName()
   {
      return footName;
   }

   public long getTouchdownCount()
   {
      return touchdownCount;
   }

   public long getLiftoffCount()
   {
      return liftoffCount;
   }

   /** Session time of the last touchdown or liftoff this detector fired, NaN before the first one. */
   public double getLastEventTimeSeconds()
   {
      return lastEventTimeSeconds;
   }
}
