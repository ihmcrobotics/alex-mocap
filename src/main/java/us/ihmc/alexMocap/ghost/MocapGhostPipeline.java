package us.ihmc.alexMocap.ghost;

import us.ihmc.alexMocap.core.MocapFrame;
import us.ihmc.alexMocap.runtime.LinkPoseEstimator;
import us.ihmc.alexMocap.runtime.MeasuredLinkPoses;
import us.ihmc.alexMocap.runtime.PelvisStateExtractor;
import us.ihmc.euclid.transform.RigidBodyTransform;
import us.ihmc.euclid.tools.EuclidCoreTools;
import us.ihmc.euclid.tuple3D.Point3D;
import us.ihmc.euclid.tuple3D.interfaces.Point3DReadOnly;
import us.ihmc.euclid.tuple3D.interfaces.Vector3DReadOnly;
import us.ihmc.euclid.tuple4D.Quaternion;
import us.ihmc.euclid.tuple4D.interfaces.QuaternionReadOnly;
import us.ihmc.log.LogTools;
import us.ihmc.yoVariables.registry.YoRegistry;
import us.ihmc.yoVariables.variable.YoBoolean;
import us.ihmc.yoVariables.variable.YoDouble;
import us.ihmc.yoVariables.variable.YoEnum;
import us.ihmc.yoVariables.variable.YoInteger;
import us.ihmc.yoVariables.variable.YoLong;

/**
 * The per-tick engine: markers in, ghost pose out, with every number worth watching published.
 *
 * <h2>Where this runs</h2>
 * <p>
 * On the session's own thread, driven by a listener on the session's {@code time} variable. That
 * fires inside {@code Session.runTick()} after {@code RemoteSession.doSpecificRunTick()} has already
 * run {@code robotStateUpdater}, so the encoders are fresh, and before the buffer is written, so the
 * ghost's variables land in the same buffer frame as the robot they are drawn against.
 * </p>
 * <p>
 * <b>That listener runs inside {@code runTick}'s {@code try/catch(Throwable)}, which pauses the
 * session on a throw.</b> An unguarded bug here would freeze an operator's live view of a robot on a
 * gantry. So {@link #update()} catches everything, counts it, and disables itself permanently after
 * {@link #MAXIMUM_TICK_EXCEPTIONS}. The ghost is allowed to fail; it is not allowed to take the
 * visualizer with it.
 * </p>
 *
 * <h2>The order of operations, which is deliberate</h2>
 * <p>
 * Encoders are applied <b>unconditionally</b>, before and independent of any mocap. A ghost frozen
 * solid reads as "everything died"; a ghost that keeps articulating but stops translating reads as
 * "mocap dropped", which is the truth. Losing that distinction costs real diagnosis time.
 * </p>
 */
public class MocapGhostPipeline
{
   /** After this many exceptions the ghost disables itself rather than risk the session. */
   public static final int MAXIMUM_TICK_EXCEPTIONS = 10;

   private static final int MAXIMUM_LOGGED_EXCEPTIONS = 3;

   /** Rolling-mean tick budget. F6 on a handful of clusters is tens of microseconds; this is slack. */
   public static final double DEFAULT_TICK_BUDGET_MILLISECONDS = 1.0;

   private static final int TICK_BUDGET_WINDOW = 100;

   public enum PinMode
   {
      /** Follow the contact detector: pinned while floating, free once on the ground. */
      AUTO,
      /** Ghost translation tracks the real robot's. Orientation is still mocap's. */
      PINNED,
      /** Ghost translation is mocap's, in whatever frame Motive calls world. */
      FREE
   }

   public enum GhostState
   {
      DISABLED, WAITING_FOR_MOCAP, STALE, PINNED, FREE
   }

   private final MocapMarkerArraySubscriber subscriber;
   private final LinkPoseEstimator poseEstimator;
   private final PelvisStateExtractor pelvisExtractor;
   private final RemoteEncoderReader encoderReader;
   private final GroundContactDetector contactDetector;
   private final MocapGhostRobot ghost;

   private final MocapFrame frame;
   private final MeasuredLinkPoses poses;
   private final double[] jointAngles;
   private final RigidBodyTransform lastGoodPelvisPose = new RigidBodyTransform();
   private final Point3D mocapMinusRobot = new Point3D();
   private final Point3D rawMocapMinusRobot = new Point3D();
   private final Point3D registeredPosition = new Point3D();
   private final Quaternion registeredOrientation = new Quaternion();
   private final Point3D pinnedOffset = new Point3D();
   private final Vector3DReadOnly worldRegistrationOffset;
   private final double worldRegistrationYawOffsetRadians;

   private final YoRegistry registry = new YoRegistry("mocapGhostStatus");

   private final YoEnum<PinMode> pinMode = new YoEnum<>("ghostPinMode", registry, PinMode.class);
   private final YoEnum<GhostState> ghostState = new YoEnum<>("ghostState", registry, GhostState.class);
   private final YoBoolean ghostEnabled = new YoBoolean("ghostEnabled", registry);
   private final YoBoolean pinned = new YoBoolean("ghostPinned", registry);
   private final YoBoolean onGround = new YoBoolean("ghostOnGround", registry);
   private final YoBoolean onGroundRaw = new YoBoolean("ghostOnGroundRaw", registry);
   private final YoBoolean contactResolved = new YoBoolean("ghostContactSourceResolved", registry);
   private final YoBoolean stale = new YoBoolean("ghostStale", registry);
   private final YoBoolean pelvisAvailable = new YoBoolean("ghostPelvisAvailable", registry);
   private final YoBoolean applyPinOffsetAfterRelease = new YoBoolean("ghostApplyPinOffsetAfterRelease", registry);

   private final YoDouble ageSeconds = new YoDouble("ghostAgeSeconds", registry);
   private final YoDouble tickDurationMilliseconds = new YoDouble("ghostTickDurationMs", registry);
   private final YoDouble mocapMinusRobotX = new YoDouble("ghostMocapMinusRobotX", registry);
   private final YoDouble mocapMinusRobotY = new YoDouble("ghostMocapMinusRobotY", registry);
   private final YoDouble mocapMinusRobotZ = new YoDouble("ghostMocapMinusRobotZ", registry);
   private final YoDouble mocapMinusRobotMagnitude = new YoDouble("ghostMocapMinusRobotMagnitude", registry);
   private final YoDouble rawMocapMinusRobotX = new YoDouble("ghostRawMocapMinusRobotX", registry);
   private final YoDouble rawMocapMinusRobotY = new YoDouble("ghostRawMocapMinusRobotY", registry);
   private final YoDouble rawMocapMinusRobotZ = new YoDouble("ghostRawMocapMinusRobotZ", registry);
   private final YoDouble rawMocapMinusRobotMagnitude = new YoDouble("ghostRawMocapMinusRobotMagnitude", registry);
   private final YoDouble rawYawDisagreementDegrees = new YoDouble("ghostRawYawDisagreementDegrees", registry);
   private final YoDouble yawDisagreementDegrees = new YoDouble("ghostYawDisagreementDegrees", registry);
   private final YoDouble releaseJump = new YoDouble("ghostReleaseJump", registry);

   private final YoInteger visibleMarkerCount = new YoInteger("ghostVisibleMarkerCount", registry);
   private final YoInteger refusedClusterCount = new YoInteger("ghostRefusedClusterCount", registry);
   private final YoInteger unresolvedJointCount = new YoInteger("ghostUnresolvedJointCount", registry);
   private final YoInteger neverUpdatedJointCount = new YoInteger("ghostNeverUpdatedJointCount", registry);
   private final YoInteger tickExceptionCount = new YoInteger("ghostTickExceptionCount", registry);
   private final YoInteger releaseCount = new YoInteger("ghostReleaseCount", registry);

   private final YoLong framesRead = new YoLong("ghostFramesRead", registry);
   private final YoLong droppedFrames = new YoLong("ghostDroppedFrames", registry);
   private final YoLong messageGapCount = new YoLong("ghostMessageGapCount", registry);
   private final YoLong malformedMessageCount = new YoLong("ghostMalformedMessageCount", registry);
   private final YoLong rejectedByProvenanceCount = new YoLong("ghostRejectedByProvenanceCount", registry);

   private final double staleTimeoutSeconds;
   private final double tickBudgetMilliseconds;
   private final double[] tickDurations = new double[TICK_BUDGET_WINDOW];

   private int tickDurationIndex = 0;
   private int tickDurationSamples = 0;
   private boolean hasEverPosed = false;

   /**
    * Whether {@link #update()} read a new mocap frame this tick.
    * <p>
    * A capture recorded while the ghost is running must reuse the frame the pipeline already
    * consumed -- reading the source a second time would steal frames from the ghost, and the source
    * hands each frame to exactly one reader. This flag is how the caller knows the reused frame is
    * a new observation rather than the previous tick's, which would otherwise be written to the log
    * repeatedly and read as a robot standing impossibly still.
    * </p>
    */
   private boolean frameFreshThisTick = false;
   private boolean previousPinned = true;

   public MocapGhostPipeline(MocapMarkerArraySubscriber subscriber,
                             LinkPoseEstimator poseEstimator,
                             PelvisStateExtractor pelvisExtractor,
                             RemoteEncoderReader encoderReader,
                             GroundContactDetector contactDetector,
                             MocapGhostRobot ghost,
                             java.util.List<String> linkNames,
                             double staleTimeoutSeconds,
                             double tickBudgetMilliseconds,
                             Vector3DReadOnly worldRegistrationOffset,
                             double worldRegistrationYawOffsetRadians)
   {
      this.subscriber = subscriber;
      this.poseEstimator = poseEstimator;
      this.pelvisExtractor = pelvisExtractor;
      this.encoderReader = encoderReader;
      this.contactDetector = contactDetector;
      this.ghost = ghost;
      this.staleTimeoutSeconds = staleTimeoutSeconds;
      this.tickBudgetMilliseconds = tickBudgetMilliseconds;
      this.worldRegistrationOffset = worldRegistrationOffset;
      this.worldRegistrationYawOffsetRadians = worldRegistrationYawOffsetRadians;

      frame = subscriber.getSource().createFrame();
      poses = new MeasuredLinkPoses(linkNames);
      jointAngles = new double[ghost.getJointCount()];

      lastGoodPelvisPose.setToNaN();

      pinMode.set(PinMode.AUTO);
      ghostState.set(GhostState.WAITING_FOR_MOCAP);
      ghostEnabled.set(true);
      pinned.set(true);
      contactResolved.set(contactDetector.isResolved());
      unresolvedJointCount.set(encoderReader.getUnresolvedJointNames().size());
   }

   /**
    * One tick. Never throws.
    *
    * @return {@code false} once the ghost has permanently disabled itself.
    */
   public boolean update()
   {
      if (!ghostEnabled.getValue())
         return false;

      long startNanoTime = System.nanoTime();

      try
      {
         doUpdate();
      }
      catch (Throwable e)
      {
         int count = tickExceptionCount.getValue() + 1;
         tickExceptionCount.set(count);

         if (count <= MAXIMUM_LOGGED_EXCEPTIONS)
            LogTools.error("Mocap ghost tick failed (" + count + " of " + MAXIMUM_TICK_EXCEPTIONS + " before it disables itself): " + e, e);

         if (count >= MAXIMUM_TICK_EXCEPTIONS)
            disable("too many tick exceptions");
      }

      recordTickDuration(1.0e-6 * (System.nanoTime() - startNanoTime));
      return ghostEnabled.getValue();
   }

   private void doUpdate()
   {
      // --- 1. stream health, from atomics the DDS thread writes -------------------------------
      ageSeconds.set(subscriber.getSecondsSinceLastMessage());
      stale.set(subscriber.hasEverReceivedAMessage() && ageSeconds.getValue() > staleTimeoutSeconds);
      messageGapCount.set(subscriber.getMessageGapCount());
      malformedMessageCount.set(subscriber.getMalformedMessageCount());
      rejectedByProvenanceCount.set(subscriber.getRejectedByProvenanceCount());
      droppedFrames.set(subscriber.getSource().getDroppedFrameCount());
      framesRead.set(subscriber.getSource().getFramesRead());

      // --- 2. encoders, always ----------------------------------------------------------------
      encoderReader.pack(jointAngles);
      neverUpdatedJointCount.set(encoderReader.updateNeverUpdatedReport());

      for (int j = 0; j < jointAngles.length; j++)
         ghost.setJointPosition(j, jointAngles[j]);

      // --- 3. mocap, only when a new frame is staged ------------------------------------------
      // read() returning false is normal: Motive runs faster than the remote tick, and the source
      // keeps only the latest frame. It means "nothing new", not "the stream ended".
      frameFreshThisTick = subscriber.getSource().read(frame);

      if (frameFreshThisTick)
      {
         visibleMarkerCount.set(frame.getVisibleCount());

         poses.clear();
         poseEstimator.estimate(frame, poses);
         refusedClusterCount.set(countRefusedClusters());

         boolean extracted = pelvisExtractor.extract(poses);
         pelvisAvailable.set(extracted);

         if (extracted && !pelvisExtractor.getPelvisPose().containsNaN())
         {
            lastGoodPelvisPose.set(pelvisExtractor.getPelvisPose());
            hasEverPosed = true;
         }
      }

      // --- 4. pin state -----------------------------------------------------------------------
      contactDetector.update();
      onGroundRaw.set(contactDetector.isRawOnGround());
      onGround.set(contactDetector.isOnGround());

      Point3DReadOnly realPelvis = encoderReader.getRootTranslation();
      QuaternionReadOnly realPelvisOrientation = encoderReader.getRootOrientation();
      boolean nowPinned = decidePinned(pinMode.getEnumValue(), onGround.getValue(), realPelvis != null);

      updateDisagreement(realPelvis, realPelvisOrientation);

      if (nowPinned != previousPinned)
      {
         if (previousPinned)
         {
            // PINNED -> FREE. Latch the disagreement: this number IS the answer to "do the Motive
            // world and the estimator world share an origin", and it is the first thing to read
            // before quoting anything from a free-running ghost. No blending -- a smoothed release
            // would hide exactly what the ghost exists to show.
            releaseJump.set(mocapMinusRobotMagnitude.getValue());
            releaseCount.increment();

            if (realPelvis != null && hasEverPosed)
               pinnedOffset.set(mocapMinusRobot);
         }

         previousPinned = nowPinned;
      }

      pinned.set(nowPinned);

      // --- 5. pose the ghost ------------------------------------------------------------------
      if (hasEverPosed)
      {
         // Orientation is ALWAYS mocap's, pinned or free. Pinning is about where in the room the
         // robot is, which is meaningless while it hangs in a gantry; which way it is facing is not.
         // Corrected by the measured yaw offset, if any -- see MocapGhostConfiguration.WorldRegistration.
         // Zero until measured, so this is a no-op for every session that has not yet done that
         // registration. Pitch/roll are untouched: that is worldTilt's job, not this one's.
         registeredOrientation.setYawPitchRoll(lastGoodPelvisPose.getRotation().getYaw() - worldRegistrationYawOffsetRadians,
                                               lastGoodPelvisPose.getRotation().getPitch(),
                                               lastGoodPelvisPose.getRotation().getRoll());
         ghost.setOrientation(registeredOrientation);

         if (nowPinned)
         {
            ghost.setPosition(realPelvis);
         }
         else if (applyPinOffsetAfterRelease.getValue())
         {
            mocapMinusRobot.set(lastGoodPelvisPose.getTranslation());
            mocapMinusRobot.sub(pinnedOffset);
            ghost.setPosition(mocapMinusRobot);
            updateDisagreement(realPelvis, realPelvisOrientation);
         }
         else
         {
            // Corrected by the measured Motive-world-to-estimator-world offset, if any -- see
            // MocapGhostConfiguration.WorldRegistration. Zero until measured, so this is a no-op
            // for every session that has not yet done that registration.
            registeredPosition.set(lastGoodPelvisPose.getTranslation());
            registeredPosition.sub(worldRegistrationOffset);
            ghost.setPosition(registeredPosition);
         }
      }

      // --- 6. state ---------------------------------------------------------------------------
      if (!hasEverPosed)
         ghostState.set(GhostState.WAITING_FOR_MOCAP);
      else if (stale.getValue())
         ghostState.set(GhostState.STALE);
      else
         ghostState.set(nowPinned ? GhostState.PINNED : GhostState.FREE);
   }

   /**
    * The pin decision, isolated so it can be tested without standing up a session.
    * <p>
    * Note the last clause: with nothing to pin to, PINNED degrades to FREE rather than pinning to the
    * origin, which would look like a catastrophic mocap failure rather than a missing variable. An
    * unresolved contact detector reports {@code onGround = false}, so AUTO degrades to PINNED, which
    * is the conservative direction -- see {@link GroundContactDetector}.
    * </p>
    */
   static boolean decidePinned(PinMode mode, boolean onGround, boolean realPelvisAvailable)
   {
      boolean pinned = switch (mode)
      {
         case PINNED -> true;
         case FREE -> false;
         case AUTO -> !onGround;
      };

      return pinned && realPelvisAvailable;
   }

   /**
    * Published every tick, pinned or free, because it is the number that matters most.
    * <p>
    * Two versions, because they answer two different questions. {@code ghostRawMocapMinusRobot*} is
    * the unmodeled quantity -- read this to measure (or check) {@code worldRegistration} in the
    * first place. {@code ghostMocapMinusRobot*} has that registration subtracted out, so once it is
    * measured this is the number that actually reflects marker-calibration quality; until then the
    * two are identical, since the offset defaults to zero.
    * </p>
    */
   private void updateDisagreement(Point3DReadOnly realPelvis, QuaternionReadOnly realPelvisOrientation)
   {
      if (realPelvis == null || !hasEverPosed)
      {
         mocapMinusRobotX.setToNaN();
         mocapMinusRobotY.setToNaN();
         mocapMinusRobotZ.setToNaN();
         mocapMinusRobotMagnitude.setToNaN();
         rawMocapMinusRobotX.setToNaN();
         rawMocapMinusRobotY.setToNaN();
         rawMocapMinusRobotZ.setToNaN();
         rawMocapMinusRobotMagnitude.setToNaN();
      }
      else
      {
         rawMocapMinusRobot.set(lastGoodPelvisPose.getTranslation());
         rawMocapMinusRobot.sub(realPelvis);

         rawMocapMinusRobotX.set(rawMocapMinusRobot.getX());
         rawMocapMinusRobotY.set(rawMocapMinusRobot.getY());
         rawMocapMinusRobotZ.set(rawMocapMinusRobot.getZ());
         rawMocapMinusRobotMagnitude.set(rawMocapMinusRobot.norm());

         mocapMinusRobot.set(rawMocapMinusRobot);
         mocapMinusRobot.sub(worldRegistrationOffset);

         mocapMinusRobotX.set(mocapMinusRobot.getX());
         mocapMinusRobotY.set(mocapMinusRobot.getY());
         mocapMinusRobotZ.set(mocapMinusRobot.getZ());
         mocapMinusRobotMagnitude.set(mocapMinusRobot.norm());
      }

      if (realPelvisOrientation == null || !hasEverPosed)
      {
         rawYawDisagreementDegrees.setToNaN();
         yawDisagreementDegrees.setToNaN();
         return;
      }

      double rawYawDisagreementRadians = EuclidCoreTools.angleDifferenceMinusPiToPi(lastGoodPelvisPose.getRotation().getYaw(),
                                                                                    realPelvisOrientation.getYaw());
      rawYawDisagreementDegrees.set(Math.toDegrees(rawYawDisagreementRadians));
      yawDisagreementDegrees.set(Math.toDegrees(EuclidCoreTools.trimAngleMinusPiToPi(rawYawDisagreementRadians - worldRegistrationYawOffsetRadians)));
   }

   private int countRefusedClusters()
   {
      int refused = 0;

      for (int i = 0; i < poses.getLinkCount(); i++)
      {
         if (poses.getSource(i) == MeasuredLinkPoses.Source.NONE)
            refused++;
      }

      return refused;
   }

   private void recordTickDuration(double milliseconds)
   {
      tickDurationMilliseconds.set(milliseconds);
      tickDurations[tickDurationIndex] = milliseconds;
      tickDurationIndex = (tickDurationIndex + 1) % TICK_BUDGET_WINDOW;

      if (tickDurationSamples < TICK_BUDGET_WINDOW)
      {
         tickDurationSamples++;
         return;
      }

      double sum = 0.0;

      for (double duration : tickDurations)
         sum += duration;

      double mean = sum / TICK_BUDGET_WINDOW;

      if (mean > tickBudgetMilliseconds)
         disable("mean tick duration " + String.format("%.3f", mean) + " ms exceeded the " + tickBudgetMilliseconds + " ms budget");
   }

   private void disable(String reason)
   {
      if (!ghostEnabled.getValue())
         return;

      ghostEnabled.set(false);
      ghostState.set(GhostState.DISABLED);
      LogTools.error("Mocap ghost disabled: " + reason + ". The visualizer is unaffected.");
   }

   public YoRegistry getRegistry()
   {
      return registry;
   }

   public GhostState getGhostState()
   {
      return ghostState.getEnumValue();
   }

   public void setPinMode(PinMode mode)
   {
      pinMode.set(mode);
   }

   public PinMode getPinMode()
   {
      return pinMode.getEnumValue();
   }

   public boolean isPinned()
   {
      return pinned.getValue();
   }

   public boolean isStale()
   {
      return stale.getValue();
   }

   public boolean isEnabled()
   {
      return ghostEnabled.getValue();
   }

   public double getReleaseJump()
   {
      return releaseJump.getValue();
   }

   public double getMocapMinusRobotMagnitude()
   {
      return mocapMinusRobotMagnitude.getValue();
   }

   /** The uncorrected disagreement -- read this to measure {@code worldRegistration} in the first place. */
   public double getRawMocapMinusRobotMagnitude()
   {
      return rawMocapMinusRobotMagnitude.getValue();
   }

   public double getYawDisagreementDegrees()
   {
      return yawDisagreementDegrees.getValue();
   }

   /** The uncorrected yaw disagreement -- read this to measure {@code worldRegistration}'s yaw offset. */
   public double getRawYawDisagreementDegrees()
   {
      return rawYawDisagreementDegrees.getValue();
   }

   public boolean hasEverPosed()
   {
      return hasEverPosed;
   }

   /** Whether the last {@link #update()} consumed a new frame. See {@link #getLastFrame()}. */
   public boolean isFrameFreshThisTick()
   {
      return frameFreshThisTick;
   }

   /** The frame the last tick read. Shared, not copied: valid only until the next {@link #update()}. */
   public MocapFrame getLastFrame()
   {
      return frame;
   }

   public RemoteEncoderReader getEncoderReader()
   {
      return encoderReader;
   }
}
