package us.ihmc.alexMocap.ghost;

import us.ihmc.alexMocap.core.CalibrationResult;
import us.ihmc.alexMocap.core.ClusterLayout;
import us.ihmc.alexMocap.core.MarkerCluster;
import us.ihmc.alexMocap.frames.GravityAlignedWorldFrame;
import us.ihmc.alexMocap.model.RobotModelHandle;
import us.ihmc.alexMocap.runtime.LinkPoseEstimator;
import us.ihmc.alexMocap.runtime.PelvisStateExtractor;
import us.ihmc.euclid.referenceFrame.ReferenceFrame;
import us.ihmc.euclid.referenceFrame.tools.ReferenceFrameTools;
import us.ihmc.euclid.transform.RigidBodyTransform;
import us.ihmc.log.LogTools;
import us.ihmc.mecano.multiBodySystem.interfaces.JointBasics;
import us.ihmc.mecano.multiBodySystem.interfaces.RigidBodyBasics;
import us.ihmc.scs2.definition.robot.RobotDefinition;
import us.ihmc.scs2.definition.visual.VisualDefinition;
import us.ihmc.scs2.session.Session;
import us.ihmc.scs2.sessionVisualizer.jfx.SessionVisualizerControls;
import us.ihmc.yoVariables.registry.YoRegistry;
import us.ihmc.yoVariables.listener.YoVariableChangedListener;

import us.ihmc.alexMocap.core.MocapFrame;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.function.UnaryOperator;

/**
 * Builds the ghost onto a session, and takes all of it back off again.
 *
 * <h2>Why there is a lifecycle at all</h2>
 * <p>
 * {@code AlexSCS2Visualizer} starts with no session: it is a button panel on an empty GUI, and the
 * robot arrives when the operator connects to one. Everything the ghost needs -- the robot
 * definition, the encoder variables, the inertial frame, the registry to hang off -- therefore
 * exists only after a session change, and stops existing on the next one. Nothing here can be built
 * in a constructor.
 * </p>
 * <p>
 * A disconnect and reconnect happens <i>inside</i> one session, so the ghost survives it untouched:
 * it goes {@code STALE} and comes back. Only a genuine session change rebuilds.
 * </p>
 *
 * <h2>The order in {@link #attach} is load-bearing</h2>
 * <ol>
 * <li>build everything -- any failure here disables the ghost and leaves the visualizer alone;</li>
 * <li>{@code session.getRootRegistry().addChild(...)}, which is literally what
 * {@code SimulationConstructionSet2.addRegistry} does, and propagates to the visualizer's mirror
 * through the listeners {@code YoRegistryBuffer} and {@code LinkedYoRegistry} already hold;</li>
 * <li><b>then</b> {@code addYoGraphic}. The graphic's joint strings are resolved against that
 * mirror, so resolving them before the variables exist yields a silently inert graphic rather than
 * an error;</li>
 * <li>the floor, the pane bindings;</li>
 * <li>the tick listener <b>last</b>, so nothing ticks until everything it touches is up.</li>
 * </ol>
 * Teardown reverses it, and sets {@code enabled = false} first so the tick becomes a no-op on the
 * session thread before this thread starts pulling pieces out from under it.
 *
 * <h2>The subscriber outlives the session</h2>
 * <p>
 * It is created once and closed at shutdown. A ROS 2 node per session change would drop the stream
 * every time the operator reconnected, and worse, would make "is anything publishing" a question
 * whose answer depends on what the visualizer was doing at the time.
 * </p>
 */
public class MocapGhostSession
{
   private final SessionVisualizerControls controls;
   private final MocapGhostPane pane = new MocapGhostPane();
   private final MocapGhostConfiguration configuration;

   /** Process-lived, so the stream does not restart when the operator reconnects. Null when disabled. */
   private MocapMarkerArraySubscriber subscriber;

   /**
    * Read by the session thread every tick, written by JavaFX at teardown. Volatile because it is
    * the one thing that has to be seen across those two threads immediately: everything else is
    * detached only after this has been observed false.
    */
   private volatile boolean enabled = false;

   /** Whether the "we have a pose, show the ghost" edge has already fired for this attachment. */
   private volatile boolean visibilityRequested = false;

   private Session attachedSession;
   private MocapGhostPipeline pipeline;
   private MocapGhostRobot ghostRobot;
   private YoVariableChangedListener tickListener;
   private List<VisualDefinition> floorVisuals = List.of();

   /**
    * Marker-only touchdown timing, independent of {@link #pipeline}'s F6 pose reconstruction. Null
    * whenever the labelling has fewer than {@code MarkerCluster.MINIMUM_MARKERS} markers named for
    * that foot -- see {@link MarkerFootTouchdownDetector#fromLabeling}.
    */
   private MarkerFootTouchdownDetector leftFootTouchdownDetector;
   private MarkerFootTouchdownDetector rightFootTouchdownDetector;

   /**
    * Bumped per attach and appended to the mocap frame names.
    * <p>
    * Euclid rejects duplicate frame names under one parent, so a second connection would throw
    * inside {@code GravityAlignedWorldFrame}'s constructor without this. The reference track uses a
    * fixed {@code "_mocap"} suffix, which works exactly once.
    * </p>
    */
   private int sessionIndex = 0;

   /**
    * Why the ghost is not running, in the words shown to the operator.
    * <p>
    * Kept here as well as on the pane so that the reason is reachable from a log line, a test, or a
    * headless run -- "the ghost is disabled and the only place that says why is a JavaFX label" is
    * not a diagnosable state.
    * </p>
    */
   private volatile String disabledReason;

   /** Non-null only while recording. Read on the session thread, swapped on JavaFX. */
   private volatile MocapCaptureRecorder recorder;

   /** Set by the pane, consumed by the next tick. One row, then back to false. */
   private volatile boolean poseCaptureRequested = false;

   /** Live in capture-only mode, where there is no pipeline to hold them. */
   private RemoteEncoderReader captureEncoderReader;
   private MocapFrame captureFrame;
   private double[] captureJointAngles;

   public MocapGhostSession(SessionVisualizerControls controls)
   {
      this(controls, MocapGhostConfiguration.load());
   }

   public MocapGhostSession(SessionVisualizerControls controls, MocapGhostConfiguration configuration)
   {
      this.controls = controls;
      this.configuration = configuration;

      LogTools.info(configuration.summary());

      if (!configuration.canRecordCaptures())
      {
         LogTools.warn("Mocap ghost disabled: " + configuration.disabledReason());
         disable(configuration.disabledReason());
         return;
      }

      if (!configuration.isEnabled())
         LogTools.warn("Mocap ghost capture-only: " + configuration.disabledReason());

      try
      {
         subscriber = new MocapMarkerArraySubscriber(configuration.labeling(),
                                                     configuration.markerAcceptance().acceptPointCloudSolved(),
                                                     configuration.markerAcceptance().acceptModelSolved(),
                                                     configuration.topicName(),
                                                     configuration.domainId());
      }
      catch (Throwable e)
      {
         // A DDS node that will not come up is a configuration or network fault, not a reason to
         // take the visualizer down with it.
         LogTools.error("Mocap ghost could not subscribe: " + e, e);
         disable("could not subscribe to '" + configuration.topicName() + "': " + e);
      }

      disable("waiting for a session");
   }

   /** The ROS 2 subscriber, which outlives any one session. Null when the ghost is disabled. */
   public MocapMarkerArraySubscriber getSubscriber()
   {
      return subscriber;
   }

   /** Why the ghost is not running, or null when it is. */
   public String getDisabledReason()
   {
      return disabledReason;
   }

   public MocapGhostPane getGhostPane()
   {
      return pane;
   }

   public MocapGhostConfiguration getConfiguration()
   {
      return configuration;
   }

   /** The live pipeline, or null when nothing is attached. For tests and for diagnostics. */
   public MocapGhostPipeline getPipeline()
   {
      return pipeline;
   }

   public boolean isAttached()
   {
      return enabled;
   }

   /** {@code SessionChangeListener}. Runs on the JavaFX thread. */
   public void onSessionChanged(Session previousSession, Session newSession)
   {
      detach();

      if (newSession == null)
      {
         disable("no session");
         return;
      }

      if (!configuration.canRecordCaptures() || subscriber == null)
      {
         disable(configuration.disabledReason() == null ? "no mocap subscriber" : configuration.disabledReason());
         return;
      }

      try
      {
         attach(newSession);
      }
      catch (Throwable e)
      {
         // Everything from here is best-effort by construction: a half-built ghost must not leave
         // a graphic or a listener behind, and must not stop the operator using the visualizer.
         LogTools.error("Mocap ghost could not attach to session '" + newSession.getSessionName() + "': " + e, e);
         detach();
         disable(describe(e));
      }
   }

   /** Records the reason and shows it. Every path that gives up on the ghost goes through here. */
   private void disable(String reason)
   {
      disabledReason = reason;
      pane.setDisabled(reason);
   }

   private void attach(Session session) throws Exception
   {
      List<RobotDefinition> robotDefinitions = session.getRobotDefinitions();

      if (robotDefinitions == null || robotDefinitions.isEmpty())
      {
         disable("the session serves no robot definition, so there is nothing to draw a ghost of.");
         return;
      }

      // The session's own definition, not a fresh AlexRobotModel: it is literally the model the
      // remote robot is drawn from, its mesh paths were already resolved by the handshake's
      // resource zip, and its joint names are the ones the encoder variables are named after.
      RobotDefinition sessionDefinition = robotDefinitions.get(0);

      // A private root, NOT session.getInertialFrame(). This instance is a name-and-structure lookup
      // table -- link names, joint names, the base link, parent chains -- and never a source of
      // transforms, so it has no business in the session's frame tree. Parenting it there adds 97
      // frames that SCS2 tries to mirror into its frame browser and cannot: the floating joint's
      // afterPELVIS_LINK is not fixed-in-parent so it is dropped (ReferenceFrameManager:315), and
      // every descendant then reports "Parent frame not found" (:307). That path warns rather than
      // postponing because isARobotFrame() requires a RobotRootFrame ancestor, which only SCS2's own
      // simulation Robot creates -- RobotDefinition.newInstance builds a plain RigidBody root named
      // "rootBody". Duplicate root-frame names are independent trees, so this needs no per-session
      // suffix the way GravityAlignedWorldFrame does.
      ReferenceFrame modelRoot = ReferenceFrameTools.constructARootFrame("mocapGhostModel");
      RobotModelHandle model = new RobotModelHandle(sessionDefinition.newInstance(modelRoot));

      List<String> linkNames = model.getLinkNames();
      List<String> jointNames = model.getJointNames();

      String rootJointName = sessionDefinition.getRootJointDefinitions().isEmpty()
            ? null
            : sessionDefinition.getRootJointDefinitions().get(0).getName();

      if (rootJointName == null)
      {
         disable("the session's robot definition has no root joint, so the real robot's pelvis translation cannot be read for pin mode.");
         return;
      }

      YoRegistry sessionRootRegistry = session.getRootRegistry();

      RemoteEncoderReader encoderReader = new RemoteEncoderReader(sessionRootRegistry, sessionDefinition.getName(), rootJointName, jointNames);

      // Capture-only. Everything below this point needs a calibration; recording does not, and the
      // capture set a calibration is solved FROM has to be recorded before one can exist. Attaching
      // here rather than refusing is what makes the first day of a bringup possible.
      if (configuration.calibration() == null)
      {
         attachForCaptureOnly(session, encoderReader, jointNames);
         return;
      }

      CalibrationResult calibration = configuration.calibration();
      List<String> markedLinks = calibration.getLinkNames();

      List<String> missingLinks = new ArrayList<>();

      for (String markedLink : markedLinks)
      {
         if (!model.hasLink(markedLink))
            missingLinks.add(markedLink);
      }

      if (!missingLinks.isEmpty())
      {
         disable("the calibration is marked on link(s) this robot does not have: " + missingLinks
                          + ". The calibration was almost certainly solved against a different URDF -- calibration provenance says "
                          + calibration.getProvenance() + ".");
         return;
      }

      if (!markedLinks.contains(model.getBaseLinkName()))
      {
         disable("the calibration has no cluster on the base link '" + model.getBaseLinkName()
                          + "', so there is no pelvis pose to draw the ghost at. The ghost is a pelvis pose plus encoders; without a pelvis cluster "
                          + "there is nothing for it to show.");
         return;
      }

      // A missing finger wiggles a finger. A missing knee puts the whole shank and foot somewhere
      // else, and since the ghost exists to be compared against the real robot, that reads as a
      // mocap error rather than as an unresolved variable. So the marked chains are fatal and
      // everything else is not.
      List<String> criticalJoints = encoderReader.getUnresolvedJointsOnMarkedChains(markedLinks, model::getParentLinkName, parentJointOf(model));

      if (!criticalJoints.isEmpty())
      {
         disable("these joints lie between the pelvis and a marked link but have no q_<joint> variable in this session: " + criticalJoints
                          + ". The ghost would be posed with 0.0 for each and would look like a mocap fault.");
         return;
      }

      GravityAlignedWorldFrame world = new GravityAlignedWorldFrame(configuration.worldTilt(),
                                                                    session.getInertialFrame(),
                                                                    "_mocapGhost" + sessionIndex++);

      leftFootTouchdownDetector = buildTouchdownDetector("LEFT_FOOT", world, sessionRootRegistry);
      rightFootTouchdownDetector = buildTouchdownDetector("RIGHT_FOOT", world, sessionRootRegistry);

      List<MarkerCluster> clusters = buildClusters(calibration);

      LinkPoseEstimator poseEstimator = new LinkPoseEstimator(calibration,
                                                              clusters,
                                                              linkNames,
                                                              configuration.estimator().minimumVisibleMarkers(),
                                                              configuration.estimator().sigma2Fraction());

      PelvisStateExtractor pelvisExtractor = new PelvisStateExtractor(model.getBaseLinkName(),
                                                                      linkNames,
                                                                      world.getGravityAlignedWorld(),
                                                                      world.getMotiveWorld());

      GroundContactDetector contactDetector = GroundContactDetector.discover(sessionRootRegistry,
                                                                              configuration.contact().booleanNameSuffix(),
                                                                              configuration.contact().loadNameSuffix(),
                                                                              configuration.contact().loadThreshold(),
                                                                              configuration.contact().dwellTicks());

      ghostRobot = new MocapGhostRobot(sessionDefinition, jointNames, session.getInertialFrame());

      pipeline = new MocapGhostPipeline(subscriber,
                                        poseEstimator,
                                        pelvisExtractor,
                                        encoderReader,
                                        contactDetector,
                                        ghostRobot,
                                        linkNames,
                                        configuration.staleTimeoutSeconds(),
                                        configuration.tickBudgetMilliseconds(),
                                        configuration.worldRegistration().offsetInMotiveWorld(),
                                        configuration.worldRegistration().yawOffsetRadians());

      pipeline.setPinMode(configuration.contact().initialMode());

      // --- 2. registries first, so the graphic below can resolve against them -------------------
      sessionRootRegistry.addChild(ghostRobot.getRegistry());
      sessionRootRegistry.addChild(pipeline.getRegistry());

      attachedSession = session;

      // --- 3. the graphic, which reads the full variable names the step above just fixed --------
      controls.addYoGraphic(ghostRobot.createYoGraphic());

      // Invisible until there is a pose. An invisible ghost beats a ghost at the origin, which
      // reads as a catastrophic reconstruction failure rather than as "no markers yet".
      controls.setYoGraphicVisible(MocapGhostRobot.GRAPHIC_NAME, false);

      // --- 4. the floor, at Motive's z = 0 rather than the visualizer's ------------------------
      if (configuration.floor().draw())
      {
         RigidBodyTransform motiveToInertial = new RigidBodyTransform();
         world.getMotiveWorld().getTransformToDesiredFrame(motiveToInertial, session.getInertialFrame());

         floorVisuals = MotiveFloorVisual.create(motiveToInertial,
                                                 configuration.floor().halfExtentMetres(),
                                                 configuration.floor().spacingMetres(),
                                                 configuration.isWorldTiltMeasured());

         controls.addStaticVisuals(floorVisuals);
      }

      // --- 5. the pane, whose properties resolve against the mirror of step 2 -------------------
      pane.bind(configuration,
                controls.newYoEnumProperty("ghostPinMode"),
                controls.newYoEnumProperty("ghostState"),
                controls.newYoDoubleProperty("ghostMocapMinusRobotMagnitude"),
                controls.newYoDoubleProperty("ghostRawMocapMinusRobotMagnitude"),
                controls.newYoDoubleProperty("ghostYawDisagreementDegrees"),
                controls.newYoDoubleProperty("ghostRawYawDisagreementDegrees"),
                visible -> controls.setYoGraphicVisible(MocapGhostRobot.GRAPHIC_NAME, visible),
                this::startCapture,
                this::stopCapture,
                this::requestPoseCapture,
                this::getRecorder);

      // --- 6. the tick, last ---------------------------------------------------------------------
      enabled = true;
      disabledReason = null;
      tickListener = variable -> tick();
      session.getTime().addListener(tickListener);

      printBanner(session, model, markedLinks, contactDetector, encoderReader);
   }

   /**
    * Attaches enough to record, and nothing more.
    * <p>
    * No pipeline, no ghost, no floor: there is no calibration, so there is no pose to draw and any
    * attempt would be fiction. What there is, is the whole of the capture path -- markers arriving
    * under names the labelling knows, joint angles from the live robot, and the two written in
    * lockstep.
    * </p>
    */
   private void attachForCaptureOnly(Session session, RemoteEncoderReader encoderReader, List<String> jointNames)
   {
      captureEncoderReader = encoderReader;
      captureJointAngles = new double[jointNames.size()];
      captureFrame = subscriber.getSource().createFrame();
      attachedSession = session;

      pane.bindCaptureOnly(configuration, this::startCapture, this::stopCapture, this::requestPoseCapture, this::getRecorder);

      enabled = true;
      tickListener = variable -> tick();
      session.getTime().addListener(tickListener);

      LogTools.info("Mocap ghost attached in CAPTURE-ONLY mode to '" + session.getSessionName() + "': " + configuration.disabledReason()
                    + " Recording is available; nothing will be drawn.");
   }

   /**
    * Starts a recording.
    *
    * @param mode POSE for a calibration capture set, CONTINUOUS for sigma and G1. The distinction
    *             matters: CalibrationRunner turns every mocap row into one Capture, so a continuous
    *             log is not a large capture set, it is thousands of captures of one pose.
    */
   public synchronized boolean startCapture(Path directory, String name, MocapCaptureRecorder.Mode mode)
   {
      if (recorder != null)
      {
         LogTools.warn("A capture is already recording to " + recorder.getMocapFile() + ".");
         return false;
      }

      if (!enabled || captureJointAngles == null && pipeline == null)
      {
         LogTools.warn("Nothing is attached, so there are no encoders to record.");
         return false;
      }

      try
      {
         recorder = new MocapCaptureRecorder(directory.resolve(name + ".mocap.csv"),
                                             directory.resolve(name + ".encoders.csv"),
                                             configuration.labeling().getMarkers(),
                                             jointNamesForCapture(),
                                             mode);
         return true;
      }
      catch (Throwable e)
      {
         LogTools.error("Could not start a capture: " + e, e);
         recorder = null;
         return false;
      }
   }

   /** Stops and flushes. The encoder CSV does not exist on disk until this returns. */
   public synchronized MocapCaptureRecorder stopCapture()
   {
      MocapCaptureRecorder stopping = recorder;
      recorder = null;
      poseCaptureRequested = false;

      if (stopping == null)
         return null;

      try
      {
         stopping.close();
      }
      catch (Throwable e)
      {
         LogTools.error("Could not close the capture: " + e, e);
      }

      return stopping;
   }

   /** Asks the next tick for exactly one row. Only meaningful in POSE mode. */
   public void requestPoseCapture()
   {
      poseCaptureRequested = true;
   }

   public MocapCaptureRecorder getRecorder()
   {
      return recorder;
   }

   private List<String> jointNamesForCapture()
   {
      return captureEncoderReader != null ? captureEncoderReader.getJointNames() : pipeline.getEncoderReader().getJointNames();
   }

   /**
    * One capture row, on the session thread, from whichever half is live.
    * <p>
    * Reads the source directly rather than reusing the pipeline's frame: the pipeline consumes a
    * frame per tick and a capture must record the frame it actually paired the encoders with.
    * </p>
    */
   private void recordIfRequested()
   {
      MocapCaptureRecorder current = recorder;

      if (current == null)
         return;

      boolean wanted = current.getMode() == MocapCaptureRecorder.Mode.CONTINUOUS || poseCaptureRequested;

      if (!wanted)
         return;

      RemoteEncoderReader reader;
      MocapFrame frame;

      if (captureEncoderReader != null)
      {
         // Capture-only: nothing else is reading the source, so read it here.
         reader = captureEncoderReader;
         frame = captureFrame;

         if (!subscriber.getSource().read(frame))
            return;
      }
      else
      {
         // The ghost is running and has already consumed this tick's frame. The source hands each
         // frame to exactly one reader, so reading again here would steal frames from the ghost.
         // Reuse the one it read, and only when it is actually new -- otherwise a continuous log
         // fills with repeats of the last frame and reads as a robot standing impossibly still.
         if (!pipeline.isFrameFreshThisTick())
            return;

         reader = pipeline.getEncoderReader();
         frame = pipeline.getLastFrame();
      }

      if (reader == null || frame == null)
         return;

      if (captureJointAngles == null || captureJointAngles.length != reader.getJointNames().size())
         captureJointAngles = new double[reader.getJointNames().size()];

      reader.pack(captureJointAngles);

      // record() promises an epoch-based wall clock ("the OCU clock when those angles were read"),
      // not a monotonic one -- System.nanoTime()'s origin is arbitrary per JVM run and unrelated to
      // any epoch, so pairing it against the mocap frame's epoch-based timestamp produced a skew of
      // however far that run's arbitrary origin happened to land from 2026, sometimes small enough
      // to look fine and sometimes tens of years.
      if (current.record(frame, captureJointAngles, System.currentTimeMillis() * 1_000_000L))
         poseCaptureRequested = false;
   }

   /**
    * One tick, on the session's thread.
    * <p>
    * This runs inside {@code Session.runTick()}'s {@code try/catch(Throwable)}, which pauses the
    * session on a throw -- so a bug here would freeze an operator's live view of a robot on a
    * gantry. {@link MocapGhostPipeline#update()} never throws; the guard below is for the window
    * between {@code enabled = false} and the listener actually being removed.
    * </p>
    */
   private void tick()
   {
      if (!enabled)
         return;

      MocapGhostPipeline current = pipeline;

      if (current == null)
      {
         // Capture-only: there is no pipeline, but the capture path is the whole point of being here.
         recordIfRequested();
         return;
      }

      boolean stillEnabled = current.update();

      if (current.isFrameFreshThisTick())
      {
         double timeSeconds = attachedSession.getTime().getValue();

         if (leftFootTouchdownDetector != null)
            leftFootTouchdownDetector.update(current.getLastFrame(), timeSeconds);
         if (rightFootTouchdownDetector != null)
            rightFootTouchdownDetector.update(current.getLastFrame(), timeSeconds);
      }

      recordIfRequested();

      if (stillEnabled && !visibilityRequested && current.hasEverPosed())
      {
         // The one edge worth acting on: the ghost has a pose for the first time, so show it. Done
         // once rather than per tick, because setYoGraphicVisible crosses to the JavaFX thread.
         visibilityRequested = true;
         controls.setYoGraphicVisible(MocapGhostRobot.GRAPHIC_NAME, true);
      }
   }

   /**
    * Removes every trace of the ghost from the session and the GUI.
    * <p>
    * Safe to call when nothing is attached, and safe to call twice, because the session-changed
    * callback fires it before every rebuild and the shutdown hook fires it again.
    * </p>
    */
   public void detach()
   {
      // First, so the session thread stops doing anything before this thread takes the pieces away.
      enabled = false;
      visibilityRequested = false;

      stopCapture();

      captureEncoderReader = null;
      captureFrame = null;

      if (attachedSession != null && tickListener != null)
      {
         try
         {
            attachedSession.getTime().removeListener(tickListener);
         }
         catch (Throwable e)
         {
            LogTools.warn("Could not remove the mocap ghost tick listener: " + e);
         }
      }

      tickListener = null;

      if (ghostRobot != null)
      {
         try
         {
            controls.removeYoGraphic(MocapGhostRobot.GRAPHIC_NAME);
         }
         catch (Throwable e)
         {
            LogTools.warn("Could not remove the mocap ghost graphic: " + e);
         }
      }

      if (!floorVisuals.isEmpty())
      {
         try
         {
            // The retained instances, not equal-looking copies: the environment manager keys its
            // node map on the VisualDefinition object, so a rebuilt list removes nothing and the
            // next session gets a second floor.
            controls.removeStaticVisuals(floorVisuals);
         }
         catch (Throwable e)
         {
            LogTools.warn("Could not remove the mocap floor: " + e);
         }
      }

      floorVisuals = List.of();

      // The registries are deliberately NOT detached from the session root. The session they belong
      // to is being discarded whole, and a fresh YoRegistry with fresh variables is built for the
      // next one -- a YoVariable remembers its parent, so reusing them across sessions is the bug
      // this avoids rather than the tidiness it forgoes.
      pipeline = null;
      ghostRobot = null;
      leftFootTouchdownDetector = null;
      rightFootTouchdownDetector = null;
      attachedSession = null;
   }

   /** Called from the visualizer's shutdown listener. Closes the ROS 2 node the process has held. */
   public void shutdown()
   {
      detach();

      if (subscriber != null)
      {
         LogTools.info("Mocap ghost shutting down. " + subscriber.summary());

         try
         {
            subscriber.close();
         }
         catch (Throwable e)
         {
            LogTools.warn("Could not close the mocap subscriber: " + e);
         }

         subscriber = null;
      }
   }

   /**
    * One {@link MarkerCluster} per calibrated layout, and no other source.
    * <p>
    * Exactly what {@code ReplayRunner.buildClusters} does, for exactly the same reason: a
    * separately-configured cluster list is a way to silently disagree with the calibration that
    * produced the layouts, and the disagreement shows up as a pose that is subtly wrong rather than
    * as an error.
    * </p>
    */
   public static List<MarkerCluster> buildClusters(CalibrationResult calibration)
   {
      List<MarkerCluster> clusters = new ArrayList<>();

      for (ClusterLayout layout : calibration.getLayouts())
         clusters.add(new MarkerCluster(layout.getLinkName(), layout.getMarkers()));

      return clusters;
   }

   /**
    * Builds one foot's touchdown detector from the session's labelling, or returns null and logs a
    * warning if that foot is not labelled with {@code MarkerCluster.MINIMUM_MARKERS} markers.
    * <p>
    * A missing foot labelling is common on a bench where only the pelvis is mounted yet, and it must
    * not take the whole ghost down the way a missing marked chain does -- touchdown timing is a
    * bonus signal on top of the pose reconstruction, not a precondition for it.
    * </p>
    */
   private MarkerFootTouchdownDetector buildTouchdownDetector(String linkName, GravityAlignedWorldFrame world, YoRegistry sessionRootRegistry)
   {
      try
      {
         return MarkerFootTouchdownDetector.fromLabeling(linkName, configuration.labeling(), world, sessionRootRegistry);
      }
      catch (IllegalArgumentException e)
      {
         LogTools.warn("No marker touchdown detector for '" + linkName + "': " + e.getMessage());
         return null;
      }
   }

   /** Link name to the name of the joint above it, which {@code RobotModelHandle} does not expose. */
   private static UnaryOperator<String> parentJointOf(RobotModelHandle model)
   {
      return linkName ->
      {
         RigidBodyBasics body = model.getLink(linkName);

         if (body == null)
            return null;

         JointBasics parentJoint = body.getParentJoint();

         return parentJoint == null ? null : parentJoint.getName();
      };
   }

   private void printBanner(Session session,
                            RobotModelHandle model,
                            List<String> markedLinks,
                            GroundContactDetector contactDetector,
                            RemoteEncoderReader encoderReader)
   {
      StringBuilder banner = new StringBuilder();

      banner.append("Mocap ghost attached to session '").append(session.getSessionName()).append("'\n");
      banner.append("  calibration  ").append(configuration.calibrationPath()).append("  [").append(configuration.calibration().getProvenance()).append("]\n");
      banner.append("  urdfSha256   ")
            .append(configuration.calibration().getProvenance().urdfSha256())
            .append("  (a same-named URDF edited in place is undetectable here)\n");
      banner.append("  labelling    ").append(configuration.labelingPath()).append("  ").append(configuration.labeling()).append('\n');
      banner.append("  marked       ").append(markedLinks.size()).append(" of ").append(model.getLinkNames().size()).append(" links: ")
            .append(markedLinks).append('\n');
      banner.append("  joints       ").append(model.getJointCount()).append(", ").append(encoderReader.getUnresolvedJointNames().size())
            .append(" unresolved (none on a marked chain)\n");
      banner.append("  contact      ").append(contactDetector.isResolved() ? contactDetector.getSignalCount() + " signal(s)"
                                                                           : "UNRESOLVED -- AUTO behaves as PINNED").append('\n');
      banner.append("  world tilt   ").append(configuration.worldTilt()).append('\n');

      if (!configuration.isWorldTiltMeasured())
      {
         banner.append(String.format("               ASSUMED LEVEL -- worth up to %.1f mm of CoM height at 0.9 m%n",
                                     1000.0 * configuration.worldTilt().getComHeightError(0.9)));
      }

      banner.append("  watch        ghostState, ghostMocapMinusRobotMagnitude, ghostRefusedClusterCount, ghostAgeSeconds");

      LogTools.info(banner.toString());
   }

   private static String describe(Throwable e)
   {
      String message = e.getMessage();
      return e.getClass().getSimpleName() + (message == null || message.isBlank() ? "" : ": " + message);
   }
}
