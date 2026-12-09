package us.ihmc.alexMocap.ghost;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import us.ihmc.alexMocap.core.CalibrationResult;
import us.ihmc.alexMocap.core.CalibrationResultIO;
import us.ihmc.alexMocap.core.MarkerId;
import us.ihmc.alexMocap.frames.TiltMeasurement;
import us.ihmc.alexMocap.mocap.MarkerLabeling;
import us.ihmc.alexMocap.mocap.MarkerLabelingIO;
import us.ihmc.alexMocap.runtime.LinkPoseEstimator;
import us.ihmc.euclid.tuple3D.Vector3D;
import us.ihmc.log.LogTools;

import java.io.Reader;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.List;

/**
 * Everything session-specific the ghost needs, read from one JSON file and never from a constant.
 *
 * <h2>Disabled is a value, not an exception</h2>
 * <p>
 * {@link #load()} never throws. A missing file, an unparseable one, a calibration that names a
 * marker the labelling does not, a labelling with unfed markers -- every one of them produces a
 * configuration whose {@link #isEnabled()} is false and whose {@link #disabledReason()} says why, in
 * a sentence meant to be read off a pane at the gantry.
 * </p>
 * <p>
 * That is the whole point. This configuration is loaded from a JavaFX session-changed callback in a
 * visualizer an operator is using to bring up a robot. A thrown exception there costs the operator
 * their startup panel; a disabled ghost costs them the ghost, which is the thing that was optional
 * to begin with. {@code AlexMocapSCS2Visualizer} with no configuration must behave exactly like
 * {@code AlexSCS2Visualizer}.
 * </p>
 *
 * <h2>Derived, not configured</h2>
 * <p>
 * The marked links, the cluster list and the joint order are <b>not</b> in this file. They come from
 * the calibration and from the session's own robot definition, because a separately-configured
 * cluster list is a way to silently disagree with the calibration that produced the layouts. The
 * only things here are the ones nothing else can know: which files, which topic, how the floor was
 * measured, and the handful of thresholds.
 * </p>
 *
 * <h2>The tilt is deliberately not overridable from the command line</h2>
 * <p>
 * Every other field takes a {@code -Dalex.mocapGhost.*} override. The world tilt does not. A tilt is
 * a measured session constant that travels with the calibration, and a command-line flag invites
 * typing a plausible number -- which is exactly the failure FRAMEWORK.md §11 exists to prevent. If
 * the file does not carry one, the tilt is {@link TiltMeasurement#assumedLevel} and everything
 * downstream is required to make that look like the guess it is.
 * </p>
 */
public record MocapGhostConfiguration(Path configPath,
                                      String disabledReason,
                                      Path calibrationPath,
                                      Path labelingPath,
                                      CalibrationResult calibration,
                                      MarkerLabeling labeling,
                                      TiltMeasurement worldTilt,
                                      WorldRegistration worldRegistration,
                                      String topicName,
                                      int domainId,
                                      Path urdfPath,
                                      double sigmaMetres,
                                      ContactSettings contact,
                                      EstimatorSettings estimator,
                                      FloorSettings floor,
                                      MarkerAcceptance markerAcceptance,
                                      double staleTimeoutSeconds,
                                      double tickBudgetMilliseconds,
                                      boolean centerOfMass,
                                      List<String> warnings)
{
   /** Every {@code -D} override starts with this. The Gradle task forwards exactly this prefix. */
   public static final String PROPERTY_PREFIX = "alex.mocapGhost.";

   /** {@code -Dalex.mocapGhost.config=<path>}, or {@code ALEX_MOCAP_GHOST_CONFIG}. */
   public static final String CONFIG_PATH_PROPERTY = PROPERTY_PREFIX + "config";

   /** Every environment variable starts with this. {@code ALEX_MOCAP_GHOST_CONFIG}, and so on. */
   public static final String ENVIRONMENT_PREFIX = "ALEX_MOCAP_GHOST_";

   public static final int FORMAT_VERSION = 1;

   public static final String DEFAULT_TOPIC_NAME = "mocap_markers";
   public static final double DEFAULT_STALE_TIMEOUT_SECONDS = 0.5;

   /**
    * How far the configured tilt may differ from the one the calibration was solved at before it is
    * worth shouting about. A calibration solved at one tilt and applied at another is a silent
    * height bias of roughly {@code 0.9 m * θ}, so 0.05° is about 0.8 mm -- below the noise floor,
    * and the first tenth of a degree above it is already worth more than the marker noise.
    */
   public static final double TILT_DISAGREEMENT_WARNING_DEGREES = 0.05;

   /** Contact-detector settings. Suffixes rather than names: the prefixes are per-foot. */
   public record ContactSettings(MocapGhostPipeline.PinMode initialMode,
                                 String booleanNameSuffix,
                                 String loadNameSuffix,
                                 double loadThreshold,
                                 int dwellTicks)
   {
      public static ContactSettings defaults()
      {
         return new ContactSettings(MocapGhostPipeline.PinMode.AUTO,
                                    GroundContactDetector.DEFAULT_CONTACT_BOOLEAN_SUFFIX,
                                    GroundContactDetector.DEFAULT_LOAD_SUFFIX,
                                    GroundContactDetector.DEFAULT_LOAD_THRESHOLD,
                                    GroundContactDetector.DEFAULT_DWELL_TICKS);
      }
   }

   /** F6 settings. Both have defaults in {@code LinkPoseEstimator}; these only exist to loosen them. */
   public record EstimatorSettings(double sigma2Fraction, int minimumVisibleMarkers)
   {
      public static EstimatorSettings defaults()
      {
         return new EstimatorSettings(LinkPoseEstimator.DEFAULT_SIGMA2_FRACTION, 3);
      }
   }

   /** The Motive floor grid. Drawn at {@code z = 0} of the Motive frame, not of the visualizer's world. */
   public record FloorSettings(double halfExtentMetres, double spacingMetres, boolean draw)
   {
      public static FloorSettings defaults()
      {
         return new FloorSettings(3.0, 0.5, true);
      }
   }

   /**
    * Which Motive provenances count as measurements.
    * <p>
    * Both default to false, and the second one especially. A model-solved position is not a
    * measurement: Motive inferred it from the asset pose it estimated from the <i>other</i> markers,
    * using Motive's stored layout -- the very thing this project's calibration replaces.
    * </p>
    */
   public record MarkerAcceptance(boolean acceptPointCloudSolved, boolean acceptModelSolved)
   {
      public static MarkerAcceptance defaults()
      {
         return new MarkerAcceptance(false, false);
      }
   }

   /**
    * The one-time offset between Motive's world origin and the estimator's world origin -- position
    * and yaw both.
    * <p>
    * Marker calibration never solves this -- {@code BaseAlignmentSolver} works entirely inside
    * Motive's own world frame, so a fully-solved calibration says nothing about where that frame
    * sits relative to the robot's. Nothing has ever required the two to agree (see RUNNING.md,
    * "The mocap world origin is not the estimator's world origin"). Left unmeasured, {@code
    * ghostMocapMinusRobotMagnitude} reports the whole positional gap, which can be meters, and the
    * ghost's yaw can be off by however far Motive's forward axis disagrees with the estimator's --
    * seen on real hardware as the ghost lying rotated relative to an upright, correctly-facing robot.
    * </p>
    * <p>
    * There is no automatic solver for this in the codebase: measure it once with the robot standing
    * still and the ghost {@code FREE} (not {@code PINNED}, which hides the gap by drawing at the
    * robot's own position/orientation), by reading {@code ghostRawMocapMinusRobotX/Y/Z} and {@code
    * ghostRawYawDisagreementDegrees} off the pipeline, and hand-write them here -- the same
    * hand-measured-constant pattern {@code worldTilt} already uses. Pitch/roll are not included:
    * those are what {@code worldTilt} measures, and a robot standing on a level floor should already
    * agree with mocap on which way is up.
    * </p>
    */
   public record WorldRegistration(Vector3D offsetInMotiveWorld, double yawOffsetRadians, String note)
   {
      public static WorldRegistration unregistered()
      {
         return new WorldRegistration(new Vector3D(), 0.0, "");
      }

      public boolean isRegistered()
      {
         return offsetInMotiveWorld.norm() > 0.0 || yawOffsetRadians != 0.0;
      }
   }

   /** Loads from {@code -Dalex.mocapGhost.config}, or {@code ~/.ihmc/alexMocapGhost.json}. */
   public static MocapGhostConfiguration load()
   {
      return load(defaultConfigPath());
   }

   /**
    * {@code -Dalex.mocapGhost.config}, then {@code $ALEX_MOCAP_GHOST_CONFIG}, then
    * {@code ~/.ihmc/alexMocapGhost.json}.
    * <p>
    * The last one is why green-arrowing {@code AlexMocapSCS2Visualizer} out of an IDE needs no run
    * configuration at all: put the file there and every entry point finds it, including
    * {@code FakeMocapMarkerPublisher}, which deliberately reads the same one.
    * </p>
    */
   public static Path defaultConfigPath()
   {
      String override = resolve("config");

      if (override != null)
         return Paths.get(override);

      return Paths.get(System.getProperty("user.home"), ".ihmc", "alexMocapGhost.json");
   }

   /**
    * Where captures are written: {@code -Dalex.mocapGhost.captureDirectory}, then
    * {@code $ALEX_MOCAP_GHOST_CAPTURE_DIRECTORY}, then beside the configuration file.
    * <p>
    * Never the working directory. Gradle forks a {@code JavaExec} somewhere nobody chose and an IDE
    * uses the module root, so a capture you cannot find afterwards is a capture you take again --
    * and robot time is the expensive part.
    * </p>
    */
   public Path captureDirectory()
   {
      String override = resolve("captureDirectory");

      if (override != null)
         return Paths.get(override);

      if (configPath != null && configPath.getParent() != null)
         return configPath.getParent();

      return Paths.get(System.getProperty("user.dir"));
   }

   /**
    * The environment variable matching a {@code -D} suffix.
    * <p>
    * {@code contact.dwellTicks} becomes {@code ALEX_MOCAP_GHOST_CONTACT_DWELL_TICKS}: dots become
    * underscores, camelCase splits into words, everything uppercases. Mechanical on purpose, so the
    * two spellings never have to be listed side by side and drift apart.
    * </p>
    */
   public static String environmentVariableName(String suffix)
   {
      StringBuilder name = new StringBuilder(ENVIRONMENT_PREFIX);

      for (int i = 0; i < suffix.length(); i++)
      {
         char character = suffix.charAt(i);

         if (character == '.')
         {
            name.append('_');
         }
         else if (Character.isUpperCase(character))
         {
            name.append('_').append(character);
         }
         else
         {
            name.append(Character.toUpperCase(character));
         }
      }

      return name.toString();
   }

   /**
    * A {@code -D} override, or the environment variable, or null.
    * <p>
    * The system property wins. Both exist because they are used from different places: {@code -D}
    * from a Gradle command line or a one-off, the environment from a shell profile or an IDE's
    * shared run configuration, where it is set once and applies to every entry point.
    * </p>
    */
   private static String resolve(String suffix)
   {
      String property = System.getProperty(PROPERTY_PREFIX + suffix);

      if (property != null && !property.isBlank())
         return property.trim();

      String environment = System.getenv(environmentVariableName(suffix));

      return environment == null || environment.isBlank() ? null : environment.trim();
   }

   /**
    * Reads, resolves and validates. Never throws.
    *
    * @return a configuration that is either enabled with every file already read, or disabled with
    *         a reason fit to be shown to an operator.
    */
   public static MocapGhostConfiguration load(Path configPath)
   {
      try
      {
         return loadOrThrow(configPath);
      }
      catch (Throwable e)
      {
         // Throwable, not Exception: a NoClassDefFoundError from a partially-deployed classpath
         // must disable the ghost like anything else rather than take the visualizer's
         // session-changed callback with it.
         return disabled(configPath, describe(e));
      }
   }

   private static MocapGhostConfiguration loadOrThrow(Path configPath) throws Exception
   {
      if (configPath == null)
         return disabled(null, "no configuration path; set -D" + CONFIG_PATH_PROPERTY);

      if (!Files.isRegularFile(configPath))
      {
         return disabled(configPath,
                         "no ghost configuration at " + configPath + ". Write one there, or point -D" + CONFIG_PATH_PROPERTY
                         + " at it. The visualizer is otherwise identical to AlexSCS2Visualizer.");
      }

      JsonNode root;

      try (Reader reader = Files.newBufferedReader(configPath))
      {
         root = new ObjectMapper().readTree(reader);
      }

      if (root == null || !root.isObject())
         return disabled(configPath, configPath + " is not a JSON object.");

      int formatVersion = intOf(root, "formatVersion", FORMAT_VERSION);

      if (formatVersion != FORMAT_VERSION)
         return disabled(configPath, configPath + " declares formatVersion " + formatVersion + "; this build reads " + FORMAT_VERSION + ".");

      List<String> warnings = new ArrayList<>();

      // --- the two files, which are the only mandatory fields --------------------------------
      String calibrationText = property("calibration", textOf(root, "calibration", null));
      String labelingText = property("labeling", textOf(root, "labeling", null));

      // The labelling is mandatory; the calibration is not. Before a calibration exists there is
      // still plenty to do -- confirm the stream arrives under the names you think, measure sigma,
      // run G1, and record the capture set the calibration will be solved FROM -- and none of it
      // needs a calibration. "The ghost cannot draw" and "nothing can be recorded" are different
      // states, and only the first one is true here.
      if (labelingText == null || labelingText.isBlank())
         return disabled(configPath, configPath + " has no \"labeling\" path.");

      Path labelingPath = resolveAgainst(configPath, labelingText);

      if (!Files.isRegularFile(labelingPath))
         return disabled(configPath, "labelling file not found: " + labelingPath);

      Path calibrationPath = calibrationText == null || calibrationText.isBlank() ? null : resolveAgainst(configPath, calibrationText);

      if (calibrationPath != null && !Files.isRegularFile(calibrationPath))
         return disabled(configPath, "calibration file not found: " + calibrationPath);

      // Order matters. The labelling defines the marker set; the calibration is then read against
      // it, and CalibrationResultIO throws with a specific message if the calibration names a
      // marker the labelling lacks. That check is free and catches "we recalibrated and changed
      // the marker set but kept the old .labels file", which otherwise shows up as a cluster that
      // never reaches three visible markers.
      MarkerLabeling labeling = MarkerLabelingIO.read(labelingPath);
      List<MarkerId> markerSet = labeling.getMarkers();

      List<MarkerId> unfed = labeling.getUnfedMarkers();

      if (!unfed.isEmpty())
      {
         return disabled(configPath,
                         "the labelling at " + labelingPath + " leaves " + unfed.size() + " marker(s) with no Motive id: " + names(unfed)
                         + ". They can never become visible, so their clusters can never be posed.");
      }

      CalibrationResult calibration = calibrationPath == null ? null : CalibrationResultIO.read(calibrationPath, markerSet);

      if (calibration != null && !calibration.isFullySolved())
      {
         return disabled(configPath,
                         "the calibration at " + calibrationPath + " is not fully solved -- at least one marker has no position in its link frame. "
                         + "Re-run the calibration; a partial layout poses the ghost from a cluster it cannot register.");
      }

      // --- the tilt, which is measured or explicitly not --------------------------------------
      TiltMeasurement worldTilt = readTilt(root, configPath, warnings);

      // --- the world registration, which calibration never solves -----------------------------
      WorldRegistration worldRegistration = readWorldRegistration(root, configPath, warnings);

      CalibrationResult.Provenance provenance = calibration == null ? CalibrationResult.Provenance.unknown() : calibration.getProvenance();

      if (calibration == null)
      {
         warnings.add("no \"calibration\" in " + configPath + ": capture-only. The stream can be recorded and sigma and G1 can be run, "
                      + "but nothing can be drawn and no pose means anything yet.");
      }
      else
      {
         LogTools.info("Mocap ghost calibration " + calibrationPath + "  [" + provenance + "]"
                       + (provenance.urdfSha256() == null ? ", urdfSha256=unrecorded" : ", urdfSha256=" + provenance.urdfSha256()));
      }

      if (provenance.hasMeasuredWorldTilt())
      {
         double disagreementDegrees = Math.toDegrees(Math.abs(provenance.worldTiltRadians() - worldTilt.getTiltMagnitude()));

         if (disagreementDegrees > TILT_DISAGREEMENT_WARNING_DEGREES)
         {
            String warning = String.format(
                  "the configured world tilt (%.4f°) disagrees with the one the calibration was solved at (%.4f°) by %.4f°. "
                  + "A calibration solved at one tilt and applied at another is a silent height bias of about %.1f mm at 0.9 m.",
                  Math.toDegrees(worldTilt.getTiltMagnitude()),
                  Math.toDegrees(provenance.worldTiltRadians()),
                  disagreementDegrees,
                  1000.0 * 0.9 * Math.toRadians(disagreementDegrees));

            warnings.add(warning);
            LogTools.warn(warning);
         }
      }

      // --- everything else, each with a -D override -------------------------------------------
      String topicName = property("topic", textOf(root, "topic", DEFAULT_TOPIC_NAME));

      // The domain is the most silent failure in this whole path: a mismatch means DDS discovery
      // never matches, nothing anywhere raises an error, and the ghost sits at WAITING_FOR_MOCAP
      // looking exactly like a publisher that is not running. Absent here means "whatever
      // ~/.ihmc/jros2.properties says", which is where a machine's domain is actually written down.
      int domainId = intProperty("domainId", intOf(root, "domainId", AlexMocapROS2API.DOMAIN_ID_FROM_JROS2_PROPERTIES));

      // Both are needed only by the offline calibration, never by the ghost, so their absence is not
      // a reason to refuse anything -- AlexMocapCalibration says which one is missing when it needs
      // it. sigma has no default anywhere on purpose (FRAMEWORK.md 20.1): the wand residual is an
      // average over the whole lab and is not a substitute for the per-axis noise at the gantry.
      String urdfText = property("urdf", textOf(root, "urdf", null));
      Path urdfPath = urdfText == null || urdfText.isBlank() ? null : resolveAgainst(configPath, urdfText);
      double sigmaMetres = doubleProperty("sigmaMetres", doubleOf(root, "sigmaMetres", Double.NaN));

      JsonNode contactNode = root.path("contact");
      ContactSettings contactDefaults = ContactSettings.defaults();
      ContactSettings contact = new ContactSettings(pinMode(property("contact.mode", textOf(contactNode, "mode", contactDefaults.initialMode().name())),
                                                            contactDefaults.initialMode(),
                                                            warnings),
                                                    property("contact.booleanNameSuffix",
                                                             textOf(contactNode, "booleanNameSuffix", contactDefaults.booleanNameSuffix())),
                                                    property("contact.loadNameSuffix", textOf(contactNode, "loadNameSuffix", contactDefaults.loadNameSuffix())),
                                                    doubleProperty("contact.loadThreshold",
                                                                  doubleOf(contactNode, "loadThreshold", contactDefaults.loadThreshold())),
                                                    intProperty("contact.dwellTicks", intOf(contactNode, "dwellTicks", contactDefaults.dwellTicks())));

      JsonNode estimatorNode = root.path("estimator");
      EstimatorSettings estimatorDefaults = EstimatorSettings.defaults();
      EstimatorSettings estimator = new EstimatorSettings(doubleProperty("estimator.sigma2Fraction",
                                                                        doubleOf(estimatorNode, "sigma2Fraction", estimatorDefaults.sigma2Fraction())),
                                                          intProperty("estimator.minimumVisibleMarkers",
                                                                      intOf(estimatorNode,
                                                                            "minimumVisibleMarkers",
                                                                            estimatorDefaults.minimumVisibleMarkers())));

      JsonNode floorNode = root.path("floor");
      FloorSettings floorDefaults = FloorSettings.defaults();
      FloorSettings floor = new FloorSettings(doubleProperty("floor.halfExtentMetres",
                                                             doubleOf(floorNode, "halfExtentMetres", floorDefaults.halfExtentMetres())),
                                              doubleProperty("floor.spacingMetres", doubleOf(floorNode, "spacingMetres", floorDefaults.spacingMetres())),
                                              booleanProperty("floor.draw", booleanOf(floorNode, "draw", floorDefaults.draw())));

      JsonNode acceptanceNode = root.path("markerAcceptance");
      MarkerAcceptance acceptanceDefaults = MarkerAcceptance.defaults();
      MarkerAcceptance markerAcceptance = new MarkerAcceptance(booleanProperty("markerAcceptance.acceptPointCloudSolved",
                                                                               booleanOf(acceptanceNode,
                                                                                         "acceptPointCloudSolved",
                                                                                         acceptanceDefaults.acceptPointCloudSolved())),
                                                               booleanProperty("markerAcceptance.acceptModelSolved",
                                                                               booleanOf(acceptanceNode,
                                                                                         "acceptModelSolved",
                                                                                         acceptanceDefaults.acceptModelSolved())));

      if (markerAcceptance.acceptModelSolved())
      {
         String warning = "MODEL_SOLVED markers are being accepted. Those are not measurements -- Motive inferred them from its own stored asset layout, "
                          + "which is the thing this calibration replaces. Expect a pose bias of roughly delta/(N*r). Turn this off unless you are "
                          + "deliberately measuring what it costs.";
         warnings.add(warning);
         LogTools.warn(warning);
      }

      double staleTimeoutSeconds = doubleProperty("staleTimeoutSeconds", doubleOf(root, "staleTimeoutSeconds", DEFAULT_STALE_TIMEOUT_SECONDS));
      double tickBudgetMilliseconds = doubleProperty("tickBudgetMs",
                                                     doubleOf(root, "tickBudgetMs", MocapGhostPipeline.DEFAULT_TICK_BUDGET_MILLISECONDS));
      boolean centerOfMass = booleanProperty("centerOfMass", booleanOf(root, "centerOfMass", false));

      // Capture-only is still "disabled" as far as drawing goes -- isEnabled() gates the pipeline --
      // but canRecordCaptures() is true, and that is the distinction the session acts on.
      String captureOnlyReason = calibration != null
            ? null
            : "no \"calibration\" in " + configPath + ": capture only. Record a capture set, then run CalibrationRunner --calibrate.";

      return new MocapGhostConfiguration(configPath,
                                         captureOnlyReason,
                                         calibrationPath,
                                         labelingPath,
                                         calibration,
                                         labeling,
                                         worldTilt,
                                         worldRegistration,
                                         topicName,
                                         domainId,
                                         urdfPath,
                                         sigmaMetres,
                                         contact,
                                         estimator,
                                         floor,
                                         markerAcceptance,
                                         staleTimeoutSeconds,
                                         tickBudgetMilliseconds,
                                         centerOfMass,
                                         List.copyOf(warnings));
   }

   /**
    * The tilt, from the file or explicitly assumed.
    * <p>
    * {@code TiltMeasurement} has no default constructor and no zero-argument "level" by design, so
    * the absent case has to be spelled out. It is spelled out here, once, with a note that names the
    * file -- so that a report or a banner quoting {@code tilt.toString()} says where the assumption
    * came from rather than merely that there was one.
    * </p>
    */
   private static TiltMeasurement readTilt(JsonNode root, Path configPath, List<String> warnings)
   {
      JsonNode tiltNode = root.path("worldTilt");

      if (tiltNode.isMissingNode() || tiltNode.isNull() || !tiltNode.isObject())
      {
         String warning = "no \"worldTilt\" in " + configPath + "; nobody measured the floor. FRAMEWORK.md section 11 forbids this for real work.";
         warnings.add(warning);
         return TiltMeasurement.assumedLevel(warning);
      }

      String methodText = textOf(tiltNode, "method", null);
      TiltMeasurement.Method method;

      try
      {
         method = methodText == null ? TiltMeasurement.Method.ASSUMED_LEVEL : TiltMeasurement.Method.valueOf(methodText.trim().toUpperCase());
      }
      catch (IllegalArgumentException e)
      {
         String warning = "\"worldTilt.method\" in " + configPath + " is '" + methodText + "', which is not one of "
                          + List.of(TiltMeasurement.Method.values()) + "; treating the floor as unmeasured.";
         warnings.add(warning);
         return TiltMeasurement.assumedLevel(warning);
      }

      if (method == TiltMeasurement.Method.ASSUMED_LEVEL)
      {
         String warning = "\"worldTilt.method\" in " + configPath + " is ASSUMED_LEVEL: the floor was not measured.";
         warnings.add(warning);
         return TiltMeasurement.assumedLevel(warning);
      }

      double aboutXDegrees = doubleOf(tiltNode, "aboutXDegrees", 0.0);
      double aboutYDegrees = doubleOf(tiltNode, "aboutYDegrees", 0.0);
      String note = textOf(tiltNode, "note", "");

      if (note.isBlank())
      {
         // Not fatal, but a measured tilt with no record of how is halfway back to an assumed one.
         warnings.add("\"worldTilt\" in " + configPath + " has no \"note\" saying how it was measured.");
      }

      return TiltMeasurement.fromTiltAngles(Math.toRadians(aboutXDegrees), Math.toRadians(aboutYDegrees), method, note);
   }

   /**
    * The Motive-world-to-estimator-world offset, from the file or explicitly unmeasured.
    * <p>
    * Absent means zero, which is a guess exactly as loud as {@code worldTilt}'s ASSUMED_LEVEL --
    * spelled out in a warning, never silently applied.
    * </p>
    */
   private static WorldRegistration readWorldRegistration(JsonNode root, Path configPath, List<String> warnings)
   {
      JsonNode node = root.path("worldRegistration");

      if (node.isMissingNode() || node.isNull() || !node.isObject())
      {
         warnings.add("no \"worldRegistration\" in " + configPath + "; Motive's world origin and the estimator's world origin are assumed to coincide. "
                      + "They are two independently-placed origins that calibration never solves for (see RUNNING.md, \"The mocap world origin is not "
                      + "the estimator's world origin\") -- until this is measured, ghostMocapMinusRobotMagnitude reports that whole unmeasured gap, "
                      + "which can be meters.");
         return WorldRegistration.unregistered();
      }

      double offsetX = doubleOf(node, "offsetX", 0.0);
      double offsetY = doubleOf(node, "offsetY", 0.0);
      double offsetZ = doubleOf(node, "offsetZ", 0.0);
      double yawOffsetDegrees = doubleOf(node, "yawOffsetDegrees", 0.0);
      String note = textOf(node, "note", "");

      if (note.isBlank())
         warnings.add("\"worldRegistration\" in " + configPath + " has no \"note\" saying when/how it was captured.");

      return new WorldRegistration(new Vector3D(offsetX, offsetY, offsetZ), Math.toRadians(yawOffsetDegrees), note);
   }

   public static MocapGhostConfiguration disabled(Path configPath, String reason)
   {
      return new MocapGhostConfiguration(configPath,
                                         reason,
                                         null,
                                         null,
                                         null,
                                         null,
                                         TiltMeasurement.assumedLevel("the ghost is disabled: " + reason),
                                         WorldRegistration.unregistered(),
                                         DEFAULT_TOPIC_NAME,
                                         AlexMocapROS2API.DOMAIN_ID_FROM_JROS2_PROPERTIES,
                                         null,
                                         Double.NaN,
                                         ContactSettings.defaults(),
                                         EstimatorSettings.defaults(),
                                         FloorSettings.defaults(),
                                         MarkerAcceptance.defaults(),
                                         DEFAULT_STALE_TIMEOUT_SECONDS,
                                         MocapGhostPipeline.DEFAULT_TICK_BUDGET_MILLISECONDS,
                                         false,
                                         List.of());
   }

   /** Whether the ghost can be drawn: a calibration is present, solved, and agrees with the labelling. */
   public boolean isEnabled()
   {
      return disabledReason == null;
   }

   /**
    * Whether the stream can be subscribed to and recorded, which needs only the labelling.
    * <p>
    * Deliberately weaker than {@link #isEnabled()}. Before a calibration exists there is still a
    * great deal to do -- confirm markers are arriving under the names you think, measure σ, run G1,
    * and record the capture set the calibration will be solved from -- and none of it needs a
    * calibration. Gating the subscriber on {@link #isEnabled()} would mean the one configuration
    * you have on the first day of a bringup is the one that cannot tell you anything.
    * </p>
    */
   /** Whether {@code sigmaMetres} was given. There is deliberately no default (FRAMEWORK.md §20.1). */
   public boolean hasMeasuredSigma()
   {
      return Double.isFinite(sigmaMetres) && sigmaMetres > 0.0;
   }

   public boolean canRecordCaptures()
   {
      return labeling != null;
   }

   /** Whether the floor was measured, as opposed to assumed level. Drives the amber grid and the banner. */
   public boolean isWorldTiltMeasured()
   {
      return worldTilt != null && worldTilt.isMeasured();
   }

   /** One line for the startup banner. Reads the same whether the ghost came up or not. */
   public String summary()
   {
      if (!isEnabled())
      {
         return "MocapGhostConfiguration[" + (canRecordCaptures() ? "CAPTURE ONLY" : "DISABLED") + ": " + disabledReason
                + (canRecordCaptures() ? ", topic=" + topicName + ", " + labeling.getLabelledCount() + " labelled markers" : "") + "]";
      }

      return "MocapGhostConfiguration[" + configPath + ", topic=" + topicName + ", domain="
             + (domainId < 0 ? "from jros2.properties" : String.valueOf(domainId)) + ", " + calibration.getLinkNames().size() + " marked links, "
             + labeling.getLabelledCount() + " labelled markers, tilt=" + worldTilt + ", warnings=" + warnings.size() + "]";
   }

   // ---------------------------------------------------------------------------------------------
   // -D overrides and JSON access. Every reader tolerates a missing node, because a partial file
   // that falls back to defaults is more useful at 2 a.m. than one that refuses to load.
   // ---------------------------------------------------------------------------------------------

   /** A relative path in the file is relative to the file, not to whatever directory Gradle forked in. */
   private static Path resolveAgainst(Path configPath, String text)
   {
      Path path = Paths.get(text.trim());

      if (path.isAbsolute() || configPath.getParent() == null)
         return path;

      return configPath.getParent().resolve(path).normalize();
   }

   private static String property(String suffix, String fallback)
   {
      String value = resolve(suffix);
      return value == null ? fallback : value;
   }

   private static double doubleProperty(String suffix, double fallback)
   {
      String value = resolve(suffix);

      if (value == null)
         return fallback;

      try
      {
         return Double.parseDouble(value);
      }
      catch (NumberFormatException e)
      {
         LogTools.warn(PROPERTY_PREFIX + suffix + " / " + environmentVariableName(suffix) + " = '" + value + "' is not a number; using " + fallback + ".");
         return fallback;
      }
   }

   private static int intProperty(String suffix, int fallback)
   {
      String value = resolve(suffix);

      if (value == null)
         return fallback;

      try
      {
         return Integer.parseInt(value);
      }
      catch (NumberFormatException e)
      {
         LogTools.warn(PROPERTY_PREFIX + suffix + " / " + environmentVariableName(suffix) + " = '" + value + "' is not an integer; using " + fallback + ".");
         return fallback;
      }
   }

   private static boolean booleanProperty(String suffix, boolean fallback)
   {
      String value = resolve(suffix);
      return value == null ? fallback : Boolean.parseBoolean(value);
   }

   private static MocapGhostPipeline.PinMode pinMode(String text, MocapGhostPipeline.PinMode fallback, List<String> warnings)
   {
      if (text == null || text.isBlank())
         return fallback;

      try
      {
         return MocapGhostPipeline.PinMode.valueOf(text.trim().toUpperCase());
      }
      catch (IllegalArgumentException e)
      {
         warnings.add("'" + text + "' is not a pin mode; using " + fallback + ". Valid: " + List.of(MocapGhostPipeline.PinMode.values()));
         return fallback;
      }
   }

   private static String textOf(JsonNode node, String field, String fallback)
   {
      JsonNode value = node == null ? null : node.get(field);
      return value == null || !value.isTextual() ? fallback : value.textValue();
   }

   private static double doubleOf(JsonNode node, String field, double fallback)
   {
      JsonNode value = node == null ? null : node.get(field);
      return value == null || !value.isNumber() ? fallback : value.doubleValue();
   }

   private static int intOf(JsonNode node, String field, int fallback)
   {
      JsonNode value = node == null ? null : node.get(field);
      return value == null || !value.isNumber() ? fallback : value.intValue();
   }

   private static boolean booleanOf(JsonNode node, String field, boolean fallback)
   {
      JsonNode value = node == null ? null : node.get(field);
      return value == null || !value.isBoolean() ? fallback : value.booleanValue();
   }

   private static String names(List<MarkerId> markers)
   {
      List<String> markerNames = new ArrayList<>();

      for (MarkerId marker : markers)
         markerNames.add(marker.getName());

      return markerNames.toString();
   }

   /** The exception's own message where it has one, since these are shown to an operator verbatim. */
   private static String describe(Throwable e)
   {
      String message = e.getMessage();
      return e.getClass().getSimpleName() + (message == null || message.isBlank() ? "" : ": " + message);
   }
}
