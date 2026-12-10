package us.ihmc.alexMocap.ghost;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import us.ihmc.alexMocap.core.CalibrationResult;
import us.ihmc.alexMocap.core.CalibrationResultIO;
import us.ihmc.alexMocap.core.ClusterLayout;
import us.ihmc.alexMocap.core.MarkerId;
import us.ihmc.alexMocap.frames.TiltMeasurement;
import us.ihmc.alexMocap.mocap.MarkerLabeling;
import us.ihmc.alexMocap.mocap.MarkerLabelingIO;
import us.ihmc.euclid.tuple3D.Point3D;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The configuration, whose only hard rule is that it never throws.
 * <p>
 * Every one of these loads runs, in production, inside a JavaFX session-changed callback in a
 * visualizer an operator is using to bring up a robot. A thrown exception there costs them their
 * startup panel. So each failure case below asserts two things: that the reason is specific enough
 * to act on, and that getting it did not require a {@code catch}.
 * </p>
 */
public class MocapGhostConfigurationTest
{
   private static final List<String> MARKER_NAMES = List.of("PELVIS_M0", "PELVIS_M1", "PELVIS_M2", "PELVIS_M3");

   private final List<String> setProperties = new ArrayList<>();

   @AfterEach
   public void clearProperties()
   {
      // System properties are process-wide. Leaving one set turns the next test in the same JVM
      // into a different test, and the pair passes in isolation and fails in a batch.
      for (String property : setProperties)
         System.clearProperty(property);

      setProperties.clear();
   }

   private void setProperty(String suffix, String value)
   {
      String name = MocapGhostConfiguration.PROPERTY_PREFIX + suffix;
      System.setProperty(name, value);
      setProperties.add(name);
   }

   // ---------------------------------------------------------------------------------------------
   // Disabled is a value
   // ---------------------------------------------------------------------------------------------

   @Test
   public void testAnAbsentFileDisablesTheGhostAndNamesThePath(@TempDir Path directory)
   {
      Path missing = directory.resolve("nothing-here.json");

      MocapGhostConfiguration configuration = MocapGhostConfiguration.load(missing);

      assertFalse(configuration.isEnabled());
      assertTrue(configuration.disabledReason().contains(missing.toString()),
                 "the reason must name the path that was looked at, or the operator has to guess: " + configuration.disabledReason());
      assertNull(configuration.calibration());
   }

   @Test
   public void testUnparseableJsonDisablesRatherThanThrows(@TempDir Path directory) throws IOException
   {
      Path configPath = directory.resolve("broken.json");
      Files.writeString(configPath, "{ this is not json");

      MocapGhostConfiguration configuration = MocapGhostConfiguration.load(configPath);

      assertFalse(configuration.isEnabled());
      assertNotNull(configuration.disabledReason());
   }

   @Test
   public void testAFutureFormatVersionDisablesWithBothVersionsNamed(@TempDir Path directory) throws IOException
   {
      Path configPath = directory.resolve("future.json");
      Files.writeString(configPath, "{\"formatVersion\": 99}");

      MocapGhostConfiguration configuration = MocapGhostConfiguration.load(configPath);

      assertFalse(configuration.isEnabled());
      assertTrue(configuration.disabledReason().contains("99"), configuration.disabledReason());
      assertTrue(configuration.disabledReason().contains(String.valueOf(MocapGhostConfiguration.FORMAT_VERSION)), configuration.disabledReason());
   }

   @Test
   public void testAMissingCalibrationFileDisablesAndNamesIt(@TempDir Path directory) throws IOException
   {
      writeLabeling(directory.resolve("session.labels"));

      Path configPath = directory.resolve("ghost.json");
      Files.writeString(configPath, """
            {
              "formatVersion": 1,
              "calibration": "gone.json",
              "labeling": "session.labels"
            }
            """);

      MocapGhostConfiguration configuration = MocapGhostConfiguration.load(configPath);

      assertFalse(configuration.isEnabled());
      assertTrue(configuration.disabledReason().contains("gone.json"), configuration.disabledReason());
   }

   @Test
   public void testAPartiallySolvedCalibrationDisables(@TempDir Path directory) throws IOException
   {
      writeLabeling(directory.resolve("session.labels"));

      // One marker left unobserved: the cluster cannot be registered against, so a ghost built on
      // it is posed from a layout that does not exist.
      CalibrationResult calibration = calibration(MARKER_NAMES.size() - 1);
      CalibrationResultIO.write(directory.resolve("session.json"), calibration);

      Path configPath = writeConfig(directory, "");

      MocapGhostConfiguration configuration = MocapGhostConfiguration.load(configPath);

      assertFalse(configuration.isEnabled());
      assertTrue(configuration.disabledReason().contains("not fully solved"), configuration.disabledReason());
   }

   // ---------------------------------------------------------------------------------------------
   // The happy path
   // ---------------------------------------------------------------------------------------------

   @Test
   public void testAWellFormedFileLoadsEverythingItPointsAt(@TempDir Path directory) throws IOException
   {
      writeLabeling(directory.resolve("session.labels"));
      CalibrationResultIO.write(directory.resolve("session.json"), calibration(MARKER_NAMES.size()));

      Path configPath = writeConfig(directory, """
              "topic": "some_other_topic",
              "staleTimeoutSeconds": 0.25,
              "contact": {"mode": "PINNED", "loadThreshold": 0.2, "dwellTicks": 7},
              "estimator": {"sigma2Fraction": 0.4, "minimumVisibleMarkers": 4},
              "floor": {"halfExtentMetres": 2.0, "spacingMetres": 0.25, "draw": false},
              "worldTilt": {"method": "PRECISION_LEVEL", "aboutXDegrees": 0.041, "aboutYDegrees": -0.012,
                            "note": "Starrett 98 on the gantry base plate"},
            """);

      MocapGhostConfiguration configuration = MocapGhostConfiguration.load(configPath);

      assertTrue(configuration.isEnabled(), String.valueOf(configuration.disabledReason()));

      assertEquals("some_other_topic", configuration.topicName());
      assertEquals(0.25, configuration.staleTimeoutSeconds(), 0.0);

      assertEquals(MocapGhostPipeline.PinMode.PINNED, configuration.contact().initialMode());
      assertEquals(0.2, configuration.contact().loadThreshold(), 0.0);
      assertEquals(7, configuration.contact().dwellTicks());

      assertEquals(0.4, configuration.estimator().sigma2Fraction(), 0.0);
      assertEquals(4, configuration.estimator().minimumVisibleMarkers());

      assertEquals(2.0, configuration.floor().halfExtentMetres(), 0.0);
      assertEquals(0.25, configuration.floor().spacingMetres(), 0.0);
      assertFalse(configuration.floor().draw());

      assertEquals(MARKER_NAMES.size(), configuration.labeling().getLabelledCount());
      assertEquals(List.of("PELVIS_LINK"), configuration.calibration().getLinkNames());

      assertTrue(configuration.isWorldTiltMeasured());
      assertEquals(TiltMeasurement.Method.PRECISION_LEVEL, configuration.worldTilt().getMethod());

      // 0.041° about x and -0.012° about y compose to 0.04272°; the magnitude is what everything
      // downstream quotes, so pin it rather than the components.
      assertEquals(0.04272, Math.toDegrees(configuration.worldTilt().getTiltMagnitude()), 1.0e-4);
   }

   @Test
   public void testRelativePathsResolveAgainstTheConfigFileNotTheWorkingDirectory(@TempDir Path directory) throws IOException
   {
      Path nested = Files.createDirectories(directory.resolve("capture-2026-08-11"));

      writeLabeling(nested.resolve("session.labels"));
      CalibrationResultIO.write(nested.resolve("session.json"), calibration(MARKER_NAMES.size()));

      Path configPath = writeConfig(nested, "");

      // Gradle forks a JavaExec in a directory nobody chose. A path relative to the config file is
      // the only one that means the same thing from a terminal, from IntelliJ and from a service.
      MocapGhostConfiguration configuration = MocapGhostConfiguration.load(configPath);

      assertTrue(configuration.isEnabled(), String.valueOf(configuration.disabledReason()));
      assertEquals(nested.resolve("session.json"), configuration.calibrationPath());
   }

   // ---------------------------------------------------------------------------------------------
   // The tilt, which is measured or explicitly not
   // ---------------------------------------------------------------------------------------------

   @Test
   public void testAnAbsentTiltIsAssumedLevelAndSaysSoInTheNote(@TempDir Path directory) throws IOException
   {
      writeLabeling(directory.resolve("session.labels"));
      CalibrationResultIO.write(directory.resolve("session.json"), calibration(MARKER_NAMES.size()));

      Path configPath = writeConfig(directory, "");

      MocapGhostConfiguration configuration = MocapGhostConfiguration.load(configPath);

      assertTrue(configuration.isEnabled(), String.valueOf(configuration.disabledReason()));

      assertFalse(configuration.isWorldTiltMeasured(), "no worldTilt in the file must not read as a measured level floor");
      assertEquals(TiltMeasurement.Method.ASSUMED_LEVEL, configuration.worldTilt().getMethod());

      assertTrue(configuration.worldTilt().getNote().contains(configPath.toString()),
                 "the note must name the file the assumption came from: " + configuration.worldTilt().getNote());

      assertFalse(configuration.warnings().isEmpty(), "an unmeasured floor has to produce a warning, or the pane has nothing to raise");
   }

   @Test
   public void testTheTiltIsDeliberatelyNotOverridableFromTheCommandLine(@TempDir Path directory) throws IOException
   {
      writeLabeling(directory.resolve("session.labels"));
      CalibrationResultIO.write(directory.resolve("session.json"), calibration(MARKER_NAMES.size()));

      Path configPath = writeConfig(directory, "");

      // A tilt is a measured session constant that travels with the calibration. A flag invites
      // typing a plausible number, which is the exact failure FRAMEWORK.md section 11 exists to
      // prevent -- so these must do nothing at all.
      setProperty("worldTilt.aboutXDegrees", "1.5");
      setProperty("worldTilt.method", "PRECISION_LEVEL");

      MocapGhostConfiguration configuration = MocapGhostConfiguration.load(configPath);

      assertFalse(configuration.isWorldTiltMeasured(), "-D must not be able to turn an unmeasured floor into a measured one");
      assertEquals(0.0, configuration.worldTilt().getTiltMagnitude(), 1.0e-12);
   }

   // ---------------------------------------------------------------------------------------------
   // -D overrides
   // ---------------------------------------------------------------------------------------------

   @Test
   public void testSystemPropertiesBeatTheFile(@TempDir Path directory) throws IOException
   {
      writeLabeling(directory.resolve("session.labels"));
      CalibrationResultIO.write(directory.resolve("session.json"), calibration(MARKER_NAMES.size()));

      Path configPath = writeConfig(directory, """
              "topic": "from_the_file",
              "staleTimeoutSeconds": 0.5,
              "contact": {"mode": "AUTO", "dwellTicks": 20},
            """);

      setProperty("topic", "from_the_command_line");
      setProperty("staleTimeoutSeconds", "0.125");
      setProperty("contact.dwellTicks", "3");
      setProperty("contact.mode", "FREE");

      MocapGhostConfiguration configuration = MocapGhostConfiguration.load(configPath);

      assertTrue(configuration.isEnabled(), String.valueOf(configuration.disabledReason()));
      assertEquals("from_the_command_line", configuration.topicName());
      assertEquals(0.125, configuration.staleTimeoutSeconds(), 0.0);
      assertEquals(3, configuration.contact().dwellTicks());
      assertEquals(MocapGhostPipeline.PinMode.FREE, configuration.contact().initialMode());
   }

   @Test
   public void testAnUnparseableOverrideFallsBackRatherThanDisabling(@TempDir Path directory) throws IOException
   {
      writeLabeling(directory.resolve("session.labels"));
      CalibrationResultIO.write(directory.resolve("session.json"), calibration(MARKER_NAMES.size()));

      Path configPath = writeConfig(directory, "\"staleTimeoutSeconds\": 0.5,\n");

      setProperty("staleTimeoutSeconds", "half a second");

      MocapGhostConfiguration configuration = MocapGhostConfiguration.load(configPath);

      assertTrue(configuration.isEnabled(), "a typo in one -D must not cost the whole ghost");
      assertEquals(0.5, configuration.staleTimeoutSeconds(), 0.0);
   }

   @Test
   public void testTheDefaultConfigPathFollowsItsOwnProperty()
   {
      Path expected = Path.of("/somewhere/else/ghost.json");

      System.setProperty(MocapGhostConfiguration.CONFIG_PATH_PROPERTY, expected.toString());
      setProperties.add(MocapGhostConfiguration.CONFIG_PATH_PROPERTY);

      assertEquals(expected, MocapGhostConfiguration.defaultConfigPath());
   }

   // ---------------------------------------------------------------------------------------------
   // Topic and domain: the two fields that decide whether anything arrives at all
   // ---------------------------------------------------------------------------------------------

   @Test
   public void testTheDomainDefaultsToWhateverJros2PropertiesSaysRatherThanToZero(@TempDir Path directory) throws IOException
   {
      writeLabeling(directory.resolve("session.labels"));
      CalibrationResultIO.write(directory.resolve("session.json"), calibration(MARKER_NAMES.size()));

      MocapGhostConfiguration configuration = MocapGhostConfiguration.load(writeConfig(directory, ""));

      // NOT 0. A machine's jros2.properties is the one place its domain is written down, and this
      // one is on 42. A ghost that silently defaulted to ROS 2's own 0 would be on a different
      // domain from everything else the same operator is running, with no error anywhere.
      assertEquals(AlexMocapROS2API.DOMAIN_ID_FROM_JROS2_PROPERTIES, configuration.domainId());
   }

   @Test
   public void testTheDomainCanBeSetFromTheFileAndOverriddenFromTheCommandLine(@TempDir Path directory) throws IOException
   {
      writeLabeling(directory.resolve("session.labels"));
      CalibrationResultIO.write(directory.resolve("session.json"), calibration(MARKER_NAMES.size()));

      Path configPath = writeConfig(directory, "\"domainId\": 42,\n");

      assertEquals(42, MocapGhostConfiguration.load(configPath).domainId());

      setProperty("domainId", "7");

      assertEquals(7, MocapGhostConfiguration.load(configPath).domainId());
   }

   @Test
   public void testTheTopicNameActuallyReachesTheSubscription()
   {
      // The field existed and was displayed in the pane before it was ever used, which is worse than
      // not having it: a configuration that reports a topic it is not subscribed to sends you to
      // look at the publisher.
      assertEquals("/some_other_topic", AlexMocapROS2API.topic("some_other_topic").getName());
      assertEquals(AlexMocapROS2API.MOCAP_MARKERS_TOPIC.getName(), AlexMocapROS2API.topic(null).getName());
      assertEquals(AlexMocapROS2API.MOCAP_MARKERS_TOPIC.getName(), AlexMocapROS2API.topic("  ").getName());
   }

   // ---------------------------------------------------------------------------------------------
   // Environment variables, so an IDE needs no run configuration
   // ---------------------------------------------------------------------------------------------

   @Test
   public void testEveryOverrideHasAMechanicalEnvironmentVariableName()
   {
      // Mechanical rather than a hand-written table, so the two spellings cannot drift apart.
      assertEquals("ALEX_MOCAP_GHOST_CONFIG", MocapGhostConfiguration.environmentVariableName("config"));
      assertEquals("ALEX_MOCAP_GHOST_TOPIC", MocapGhostConfiguration.environmentVariableName("topic"));
      assertEquals("ALEX_MOCAP_GHOST_DOMAIN_ID", MocapGhostConfiguration.environmentVariableName("domainId"));
      assertEquals("ALEX_MOCAP_GHOST_CONTACT_DWELL_TICKS", MocapGhostConfiguration.environmentVariableName("contact.dwellTicks"));
      assertEquals("ALEX_MOCAP_GHOST_STALE_TIMEOUT_SECONDS", MocapGhostConfiguration.environmentVariableName("staleTimeoutSeconds"));
      assertEquals("ALEX_MOCAP_GHOST_CAPTURE_DIRECTORY", MocapGhostConfiguration.environmentVariableName("captureDirectory"));
   }

   @Test
   public void testTheSystemPropertyStillWinsOverTheEnvironment(@TempDir Path directory) throws IOException
   {
      writeLabeling(directory.resolve("session.labels"));
      CalibrationResultIO.write(directory.resolve("session.json"), calibration(MARKER_NAMES.size()));

      // The environment cannot be set from inside a JVM, so this pins the half that can be: a -D
      // always beats whatever the shell exported, which is what makes a one-off override possible
      // on a machine whose profile already sets the variable.
      setProperty("topic", "from_the_command_line");

      assertEquals("from_the_command_line", MocapGhostConfiguration.load(writeConfig(directory, "\"topic\": \"from_the_file\",\n")).topicName());
   }

   @Test
   public void testCapturesLandBesideTheConfigurationRatherThanInTheWorkingDirectory(@TempDir Path directory) throws IOException
   {
      writeLabeling(directory.resolve("session.labels"));
      CalibrationResultIO.write(directory.resolve("session.json"), calibration(MARKER_NAMES.size()));

      // Gradle forks a JavaExec somewhere nobody chose and an IDE uses the module root. A capture
      // you cannot find afterwards is a capture you take again, and robot time is the expensive part.
      assertEquals(directory, MocapGhostConfiguration.load(writeConfig(directory, "")).captureDirectory());

      setProperty("captureDirectory", directory.resolve("elsewhere").toString());

      assertEquals(directory.resolve("elsewhere"), MocapGhostConfiguration.load(writeConfig(directory, "")).captureDirectory());
   }

   @Test
   public void testACaptureOnlyConfigurationLoadsWithoutACalibration(@TempDir Path directory) throws IOException
   {
      writeLabeling(directory.resolve("session.labels"));

      Path configPath = directory.resolve("captureOnly.json");
      Files.writeString(configPath, "{\n  \"formatVersion\": 1,\n  \"labeling\": \"session.labels\"\n}\n");

      MocapGhostConfiguration configuration = MocapGhostConfiguration.load(configPath);

      // The distinction the whole first day of a bringup rests on: nothing can be drawn, everything
      // can be recorded.
      assertFalse(configuration.isEnabled());
      assertTrue(configuration.canRecordCaptures());
      assertNull(configuration.calibration());
      assertNotNull(configuration.labeling());
      assertTrue(configuration.disabledReason().contains("capture only"), configuration.disabledReason());
   }

   @Test
   public void testAcceptingModelSolvedMarkersWarns(@TempDir Path directory) throws IOException
   {
      writeLabeling(directory.resolve("session.labels"));
      CalibrationResultIO.write(directory.resolve("session.json"), calibration(MARKER_NAMES.size()));

      Path configPath = writeConfig(directory, "\"markerAcceptance\": {\"acceptModelSolved\": true},\n");

      MocapGhostConfiguration configuration = MocapGhostConfiguration.load(configPath);

      assertTrue(configuration.markerAcceptance().acceptModelSolved());
      assertTrue(configuration.warnings().stream().anyMatch(warning -> warning.contains("MODEL_SOLVED")),
                 "registering against Motive's own solved layout is exactly what this calibration replaces; it cannot be silent");
   }

   @Test
   public void testTheDefaultRefusesEverythingMotiveSolvedForItself(@TempDir Path directory) throws IOException
   {
      writeLabeling(directory.resolve("session.labels"));
      CalibrationResultIO.write(directory.resolve("session.json"), calibration(MARKER_NAMES.size()));

      MocapGhostConfiguration configuration = MocapGhostConfiguration.load(writeConfig(directory, ""));

      assertFalse(configuration.markerAcceptance().acceptModelSolved());
      assertFalse(configuration.markerAcceptance().acceptPointCloudSolved());
   }

   // ---------------------------------------------------------------------------------------------
   // Fixtures
   // ---------------------------------------------------------------------------------------------

   private static Path writeConfig(Path directory, String extraFields) throws IOException
   {
      Path configPath = directory.resolve("ghost.json");

      Files.writeString(configPath, """
            {
              "formatVersion": 1,
              "calibration": "session.json",
              "labeling": "session.labels",
            """ + extraFields + """
              "centerOfMass": false
            }
            """);

      return configPath;
   }

   private static void writeLabeling(Path file) throws IOException
   {
      Map<Integer, String> motiveIdToName = new LinkedHashMap<>();

      for (int i = 0; i < MARKER_NAMES.size(); i++)
         motiveIdToName.put(1001 + i, MARKER_NAMES.get(i));

      MarkerLabelingIO.write(file, MarkerLabeling.fromNames(motiveIdToName));
   }

   /** A four-marker pelvis cluster, with {@code solvedMarkerCount} of them actually solved. */
   private static CalibrationResult calibration(int solvedMarkerCount)
   {
      List<MarkerId> markers = MarkerId.createDenseSet(MARKER_NAMES);

      ClusterLayout layout = new ClusterLayout("PELVIS_LINK", markers);

      // A non-degenerate square, 60 mm on a side. Not collinear, so LinkPoseEstimator's constructor
      // would accept it -- these numbers only have to be a layout, not a plausible one.
      double[][] positions = {{0.03, 0.03, 0.0}, {-0.03, 0.03, 0.0}, {-0.03, -0.03, 0.0}, {0.03, -0.03, 0.01}};

      for (int i = 0; i < markers.size(); i++)
      {
         if (i < solvedMarkerCount)
            layout.setPositionInLinkFrame(i, new Point3D(positions[i][0], positions[i][1], positions[i][2]), 250);
         else
            layout.setNotObserved(i);
      }

      CalibrationResult calibration = new CalibrationResult();
      calibration.addLayout(layout);

      return calibration;
   }
}
