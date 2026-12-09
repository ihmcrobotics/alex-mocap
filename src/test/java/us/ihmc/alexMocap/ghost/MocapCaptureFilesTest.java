package us.ihmc.alexMocap.ghost;

import us.ihmc.alexMocap.AlexMocapMeasureSigma;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import us.ihmc.alexMocap.core.MarkerId;
import us.ihmc.alexMocap.core.MocapFrame;
import us.ihmc.alexMocap.mocap.MarkerLabeling;
import us.ihmc.alexMocap.mocap.MarkerLabelingIO;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.attribute.FileTime;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Picking the capture a zero-argument entry point acts on, and measuring σ from it.
 * <p>
 * "Which files" cannot be an argument in a lab that runs from green arrows, so it has to be
 * inferred, and an inference that picks the wrong capture is worse than a flag. These pin the two
 * rules: the newest pair wins, and a mocap log with no encoder log beside it is not a capture at all.
 * </p>
 */
public class MocapCaptureFilesTest
{
   private static final List<String> MARKER_NAMES = List.of("PELVIS_M0", "PELVIS_M1", "PELVIS_M2", "PELVIS_M3");

   private final List<String> setProperties = new ArrayList<>();

   @AfterEach
   public void clearProperties()
   {
      for (String property : setProperties)
         System.clearProperty(property);

      setProperties.clear();
   }

   @Test
   public void testTheNewestCaptureWinsBecauseItIsTheOneYouJustRecorded(@TempDir Path directory) throws IOException
   {
      writeCapture(directory, "morning", 4, 1_000_000L);
      writeCapture(directory, "afternoon", 4, 9_000_000L);

      Path newest = MocapCaptureFiles.newestMocapLog(configuration(directory));

      assertNotNull(newest);
      assertEquals("afternoon" + MocapCaptureFiles.MOCAP_SUFFIX, newest.getFileName().toString());
   }

   @Test
   public void testAnUnpairedMocapLogIsNotACapture(@TempDir Path directory) throws IOException
   {
      writeCapture(directory, "killed", 4, 1_000_000L);
      Files.delete(directory.resolve("killed" + MocapCaptureFiles.ENCODER_SUFFIX));

      // The encoder half is only written on stop, so an unpaired mocap log means the run was killed.
      // Calibrating from it would pair its rows against whatever else was lying about.
      assertNull(MocapCaptureFiles.encoderLogFor(directory.resolve("killed" + MocapCaptureFiles.MOCAP_SUFFIX)));
   }

   @Test
   public void testANamedCaptureOverridesTheNewest(@TempDir Path directory) throws IOException
   {
      writeCapture(directory, "poses", 4, 1_000_000L);
      writeCapture(directory, "static", 4, 9_000_000L);

      String property = MocapGhostConfiguration.PROPERTY_PREFIX + "captureName";
      System.setProperty(property, "poses");
      setProperties.add(property);

      assertEquals("poses" + MocapCaptureFiles.MOCAP_SUFFIX, MocapCaptureFiles.newestMocapLog(configuration(directory)).getFileName().toString());
   }

   @Test
   public void testAnEmptyDirectoryYieldsNullRatherThanThrowing(@TempDir Path directory) throws IOException
   {
      assertNull(MocapCaptureFiles.newestMocapLog(configuration(directory)));
   }

   @Test
   public void testSigmaComesBackAsTheNoiseThatWasPlantedInAStaticCapture(@TempDir Path directory) throws Exception
   {
      // A still robot plus known Gaussian noise. The measurement has to recover the noise, because
      // every refusal threshold downstream is expressed as a multiple of it -- and it must report
      // the WORST axis, since sizing thresholds off the best-behaved marker registers against the
      // worst one anyway.
      double plantedSigma = 0.0004;

      writeStaticCapture(directory, "static", 4000, plantedSigma, 20260811L);

      double measured = AlexMocapMeasureSigma.report(directory.resolve("static" + MocapCaptureFiles.MOCAP_SUFFIX));

      // 4000 frames of 12 independent axes: the sample standard deviation is within about 2 % of
      // the population value, and the reported figure is the worst of the twelve, so it sits a
      // little above the planted one by construction.
      assertTrue(measured > 0.9 * plantedSigma, "measured " + measured + " against planted " + plantedSigma);
      assertTrue(measured < 1.15 * plantedSigma, "measured " + measured + " against planted " + plantedSigma);
   }

   // ---------------------------------------------------------------------------------------------

   private static MocapGhostConfiguration configuration(Path directory) throws IOException
   {
      Map<Integer, String> motiveIdToName = new LinkedHashMap<>();

      for (int i = 0; i < MARKER_NAMES.size(); i++)
         motiveIdToName.put(1001 + i, MARKER_NAMES.get(i));

      MarkerLabelingIO.write(directory.resolve("session.labels"), MarkerLabeling.fromNames(motiveIdToName));

      Path configPath = directory.resolve("ghost.json");
      Files.writeString(configPath, "{\n  \"formatVersion\": 1,\n  \"labeling\": \"session.labels\"\n}\n");

      return MocapGhostConfiguration.load(configPath);
   }

   private static void writeCapture(Path directory, String name, int rows, long modifiedMillis) throws IOException
   {
      List<MarkerId> markers = MarkerId.createDenseSet(MARKER_NAMES);

      try (MocapCaptureRecorder recorder = new MocapCaptureRecorder(directory.resolve(name + MocapCaptureFiles.MOCAP_SUFFIX),
                                                                    directory.resolve(name + MocapCaptureFiles.ENCODER_SUFFIX),
                                                                    markers,
                                                                    List.of("A", "B"),
                                                                    MocapCaptureRecorder.Mode.POSE))
      {
         for (int row = 0; row < rows; row++)
         {
            MocapFrame frame = new MocapFrame(markers);
            frame.setTimestampNanoseconds(1_000_000L * (row + 1));

            for (int i = 0; i < markers.size(); i++)
               frame.get(i).setVisible(0.001 * row, 0.1 * i, 0.9);

            recorder.record(frame, new double[] {0.01 * row, 0.02 * row}, 1_000_000L * (row + 1));
         }
      }

      Files.setLastModifiedTime(directory.resolve(name + MocapCaptureFiles.MOCAP_SUFFIX), FileTime.fromMillis(modifiedMillis));
   }

   private static void writeStaticCapture(Path directory, String name, int rows, double sigma, long seed) throws IOException
   {
      List<MarkerId> markers = MarkerId.createDenseSet(MARKER_NAMES);
      Random random = new Random(seed);

      try (MocapCaptureRecorder recorder = new MocapCaptureRecorder(directory.resolve(name + MocapCaptureFiles.MOCAP_SUFFIX),
                                                                    directory.resolve(name + MocapCaptureFiles.ENCODER_SUFFIX),
                                                                    markers,
                                                                    List.of("A", "B"),
                                                                    MocapCaptureRecorder.Mode.CONTINUOUS))
      {
         for (int row = 0; row < rows; row++)
         {
            MocapFrame frame = new MocapFrame(markers);
            frame.setTimestampNanoseconds(1_000_000L * (row + 1));

            for (int i = 0; i < markers.size(); i++)
            {
               frame.get(i).setVisible(0.05 * i + sigma * random.nextGaussian(),
                                       0.10 * i + sigma * random.nextGaussian(),
                                       0.90 + sigma * random.nextGaussian());
            }

            recorder.record(frame, new double[] {0.0, 0.0}, 1_000_000L * (row + 1));
         }
      }
   }
}
