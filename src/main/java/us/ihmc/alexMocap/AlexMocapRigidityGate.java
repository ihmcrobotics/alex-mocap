package us.ihmc.alexMocap;

import us.ihmc.alexMocap.ghost.MocapCaptureFiles;
import us.ihmc.alexMocap.ghost.MocapGhostConfiguration;


import java.nio.file.Path;

/**
 * Runs G1 rigidity on a continuous capture. Green-arrow it; no arguments.
 *
 * <h2>Why this is separate from {@link AlexMocapCalibration}</h2>
 * <p>
 * The two gates want different recordings, and running G1 on the wrong one looks like a tooling
 * fault rather than a data problem. {@code RigidityGate} needs at least <b>100 co-visible frames per
 * marker pair</b> before it will judge one; a calibration capture set is 30-50 poses, so every pair
 * comes back {@code NOT_EVALUATED} and the gate reports {@code INCOMPLETE} -- correctly "not a
 * pass", and useless as a decision.
 * </p>
 * <p>
 * So this takes a <b>CONTINUOUS</b> capture, and the legs must have <b>moved</b> during it. G1
 * measures how much the distance between two markers on one cluster varies, which is a question
 * about the mount, and a cluster that never accelerated tells you nothing about whether it is
 * bolted on properly. A static recording passes G1 and proves nothing.
 * </p>
 * <p>
 * It needs no robot session and no encoders -- a mocap-only recording is enough.
 * </p>
 */
public class AlexMocapRigidityGate
{
   public static void main(String[] args) throws Exception
   {
      MocapGhostConfiguration configuration = MocapGhostConfiguration.load();

      System.out.println("=".repeat(78));
      System.out.println("G1 rigidity  --  is every cluster actually bolted on?");
      System.out.println("=".repeat(78));

      if (!configuration.canRecordCaptures())
      {
         System.err.println("error: " + configuration.disabledReason());
         return;
      }

      if (!configuration.hasMeasuredSigma())
      {
         System.err.println("error: no \"sigmaMetres\" in " + configuration.configPath()
                            + ". G1's threshold is expressed as a multiple of the marker noise, so it cannot be evaluated without it."
                            + " Run AlexMocapMeasureSigma first.");
         return;
      }

      Path mocapLog = MocapCaptureFiles.newestMocapLog(configuration);

      if (mocapLog == null)
      {
         System.err.println("error: no *.mocap.csv in " + configuration.captureDirectory()
                            + ". Record a CONTINUOUS capture with the legs moving, from the visualizer's Mocap Ghost pane.");
         return;
      }

      System.out.println("capture " + mocapLog);
      System.out.printf("sigma   %.6f m%n", configuration.sigmaMetres());
      System.out.println();

      int exit = CalibrationRunner.run(new String[] {"--gate", "g1", "--input", mocapLog.toString(), "--sigma",
                                                     Double.toString(configuration.sigmaMetres())},
                                       System.out,
                                       System.err);

      System.out.println();

      if (exit == 0)
      {
         System.out.println("G1 PASSED. The mounts are rigid to within the noise. Go and calibrate.");
         return;
      }

      System.out.println("=".repeat(78));
      System.out.println("G1 did not pass. Two different meanings, and the table above says which:");
      System.out.println();
      System.out.println("  Pairs that FAILED      -- a cluster is moving on its mount. Fix it with a screwdriver.");
      System.out.println("                            Calibrating on top of this converges, looks fine, and is wrong.");
      System.out.println("  Pairs NOT_EVALUATED    -- too few co-visible frames. Not a verdict at all. Record a");
      System.out.println("                            LONGER continuous capture, with the legs moving throughout.");
      System.out.println("=".repeat(78));
   }
}
