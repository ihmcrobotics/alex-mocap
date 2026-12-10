package us.ihmc.alexMocap;

import us.ihmc.alexMocap.ghost.MocapCaptureFiles;
import us.ihmc.alexMocap.ghost.MocapGhostConfiguration;


import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

/**
 * Runs the A' calibration from the ghost configuration. Green-arrow it; no arguments.
 *
 * <h2>Why this exists rather than the CLI</h2>
 * <p>
 * {@code CalibrationRunner} is a good command-line tool and this lab does not use command lines. It
 * also needs seven flags, four of which are paths that are already written down in the ghost
 * configuration -- so typing them again is not just inconvenient, it is a second place for the URDF
 * or the marker set to disagree with what the ghost will later be drawn from. This assembles the
 * arguments from the configuration and calls {@code CalibrationRunner.run} in process.
 * </p>
 *
 * <h2>G1 is a separate entry point, on purpose</h2>
 * <p>
 * {@code RigidityGate} needs >=100 co-visible frames per marker pair, and a calibration capture set
 * is 30-50 poses -- so G1 run here would report every pair NOT_EVALUATED and block on a verdict it
 * never reached. It belongs on a CONTINUOUS capture with the legs moving. See
 * {@link AlexMocapRigidityGate}, and run it first: a cluster moving on its mount produces a
 * converged, confident, wrong layout that nothing downstream detects.
 * </p>
 *
 * <h2>What it reads</h2>
 * <ul>
 * <li>the newest capture pair in the capture directory, or {@code captureName} if set;</li>
 * <li>{@code "urdf"} and {@code "sigmaMetres"} from the configuration -- both are only needed here,
 * so their absence is reported with the key that is missing rather than guessed at;</li>
 * <li>{@code "worldTilt"}, if it was measured.</li>
 * </ul>
 * <p>
 * It writes {@code calibration.json} beside the configuration and tells you the one line to add.
 * </p>
 */
public class AlexMocapCalibration
{
   public static void main(String[] args) throws Exception
   {
      MocapGhostConfiguration configuration = MocapGhostConfiguration.load();

      System.out.println("=".repeat(78));
      System.out.println("Alex mocap calibration  --  A'");
      System.out.println("=".repeat(78));
      System.out.println("config  " + configuration.configPath());

      if (!configuration.canRecordCaptures())
      {
         System.err.println("error: " + configuration.disabledReason());
         return;
      }

      Path mocapLog = MocapCaptureFiles.newestMocapLog(configuration);

      if (mocapLog == null)
      {
         System.err.println("error: no *.mocap.csv in " + configuration.captureDirectory()
                            + ". Record a capture set from the visualizer's Mocap Ghost pane first: \"Capture pose\" once per robot"
                            + " configuration, 30 or more, then stop.");
         return;
      }

      Path encoderLog = MocapCaptureFiles.encoderLogFor(mocapLog);

      if (encoderLog == null)
      {
         // The encoder half is only written when a recording is STOPPED. An unpaired mocap log is
         // the signature of a run that was killed, and there is nothing to pair its rows against.
         System.err.println("error: " + mocapLog + " has no matching .encoders.csv. The encoder log is only written when you press stop, "
                            + "so this capture was killed rather than stopped. It cannot be calibrated from.");
         return;
      }

      if (configuration.urdfPath() == null)
      {
         System.err.println("error: no \"urdf\" in " + configuration.configPath()
                            + ". The calibration solves the marker layout against a specific URDF, and it must be the one the robot is"
                            + " actually running -- provenance records its sha256 so a later mismatch is visible.");
         return;
      }

      if (!configuration.hasMeasuredSigma())
      {
         System.err.println("error: no \"sigmaMetres\" in " + configuration.configPath()
                            + ". There is no default on purpose (FRAMEWORK.md 20.1): Motive's wand residual is a lab-wide average, not the"
                            + " per-axis noise at the gantry. Run AlexMocapMeasureSigma on a static capture and paste what it prints.");
         return;
      }

      System.out.println("capture " + mocapLog);
      System.out.println("        " + encoderLog);
      System.out.println("urdf    " + configuration.urdfPath());
      System.out.printf("sigma   %.6f m (%.3f mm)%n", configuration.sigmaMetres(), 1000.0 * configuration.sigmaMetres());
      System.out.println("tilt    " + configuration.worldTilt());
      System.out.println();

      // G1 is NOT run here, and that is deliberate rather than an omission.
      //
      // RigidityGate needs at least 100 co-visible frames per marker pair before it will judge one.
      // A calibration capture set is 30-50 POSE rows, so every pair comes back NOT_EVALUATED and the
      // gate reports INCOMPLETE -- which is correctly "not a pass", and which would deadlock this
      // tool if it were treated as a failure. G1 wants a CONTINUOUS capture with the legs moving,
      // which is a different recording entirely, so it gets its own entry point that takes the right
      // input. See AlexMocapRigidityGate.
      System.out.println("-".repeat(78));
      System.out.println("G1 is not run here -- it needs a CONTINUOUS capture with the legs moving (>=100 co-visible");
      System.out.println("frames per pair), not a pose set. Run AlexMocapRigidityGate on one, and do it BEFORE");
      System.out.println("trusting anything below: a cluster moving on its mount produces a converged, confident,");
      System.out.println("wrong layout that no gate downstream detects.");
      System.out.println();

      // --- then A' --------------------------------------------------------------------------
      Path output = configuration.configPath().resolveSibling("calibration.json");

      List<String> arguments = new ArrayList<>(List.of("--calibrate",
                                                       "--input",
                                                       mocapLog.toString(),
                                                       "--encoders",
                                                       encoderLog.toString(),
                                                       "--urdf",
                                                       configuration.urdfPath().toString(),
                                                       "--sigma",
                                                       Double.toString(configuration.sigmaMetres()),
                                                       "--output",
                                                       output.toString()));

      if (configuration.isWorldTiltMeasured())
      {
         // CalibrationRunner takes a scalar and records it as PRECISION_LEVEL regardless of how it
         // was measured -- a known discrepancy in alex-mocap. The magnitude is right; the method
         // travels in the note instead, which is the only place it survives.
         arguments.add("--world-tilt");
         arguments.add(Double.toString(Math.toDegrees(configuration.worldTilt().getTiltMagnitude())));
         arguments.add("--note");
         arguments.add(configuration.worldTilt().getMethod() + ": " + configuration.worldTilt().getNote());
      }

      System.out.println();
      System.out.println("-".repeat(78));
      System.out.println("A' calibration");
      System.out.println("-".repeat(78));

      int calibrateExit = CalibrationRunner.run(arguments.toArray(new String[0]), System.out, System.err);

      System.out.println();

      boolean written = java.nio.file.Files.isRegularFile(output);

      if (calibrateExit != 0)
      {
         System.out.println("=".repeat(78));
         System.out.println("A gate did not pass. " + (written ? "The calibration WAS still written to " + output + "." : "Nothing was written."));
         System.out.println();
         System.out.println("Before assuming the layout is bad, read the G2 table above. If most markers FAIL with");
         System.out.println("\"indicts nothing -- isotropic, consistent with mocap noise; A' is sufficient\", that is the");
         System.out.println("KNOWN open limitation in alex-mocap: G2's expected-spread model does not account for a");
         System.out.println("cluster with a large radius and a long lever arm to the gauge, which is exactly what");
         System.out.println("scattered (taped-on) markers produce. Measured previously: G2 failing on 21 of 28 markers");
         System.out.println("while the layout was still recovered to about 1 mm.");
         System.out.println();
         System.out.println("What WOULD be real: G2 entries that indict a specific joint or branch, or a large");
         System.out.println("finalObjective, or isFullySolved() false. Those mean the layout itself is wrong.");
         System.out.println();
         System.out.println("The honest summary: G2 cannot currently judge a scattered marker set. Use the calibration,");
         System.out.println("and treat the ghost's own numbers -- ghostMocapMinusRobotMagnitude and");
         System.out.println("ghostRefusedClusterCount -- as the thing that tells you whether it is any good.");
         System.out.println("=".repeat(78));

         if (!written)
            return;
      }

      System.out.println("=".repeat(78));
      System.out.println("Wrote " + output);
      System.out.println();
      System.out.println("Add this line to " + configuration.configPath() + " and restart the visualizer:");
      System.out.println("    \"calibration\": \"" + output.getFileName() + "\",");
      System.out.println();
      System.out.println("The pane will go from CAPTURE ONLY to a drawn ghost. The first number to read is");
      System.out.println("ghostMocapMinusRobotMagnitude, and the first surprise is usually that the Motive world");
      System.out.println("origin is not the estimator's -- ghostReleaseJump measures exactly that.");
      System.out.println("=".repeat(78));
   }
}
