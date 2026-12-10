package us.ihmc.alexMocap;

import us.ihmc.alexMocap.ghost.MocapCaptureFiles;
import us.ihmc.alexMocap.ghost.MocapCaptureRecorder;
import us.ihmc.alexMocap.ghost.MocapGhostConfiguration;
import us.ihmc.alexMocap.ghost.MocapMarkerArraySubscriber;

import us.ihmc.alexMocap.core.MarkerId;
import us.ihmc.alexMocap.core.MocapFrame;
import us.ihmc.alexMocap.mocap.CsvReplayMocapSource;

import java.nio.file.Path;
import java.util.List;

/**
 * Measures σ from a static capture. Green-arrow it; no arguments.
 *
 * <h2>Why this exists</h2>
 * <p>
 * {@code --sigma} has no default anywhere in this project, deliberately: FRAMEWORK.md §20.1 is
 * explicit that Motive's wand residual is an average over the whole lab and is not a substitute for
 * the per-axis noise where the robot actually stands. That leaves an obligation with no tool behind
 * it -- you cannot calibrate without σ, and nothing computed it. This does.
 * </p>
 *
 * <h2>What it needs</h2>
 * <p>
 * A <b>CONTINUOUS</b> capture with the robot <b>completely still</b>, 60 s or so. Every millimetre
 * the robot actually moves is counted here as camera noise, so a σ measured while something drifted
 * is too large, and every threshold downstream is expressed as a multiple of it -- an inflated σ
 * loosens the whole pipeline silently.
 * </p>
 * <p>
 * It reads the newest {@code *.mocap.csv} in the capture directory unless
 * {@code -Dalex.mocapGhost.captureName} / {@code $ALEX_MOCAP_GHOST_CAPTURE_NAME} names one.
 * </p>
 */
public class AlexMocapMeasureSigma
{
   /** Seconds of static recording when this has to record its own capture. */
   private static final double DEFAULT_RECORD_SECONDS = 60.0;

   public static void main(String[] args) throws Exception
   {
      MocapGhostConfiguration configuration = MocapGhostConfiguration.load();

      if (!configuration.canRecordCaptures())
      {
         System.err.println("error: " + configuration.disabledReason());
         return;
      }

      // Records its own capture unless one is named. At the gantry you want a fresh measurement of
      // the volume as it is right now -- and this needs no robot and no session, because marker
      // noise is a camera question. That is what makes it the one thing that can be done with the
      // robot powered down.
      String named = System.getProperty(MocapGhostConfiguration.PROPERTY_PREFIX + "captureName");

      if (named == null || named.isBlank())
         named = System.getenv(MocapGhostConfiguration.environmentVariableName("captureName"));

      Path mocapFile = named == null || named.isBlank() ? recordStaticCapture(configuration) : MocapCaptureFiles.newestMocapLog(configuration);

      if (mocapFile == null)
      {
         System.err.println("error: no capture to measure from.");
         return;
      }

      System.out.println("=".repeat(78));
      System.out.println("Measuring sigma from " + mocapFile);
      System.out.println("This is only meaningful if the robot was COMPLETELY STILL for this capture.");
      System.out.println("=".repeat(78));

      report(mocapFile);
   }

   /**
    * Records a static mocap-only capture from the live stream.
    * <p>
    * No encoders, so no session and no robot. The robot must be <b>completely still</b>: every
    * millimetre it actually moves is counted here as camera noise, and since every refusal
    * threshold downstream is a multiple of σ, an inflated σ loosens the whole pipeline silently.
    * </p>
    */
   private static Path recordStaticCapture(MocapGhostConfiguration configuration) throws Exception
   {
      double seconds = durationSeconds();
      Path mocapFile = configuration.captureDirectory().resolve("sigma-static" + MocapCaptureFiles.MOCAP_SUFFIX);

      System.out.println("No captureName set, so recording a fresh static capture.");
      System.out.println("THE ROBOT MUST BE COMPLETELY STILL for the next " + (long) seconds + " s.");
      System.out.println("Recording to " + mocapFile);
      System.out.println();

      try (MocapMarkerArraySubscriber subscriber = new MocapMarkerArraySubscriber(configuration.labeling(),
                                                                                  configuration.markerAcceptance().acceptPointCloudSolved(),
                                                                                  configuration.markerAcceptance().acceptModelSolved(),
                                                                                  configuration.topicName(),
                                                                                  configuration.domainId());
           MocapCaptureRecorder recorder = new MocapCaptureRecorder(mocapFile,
                                                                    null,
                                                                    configuration.labeling().getMarkers(),
                                                                    null,
                                                                    MocapCaptureRecorder.Mode.CONTINUOUS))
      {
         MocapFrame frame = subscriber.getSource().createFrame();

         long deadline = System.nanoTime() + (long) (1.0e9 * seconds);
         long lastReport = System.nanoTime();

         while (System.nanoTime() < deadline)
         {
            // Poll faster than Motive publishes. The source keeps only the latest frame and drops
            // the rest by design -- correct for a control loop, wrong for logging, so the poll has
            // to outrun the publisher or the log quietly has holes in it.
            if (subscriber.getSource().read(frame))
               recorder.record(frame, null, System.nanoTime());
            else
               Thread.sleep(1L);

            if (System.nanoTime() - lastReport > 5_000_000_000L)
            {
               lastReport = System.nanoTime();
               System.out.printf("  %5.0f s left, %d rows, %d frames dropped%n",
                                 1.0e-9 * (deadline - System.nanoTime()),
                                 recorder.getRowsWritten(),
                                 subscriber.getSource().getDroppedFrameCount());
            }
         }

         if (recorder.getRowsWritten() == 0)
         {
            System.err.println();
            System.err.println("Nothing arrived. Run AlexMocapStreamCheck -- it separates a wrong domain, a blocked");
            System.err.println("whitelist, a stopped publisher and wrong marker ids, which all look identical from here.");
            return null;
         }

         System.out.println();
         System.out.println(recorder.getRowsWritten() + " rows recorded.");
      }

      return mocapFile;
   }

   private static double durationSeconds()
   {
      String property = System.getProperty(MocapGhostConfiguration.PROPERTY_PREFIX + "sigmaSeconds");

      if (property == null || property.isBlank())
         property = System.getenv(MocapGhostConfiguration.environmentVariableName("sigmaSeconds"));

      try
      {
         return property == null || property.isBlank() ? DEFAULT_RECORD_SECONDS : Double.parseDouble(property.trim());
      }
      catch (NumberFormatException e)
      {
         return DEFAULT_RECORD_SECONDS;
      }
   }

   /** Per-axis standard deviation per marker, and the figure to put in the configuration. */
   public static double report(Path mocapFile) throws Exception
   {
      try (CsvReplayMocapSource source = CsvReplayMocapSource.openWithHeaderMarkerSet(mocapFile))
      {
         List<MarkerId> markers = source.getMarkers();

         int markerCount = markers.size();
         long[] counts = new long[markerCount];
         double[][] sums = new double[markerCount][3];
         double[][] sumsOfSquares = new double[markerCount][3];

         MocapFrame frame = source.createFrame();
         long frames = 0;

         while (!source.isFinished())
         {
            if (!source.read(frame))
               continue;

            frames++;

            for (int i = 0; i < markerCount; i++)
            {
               if (!frame.get(i).isVisible())
                  continue;

               counts[i]++;

               double[] xyz = {frame.get(i).getPosition().getX(), frame.get(i).getPosition().getY(), frame.get(i).getPosition().getZ()};

               for (int axis = 0; axis < 3; axis++)
               {
                  sums[i][axis] += xyz[axis];
                  sumsOfSquares[i][axis] += xyz[axis] * xyz[axis];
               }
            }
         }

         System.out.printf("%-24s %8s %10s %10s %10s %10s%n", "marker", "frames", "sx [mm]", "sy [mm]", "sz [mm]", "worst");

         double worstOverall = 0.0;
         double sumOfPerAxis = 0.0;
         int axisSamples = 0;

         for (int i = 0; i < markerCount; i++)
         {
            if (counts[i] < 2)
            {
               System.out.printf("%-24s %8d %s%n", markers.get(i).getName(), counts[i], "  never visible -- check the labelling ids");
               continue;
            }

            double worst = 0.0;
            double[] sigma = new double[3];

            for (int axis = 0; axis < 3; axis++)
            {
               double mean = sums[i][axis] / counts[i];
               // Population variance: this is a spread measurement, not an inference about a wider
               // population, and at tens of thousands of frames the correction is invisible anyway.
               double variance = Math.max(0.0, sumsOfSquares[i][axis] / counts[i] - mean * mean);

               sigma[axis] = Math.sqrt(variance);
               worst = Math.max(worst, sigma[axis]);
               sumOfPerAxis += sigma[axis];
               axisSamples++;
            }

            worstOverall = Math.max(worstOverall, worst);

            System.out.printf("%-24s %8d %10.4f %10.4f %10.4f %10.4f%n",
                              markers.get(i).getName(),
                              counts[i],
                              1000.0 * sigma[0],
                              1000.0 * sigma[1],
                              1000.0 * sigma[2],
                              1000.0 * worst);
         }

         double mean = axisSamples == 0 ? Double.NaN : sumOfPerAxis / axisSamples;

         System.out.println();
         System.out.printf("frames read      %d%n", frames);
         System.out.printf("mean per-axis    %.4f mm%n", 1000.0 * mean);
         System.out.printf("worst per-axis   %.4f mm%n", 1000.0 * worstOverall);
         System.out.println();

         // The worst rather than the mean. Every refusal threshold downstream is a multiple of
         // sigma, and sizing them off the best-behaved marker is how a cluster that is genuinely
         // noisier than the rest gets registered against anyway.
         System.out.printf("Put this in your ghost configuration:   \"sigmaMetres\": %.6f%n", worstOverall);
         System.out.println();
         System.out.println("The WORST per-axis figure, not the mean: every threshold downstream is a multiple of");
         System.out.println("sigma, and sizing them off the best-behaved marker registers against the worst one anyway.");
         System.out.println("Anisotropy is expected -- the weak axis points toward the missing camera side.");

         return worstOverall;
      }
   }
}
