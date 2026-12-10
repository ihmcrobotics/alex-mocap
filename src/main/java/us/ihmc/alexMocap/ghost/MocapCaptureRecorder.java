package us.ihmc.alexMocap.ghost;

import us.ihmc.alexMocap.core.CsvEncoderLog;
import us.ihmc.alexMocap.core.EncoderSample;
import us.ihmc.alexMocap.core.MarkerId;
import us.ihmc.alexMocap.core.MocapFrame;
import us.ihmc.alexMocap.mocap.MocapFrameRecorder;
import us.ihmc.log.LogTools;

import java.io.IOException;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

/**
 * Writes the two CSVs {@code CalibrationRunner} reads, in lockstep.
 *
 * <h2>The pairing is by row index, and nothing downstream can recover from getting it wrong</h2>
 * <p>
 * {@code CalibrationRunner} builds one {@code Capture} per mocap row and takes the encoder row at
 * the same index. Two logs written independently agree on nothing else, and FRAMEWORK.md §18.3
 * lists a mispairing as a <i>silent</i> failure -- it reads as an estimator regression rather than
 * as a bookkeeping error. So this class writes both rows from one call or neither: there is no way
 * to use it that produces logs of different lengths.
 * </p>
 *
 * <h2>Two modes, because a row means two different things</h2>
 * <p>
 * <b>{@link Mode#POSE}</b> writes one row per operator request. That is what a calibration capture
 * set is: K distinct, well-spread robot configurations. Use it for {@code --calibrate}.
 * </p>
 * <p>
 * <b>{@link Mode#CONTINUOUS}</b> writes every frame it is handed. Use it for the two things that
 * want frames rather than poses -- measuring σ (60 s static, per-axis standard deviation,
 * BRINGUP.md §3.1) and running G1 rigidity (§4.1).
 * </p>
 * <p>
 * Confusing the two is not harmless and is worth stating plainly: a 60 s continuous log at 200 Hz
 * fed to {@code --calibrate} is not "lots of data", it is <b>12 000 captures of essentially one
 * pose</b>. A′ will converge on it, report a small residual, and produce a layout with no
 * identifiability at all -- the failure mode this project keeps meeting, where the number is green
 * and the answer is wrong.
 * </p>
 *
 * <h2>The encoder timestamp is not copied from the mocap frame</h2>
 * <p>
 * It would be easy to stamp the encoder row with the mocap frame's own timestamp. That would make
 * {@code CalibrationRunner}'s skew report read zero forever, which is worse than useless: the
 * report exists precisely to catch the two clocks not sharing an epoch (BRINGUP.md §3.4). The
 * encoder row carries the OCU's clock at the moment the joints were read, and
 * {@link #getLastSkewSeconds()} publishes the difference live, so a disagreeing epoch shows up
 * while you are still standing at the robot rather than at calibration time.
 * </p>
 */
public class MocapCaptureRecorder implements AutoCloseable
{
   public enum Mode
   {
      /** One row per request. A calibration capture set: K distinct poses. */
      POSE,
      /** Every frame handed over. For σ measurement and G1 rigidity. */
      CONTINUOUS
   }

   private final Path mocapFile;
   private final Path encoderFile;
   private final MocapFrameRecorder mocapRecorder;
   private final List<String> jointNames;
   private final List<EncoderSample> encoderSamples = new ArrayList<>();
   private final Mode mode;

   private long rowsWritten = 0;
   private long refusedRows = 0;
   private double lastSkewSeconds = Double.NaN;
   private double worstSkewSeconds = 0.0;
   private boolean closed = false;

   /**
    * @param mocapFile   where the mocap CSV goes. Written incrementally.
    * @param encoderFile where the encoder CSV goes. Buffered and written on {@link #close()},
    *                    because {@code CsvEncoderLog} writes a whole list at once -- it derives the
    *                    joint-order header from the first sample. Stop the recording to get the
    *                    file; killing the process loses the encoder half and, with it, the mocap
    *                    half's usefulness.
    * @param markers     the marker set, in the labelling's order.
    * @param jointNames  joint order, from the session's robot definition. {@code null} or empty for
    *                    a <b>mocap-only</b> recording, together with a null {@code encoderFile}.
    *                    Legal only because the two things that must happen before a calibration --
    *                    measuring σ and running G1 -- are pure mocap questions needing no robot at
    *                    all. A capture set for {@code --calibrate} is never mocap-only: it would
    *                    have nothing to pair its rows against.
    */
   public MocapCaptureRecorder(Path mocapFile, Path encoderFile, List<MarkerId> markers, List<String> jointNames, Mode mode) throws IOException
   {
      this.mocapFile = mocapFile;
      this.encoderFile = encoderFile;
      this.jointNames = jointNames == null ? List.of() : List.copyOf(jointNames);
      this.mode = mode;
      this.mocapRecorder = new MocapFrameRecorder(mocapFile, markers);

      LogTools.info("Recording a " + mode + " capture to " + mocapFile + (isRecordingEncoders() ? " and " + encoderFile + "." : " (mocap only)."));
   }

   /**
    * Writes one paired row.
    *
    * @param jointAngles the joint angles at this instant, in {@code jointNames} order.
    * @param encoderTimestampNanoseconds the OCU clock when those angles were read. Deliberately not
    *                                    the frame's own timestamp -- see the class javadoc.
    * @return whether a row was written. {@code false} means the frame was refused and counted,
    *         never that half a row was written.
    */
   public boolean record(MocapFrame frame, double[] jointAngles, long encoderTimestampNanoseconds)
   {
      if (closed)
         return false;

      if (frame.getTimestampNanoseconds() == MocapFrame.NO_TIMESTAMP)
      {
         // An untimestamped frame cannot be paired with anything later, so it is refused here
         // rather than written and discovered at calibration time.
         refusedRows++;
         return false;
      }

      EncoderSample sample = null;

      if (isRecordingEncoders())
      {
         sample = new EncoderSample(jointNames);
         sample.setTimestampNanoseconds(encoderTimestampNanoseconds);
         sample.setQ(jointAngles);
      }

      try
      {
         // The mocap row goes first and the encoder sample is only kept if it succeeded, so the two
         // lists cannot end up different lengths.
         mocapRecorder.write(frame);
      }
      catch (IOException | IllegalArgumentException e)
      {
         refusedRows++;

         if (refusedRows <= 3)
            LogTools.warn("Refused a capture row: " + e);

         return false;
      }

      if (sample != null)
         encoderSamples.add(sample);

      rowsWritten++;

      lastSkewSeconds = 1.0e-9 * (encoderTimestampNanoseconds - frame.getTimestampNanoseconds());

      if (Math.abs(lastSkewSeconds) > Math.abs(worstSkewSeconds))
         worstSkewSeconds = lastSkewSeconds;

      return true;
   }

   /** Whether an encoder log is being written. False for a σ or G1 recording with no robot. */
   public boolean isRecordingEncoders()
   {
      return encoderFile != null && !jointNames.isEmpty();
   }

   public Mode getMode()
   {
      return mode;
   }

   public long getRowsWritten()
   {
      return rowsWritten;
   }

   /** Frames refused for want of a timestamp or a matching marker set. Should stay at zero. */
   public long getRefusedRows()
   {
      return refusedRows;
   }

   /**
    * Encoder clock minus mocap clock, seconds, on the last row.
    * <p>
    * Meaningful only if the publisher stamps frames with a clock sharing the OCU's epoch
    * (BRINGUP.md §3.4). If this reads in the millions, the two sides are on different epochs and
    * the calibration's skew report will be meaningless -- worth knowing now rather than then.
    * </p>
    */
   public double getLastSkewSeconds()
   {
      return lastSkewSeconds;
   }

   public double getWorstSkewSeconds()
   {
      return worstSkewSeconds;
   }

   public Path getMocapFile()
   {
      return mocapFile;
   }

   public Path getEncoderFile()
   {
      return encoderFile;
   }

   /** Flushes both files. The encoder CSV does not exist on disk until this returns. */
   @Override
   public void close() throws IOException
   {
      if (closed)
         return;

      closed = true;
      mocapRecorder.close();

      if (!isRecordingEncoders())
      {
         LogTools.info("Capture written: " + rowsWritten + " rows to " + mocapFile + ", " + refusedRows
                       + " refused. MOCAP ONLY -- usable for sigma and G1, and NOT a calibration capture set, which has to carry encoders.");
         return;
      }

      if (encoderSamples.isEmpty())
      {
         // CsvEncoderLog refuses an empty log, correctly: the header alone carries no joint order.
         // Say so rather than letting an IllegalArgumentException surface from a close().
         LogTools.warn("No rows were captured, so " + encoderFile + " was not written. " + mocapFile + " holds a header and nothing else.");
         return;
      }

      CsvEncoderLog.write(encoderFile, encoderSamples);

      LogTools.info("Capture written: " + rowsWritten + " rows to " + mocapFile + " and " + encoderFile + ", " + refusedRows
                    + " refused, worst clock skew " + String.format("%.6f", worstSkewSeconds) + " s."
                    + (mode == Mode.CONTINUOUS ? " CONTINUOUS mode -- this is a frame log for sigma and G1, NOT a calibration capture set." : ""));
   }
}
