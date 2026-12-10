package us.ihmc.alexMocap.ghost;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import us.ihmc.alexMocap.core.CsvEncoderLog;
import us.ihmc.alexMocap.core.EncoderSample;
import us.ihmc.alexMocap.core.MarkerId;
import us.ihmc.alexMocap.core.MocapFrame;
import us.ihmc.alexMocap.mocap.CsvReplayMocapSource;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The capture logs, read back the way {@code CalibrationRunner} reads them.
 * <p>
 * The assertion that matters is the pairing. {@code CalibrationRunner} builds one {@code Capture}
 * per mocap row and takes the encoder row at the same index; FRAMEWORK.md §18.3 lists a mispairing
 * as a silent failure, one that reads as an estimator regression rather than as a bookkeeping error.
 * So these tests read both files back through the same classes the calibration uses and check they
 * line up, rather than checking that two files were written.
 * </p>
 */
public class MocapCaptureRecorderTest
{
   private static final List<String> MARKER_NAMES = List.of("PELVIS_M0", "PELVIS_M1", "PELVIS_M2", "PELVIS_M3");
   private static final List<String> JOINT_NAMES = List.of("LEFT_HIP_Y", "LEFT_KNEE_Y", "RIGHT_HIP_Y");

   @Test
   public void testBothLogsComeBackTheSameLengthAndPairByIndex(@TempDir Path directory) throws IOException
   {
      List<MarkerId> markers = MarkerId.createDenseSet(MARKER_NAMES);

      Path mocapFile = directory.resolve("capture.mocap.csv");
      Path encoderFile = directory.resolve("capture.encoders.csv");

      int poseCount = 12;

      try (MocapCaptureRecorder recorder = new MocapCaptureRecorder(mocapFile, encoderFile, markers, JOINT_NAMES, MocapCaptureRecorder.Mode.POSE))
      {
         for (int pose = 0; pose < poseCount; pose++)
            assertTrue(recorder.record(frame(markers, pose), jointAngles(pose), 5_000_000_000L + pose));

         assertEquals(poseCount, recorder.getRowsWritten());
         assertEquals(0L, recorder.getRefusedRows());
      }

      // Read back exactly as CalibrationRunner does.
      List<EncoderSample> encoderSamples = CsvEncoderLog.read(encoderFile);
      List<MocapFrame> frames = new ArrayList<>();

      try (CsvReplayMocapSource source = CsvReplayMocapSource.openWithHeaderMarkerSet(mocapFile))
      {
         assertEquals(MARKER_NAMES, source.getMarkers().stream().map(MarkerId::getName).toList());

         while (!source.isFinished())
         {
            MocapFrame frame = source.createFrame();

            if (source.read(frame))
               frames.add(frame);
         }
      }

      assertEquals(poseCount, frames.size(), "mocap rows");
      assertEquals(poseCount, encoderSamples.size(), "encoder rows -- a length mismatch is the silent failure of FRAMEWORK.md 18.3");

      assertEquals(JOINT_NAMES, encoderSamples.get(0).getJointNames());

      for (int i = 0; i < poseCount; i++)
      {
         // Row i of each file must describe the same instant. Marker x carries the pose index, and
         // so does joint 0, so a one-row shift anywhere fails here rather than at calibration time.
         assertEquals(i, (int) Math.round(1000.0 * frames.get(i).get(0).getPosition().getX()), "mocap row " + i);
         assertEquals(0.01 * i, encoderSamples.get(i).getQ(0), 1.0e-12, "encoder row " + i);
      }
   }

   @Test
   public void testInvisibleMarkersSurviveAsNaNRatherThanZero(@TempDir Path directory) throws IOException
   {
      List<MarkerId> markers = MarkerId.createDenseSet(MARKER_NAMES);

      Path mocapFile = directory.resolve("occluded.mocap.csv");
      Path encoderFile = directory.resolve("occluded.encoders.csv");

      try (MocapCaptureRecorder recorder = new MocapCaptureRecorder(mocapFile, encoderFile, markers, JOINT_NAMES, MocapCaptureRecorder.Mode.POSE))
      {
         MocapFrame frame = frame(markers, 3);
         frame.get(2).setNotVisible();

         assertTrue(recorder.record(frame, jointAngles(3), 1L));
      }

      // Zero is a legal marker position. An occlusion written as 0.0 is a marker at the origin, and
      // the calibration would register against it.
      try (CsvReplayMocapSource source = CsvReplayMocapSource.openWithHeaderMarkerSet(mocapFile))
      {
         MocapFrame frame = source.createFrame();
         assertTrue(source.read(frame));

         assertTrue(frame.get(0).isVisible());
         assertFalse(frame.get(2).isVisible(), "an occluded marker must come back not-visible");
      }
   }

   @Test
   public void testAnUntimestampedFrameIsRefusedRatherThanWritten(@TempDir Path directory) throws IOException
   {
      List<MarkerId> markers = MarkerId.createDenseSet(MARKER_NAMES);

      Path mocapFile = directory.resolve("untimed.mocap.csv");
      Path encoderFile = directory.resolve("untimed.encoders.csv");

      try (MocapCaptureRecorder recorder = new MocapCaptureRecorder(mocapFile, encoderFile, markers, JOINT_NAMES, MocapCaptureRecorder.Mode.POSE))
      {
         MocapFrame frame = frame(markers, 0);
         frame.setTimestampNanoseconds(MocapFrame.NO_TIMESTAMP);

         // Refused rather than written: a row that cannot be paired later is worse than a row that
         // is not there, because it shifts every subsequent pairing by one.
         assertFalse(recorder.record(frame, jointAngles(0), 1L));

         assertEquals(0L, recorder.getRowsWritten());
         assertEquals(1L, recorder.getRefusedRows());

         assertTrue(recorder.record(frame(markers, 1), jointAngles(1), 2L));
      }

      assertEquals(1, CsvEncoderLog.read(encoderFile).size(), "the refused row must not have consumed an encoder slot");
   }

   @Test
   public void testTheClockSkewIsMeasuredRatherThanAssumedZero(@TempDir Path directory) throws IOException
   {
      List<MarkerId> markers = MarkerId.createDenseSet(MARKER_NAMES);

      try (MocapCaptureRecorder recorder = new MocapCaptureRecorder(directory.resolve("skew.mocap.csv"),
                                                                    directory.resolve("skew.encoders.csv"),
                                                                    markers,
                                                                    JOINT_NAMES,
                                                                    MocapCaptureRecorder.Mode.POSE))
      {
         MocapFrame frame = frame(markers, 0);
         frame.setTimestampNanoseconds(1_000_000_000L);

         recorder.record(frame, jointAngles(0), 1_250_000_000L);

         // Stamping the encoder row with the frame's own timestamp would make this read zero
         // forever, and the skew report exists precisely to catch the two clocks not sharing an
         // epoch. 250 ms is what was actually handed over.
         assertEquals(0.25, recorder.getLastSkewSeconds(), 1.0e-9);
         assertEquals(0.25, recorder.getWorstSkewSeconds(), 1.0e-9);
      }
   }

   @Test
   public void testAnEmptyCaptureDoesNotWriteAnEncoderLogItCannotDescribe(@TempDir Path directory) throws IOException
   {
      Path encoderFile = directory.resolve("empty.encoders.csv");

      // CsvEncoderLog refuses an empty log, correctly -- the header alone carries no joint order.
      // That refusal must not surface as an exception out of a close().
      new MocapCaptureRecorder(directory.resolve("empty.mocap.csv"), encoderFile, MarkerId.createDenseSet(MARKER_NAMES), JOINT_NAMES,
                               MocapCaptureRecorder.Mode.POSE).close();

      assertFalse(Files.exists(encoderFile));
   }

   private static MocapFrame frame(List<MarkerId> markers, int poseIndex)
   {
      MocapFrame frame = new MocapFrame(markers);
      frame.setTimestampNanoseconds(1_000_000L * (poseIndex + 1));

      for (int i = 0; i < markers.size(); i++)
         frame.get(i).setVisible(0.001 * poseIndex, 0.1 * i, 0.9);

      return frame;
   }

   private static double[] jointAngles(int poseIndex)
   {
      return new double[] {0.01 * poseIndex, 0.02 * poseIndex, 0.03 * poseIndex};
   }
}
