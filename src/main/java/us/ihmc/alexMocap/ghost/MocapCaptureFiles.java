package us.ihmc.alexMocap.ghost;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Comparator;
import java.util.List;
import java.util.stream.Stream;

/**
 * Finds the capture a zero-argument entry point should act on.
 *
 * <p>
 * The lab runs from green arrows, not from a shell, so "which files" cannot be an argument. It is
 * either named in the configuration ({@code captureName}) or it is the newest capture in the
 * capture directory -- which is the one you just recorded, and therefore the one you meant.
 * </p>
 * <p>
 * The two halves are found <b>as a pair</b>. A {@code .mocap.csv} with no matching
 * {@code .encoders.csv} is not a capture: the encoder log is only written when a recording is
 * stopped, so an unpaired mocap log is the signature of a run that was killed rather than stopped,
 * and calibrating from it would pair rows against whatever other capture happened to be lying about.
 * </p>
 */
public class MocapCaptureFiles
{
   public static final String MOCAP_SUFFIX = ".mocap.csv";
   public static final String ENCODER_SUFFIX = ".encoders.csv";

   private MocapCaptureFiles()
   {
   }

   /** The mocap log named by {@code captureName}, or the newest one. Null if there are none. */
   public static Path newestMocapLog(MocapGhostConfiguration configuration) throws IOException
   {
      String named = System.getProperty(MocapGhostConfiguration.PROPERTY_PREFIX + "captureName");

      if (named == null || named.isBlank())
         named = System.getenv(MocapGhostConfiguration.environmentVariableName("captureName"));

      Path directory = configuration.captureDirectory();

      if (named != null && !named.isBlank())
      {
         Path named0 = directory.resolve(named.trim() + MOCAP_SUFFIX);
         return Files.isRegularFile(named0) ? named0 : null;
      }

      if (!Files.isDirectory(directory))
         return null;

      try (Stream<Path> entries = Files.list(directory))
      {
         List<Path> candidates = entries.filter(path -> path.getFileName().toString().endsWith(MOCAP_SUFFIX)).toList();

         Path newest = null;

         for (Path candidate : candidates)
         {
            if (newest == null || Files.getLastModifiedTime(candidate).compareTo(Files.getLastModifiedTime(newest)) > 0)
               newest = candidate;
         }

         return newest;
      }
   }

   /** The encoder log beside a mocap log, or null when the recording was never stopped. */
   public static Path encoderLogFor(Path mocapLog)
   {
      String name = mocapLog.getFileName().toString();

      if (!name.endsWith(MOCAP_SUFFIX))
         return null;

      Path encoders = mocapLog.resolveSibling(name.substring(0, name.length() - MOCAP_SUFFIX.length()) + ENCODER_SUFFIX);

      return Files.isRegularFile(encoders) ? encoders : null;
   }

   /** Every capture in the directory, newest first, for a menu or a log line. */
   public static List<Path> allMocapLogs(Path directory) throws IOException
   {
      if (!Files.isDirectory(directory))
         return List.of();

      try (Stream<Path> entries = Files.list(directory))
      {
         return entries.filter(path -> path.getFileName().toString().endsWith(MOCAP_SUFFIX))
                       .sorted(Comparator.comparing((Path path) ->
                                                    {
                                                       try
                                                       {
                                                          return Files.getLastModifiedTime(path);
                                                       }
                                                       catch (IOException e)
                                                       {
                                                          throw new java.io.UncheckedIOException(e);
                                                       }
                                                    }).reversed())
                       .toList();
      }
   }
}
