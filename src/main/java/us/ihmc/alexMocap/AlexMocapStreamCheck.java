package us.ihmc.alexMocap;

import us.ihmc.alexMocap.ghost.AlexMocapROS2API;
import us.ihmc.alexMocap.ghost.MocapGhostConfiguration;
import us.ihmc.alexMocap.ghost.MocapMarkerArraySubscriber;

import alex_mocap_msgs.MocapMarkerArray;
import us.ihmc.alexMocap.core.MarkerId;
import us.ihmc.alexMocap.mocap.MarkerLabeling;
import us.ihmc.jros2.ROS2Node;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.atomic.AtomicLong;

/**
 * "Is anything arriving, and is it what my labelling thinks?" Green-arrow it; no arguments.
 *
 * <h2>Why this is the first thing to run</h2>
 * <p>
 * Every other tool here needs a labelling that already agrees with the stream. Until that is true,
 * the visualizer's symptom for "wrong ids", "wrong domain", "publisher not running" and "whitelist
 * blocks discovery" is identical: {@code ghostVisibleMarkerCount} sits at zero and nothing anywhere
 * says why. This separates them in about ten seconds, and needs no robot, no session and no
 * calibration.
 * </p>
 *
 * <h2>It reads the raw message, not {@link MocapMarkerArraySubscriber}</h2>
 * <p>
 * Deliberately. The production subscriber's job is to turn ids into marker observations and drop
 * everything it does not recognise -- which is correct, and which destroys exactly the evidence
 * needed here. This one reports what is on the wire, including ids nobody named.
 * </p>
 */
public class AlexMocapStreamCheck
{
   private static final long REPORT_PERIOD_MILLISECONDS = 1000L;

   public static void main(String[] args) throws Exception
   {
      MocapGhostConfiguration configuration = MocapGhostConfiguration.load();

      System.out.println("=".repeat(78));
      System.out.println("Alex mocap stream check");
      System.out.println("=".repeat(78));
      System.out.println("config   " + configuration.configPath());

      MarkerLabeling labeling = configuration.labeling();

      if (labeling == null)
      {
         System.out.println("labels   NONE -- " + configuration.disabledReason());
         System.out.println("         Reporting raw ids only; nothing can be matched against a name.");
      }
      else
      {
         System.out.println("labels   " + configuration.labelingPath() + " (" + labeling.getLabelledCount() + " markers)");
      }

      System.out.println("topic    " + configuration.topicName());
      System.out.println("domain   " + (configuration.domainId() < 0 ? "from ~/.ihmc/jros2.properties" : String.valueOf(configuration.domainId())));
      System.out.println();
      System.out.println("Listening. Ctrl-C to stop.");
      System.out.println();

      Map<Integer, long[]> countsById = new LinkedHashMap<>();
      AtomicLong messages = new AtomicLong();
      AtomicLong markers = new AtomicLong();
      long[] provenanceCounts = new long[5];

      MocapMarkerArray message = new MocapMarkerArray();

      try (ROS2Node node = AlexMocapROS2API.createMocapROS2Node(configuration.domainId()))
      {
         node.createSubscription(AlexMocapROS2API.topic(configuration.topicName()), reader ->
         {
            if (reader.readLatest(message) <= 0)
               return;

            messages.incrementAndGet();

            int count = Math.min(message.getMotiveId().size(), message.getProvenance().size());

            synchronized (countsById)
            {
               for (int i = 0; i < count; i++)
               {
                  int motiveId = message.getMotiveId().get(i);
                  byte provenance = message.getProvenance().get(i);

                  long[] tally = countsById.computeIfAbsent(motiveId, key -> new long[6]);
                  tally[0]++;

                  if (provenance >= 0 && provenance < 5)
                  {
                     tally[1 + provenance]++;
                     provenanceCounts[provenance]++;
                  }

                  markers.incrementAndGet();
               }
            }
         });

         long start = System.nanoTime();

         while (true)
         {
            Thread.sleep(REPORT_PERIOD_MILLISECONDS);
            report(labeling, countsById, messages.get(), markers.get(), provenanceCounts, 1.0e-9 * (System.nanoTime() - start));
         }
      }
   }

   /** The whitelist line from {@code ~/.ihmc/jros2.properties}, or null if there is none. */
   private static String readWhitelist()
   {
      try
      {
         java.nio.file.Path properties = java.nio.file.Path.of(System.getProperty("user.home"), ".ihmc", "jros2.properties");

         for (String line : java.nio.file.Files.readAllLines(properties))
         {
            String trimmed = line.trim();

            if (trimmed.startsWith("#") || !trimmed.startsWith("jros2.fastdds.interface.whitelist"))
               continue;

            int equals = trimmed.indexOf('=');

            if (equals >= 0)
               return trimmed.substring(equals + 1).trim();
         }
      }
      catch (Exception e)
      {
         // Diagnostics must never be the thing that fails. No whitelist file simply means no verdict.
      }

      return null;
   }

   private static boolean isLoopbackOnly(String whitelist)
   {
      for (String entry : whitelist.split(","))
      {
         String address = entry.trim();

         if (!address.isEmpty() && !address.startsWith("127."))
            return false;
      }

      return !whitelist.isBlank();
   }

   private static void report(MarkerLabeling labeling,
                              Map<Integer, long[]> countsById,
                              long messages,
                              long markers,
                              long[] provenanceCounts,
                              double elapsedSeconds)
   {
      System.out.println("-".repeat(78));
      System.out.printf("%.0f s   messages %d (%.1f Hz)   markers %d   distinct ids %d%n",
                        elapsedSeconds,
                        messages,
                        messages / Math.max(1.0e-9, elapsedSeconds),
                        markers,
                        countsById.size());

      if (messages == 0)
      {
         System.out.println();
         System.out.println("  NOTHING IS ARRIVING.");

         String whitelist = readWhitelist();

         if (whitelist != null && isLoopbackOnly(whitelist))
         {
            // Not a guess. A loopback-only whitelist cannot receive from another machine under any
            // circumstances, so there is no point listing other possibilities until it is fixed.
            System.out.println();
            System.out.println("  *** THIS MACHINE IS BOUND TO LOOPBACK ONLY. Nothing from another machine can arrive. ***");
            System.out.println("      ~/.ihmc/jros2.properties has:");
            System.out.println("          jros2.fastdds.interface.whitelist=" + whitelist);
            System.out.println("      Add this machine's LAN address to that list. It blocks discovery multicast as well as");
            System.out.println("      data, so the two sides never even find each other. Fix this before looking at anything");
            System.out.println("      else -- and check the publisher's whitelist too, since it has to be widened at both ends.");
            return;
         }

         System.out.println("  In the order worth checking:");
         System.out.println("    1. is the publisher actually running?");
         System.out.println("    2. domain id mismatch -- ours above, ROS 2's default is 0. Silent when wrong.");
         System.out.println("    3. the FastDDS interface whitelist on the PUBLISHER's machine.");
         System.out.println("    4. a different topic name.");
         return;
      }

      System.out.printf("  provenance: observed %d, pointCloudSolved %d, modelSolved %d, unknown %d, notSeen %d%n",
                        provenanceCounts[MocapMarkerArray.PROVENANCE_OBSERVED],
                        provenanceCounts[MocapMarkerArray.PROVENANCE_POINT_CLOUD_SOLVED],
                        provenanceCounts[MocapMarkerArray.PROVENANCE_MODEL_SOLVED],
                        provenanceCounts[MocapMarkerArray.PROVENANCE_UNKNOWN],
                        provenanceCounts[MocapMarkerArray.PROVENANCE_NOT_SEEN]);

      if (provenanceCounts[MocapMarkerArray.PROVENANCE_UNKNOWN] > 0)
         System.out.println("  UNKNOWN provenance means the publisher did not determine it. Those are refused by default.");

      if (provenanceCounts[MocapMarkerArray.PROVENANCE_MODEL_SOLVED] > 0)
         System.out.println("  MODEL_SOLVED markers are Motive's own layout, not measurements. Refused by default; that is correct.");

      System.out.println();
      System.out.printf("  %-12s %10s %10s %s%n", "motiveId", "frames", "observed", "label");

      List<Integer> unlabelled = new java.util.ArrayList<>();

      synchronized (countsById)
      {
         for (Map.Entry<Integer, long[]> entry : countsById.entrySet())
         {
            int motiveId = entry.getKey();
            long[] tally = entry.getValue();

            MarkerId marker = labeling == null ? null : labeling.lookup(motiveId);
            String label = marker == null ? "*** UNLABELLED ***" : marker.getName();

            if (marker == null)
               unlabelled.add(motiveId);

            System.out.printf("  %-12d %10d %10d %s%n", motiveId, tally[0], tally[1 + MocapMarkerArray.PROVENANCE_OBSERVED], label);
         }
      }

      if (labeling == null)
         return;

      System.out.println();

      if (!unlabelled.isEmpty())
      {
         // The failure that is otherwise invisible: the stream carries a marker nobody named, so it
         // is silently ignored and its cluster runs one marker short for the whole session.
         System.out.println("  " + unlabelled.size() + " id(s) ARRIVING BUT UNLABELLED: " + unlabelled);
         System.out.println("  Add them to " + "the labelling" + " as <URDF_LINK_NAME>_<n>, or their clusters run short all session.");
      }

      List<MarkerId> neverSeen = new java.util.ArrayList<>();

      for (MarkerId marker : labeling.getMarkers())
      {
         int motiveId = labeling.motiveIdOf(marker);

         synchronized (countsById)
         {
            if (motiveId < 0 || !countsById.containsKey(motiveId))
               neverSeen.add(marker);
         }
      }

      if (!neverSeen.isEmpty())
      {
         System.out.print("  NAMED BUT NEVER SEEN: ");

         for (MarkerId marker : neverSeen)
            System.out.print(marker.getName() + "(" + labeling.motiveIdOf(marker) + ") ");

         System.out.println();
         System.out.println("  Either the id is wrong in the labelling, or that marker is not being streamed at all.");
      }

      if (unlabelled.isEmpty() && neverSeen.isEmpty())
         System.out.println("  Every streamed id is named and every named marker is arriving. The labelling agrees with the stream.");
   }
}
