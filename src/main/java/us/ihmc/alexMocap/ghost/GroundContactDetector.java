package us.ihmc.alexMocap.ghost;

import us.ihmc.log.LogTools;
import us.ihmc.yoVariables.registry.YoRegistry;
import us.ihmc.yoVariables.variable.YoBoolean;
import us.ihmc.yoVariables.variable.YoDouble;
import us.ihmc.yoVariables.variable.YoVariable;

import java.util.ArrayList;
import java.util.List;

/**
 * Decides whether the robot is standing on the ground, from whatever the remote session publishes.
 *
 * <h2>Discovered, not assumed</h2>
 * <p>
 * Which foot-contact variables exist depends on the controller build, so this searches for them by
 * suffix and reports what it found. The defaults come from
 * {@code WrenchBasedFootSwitch}, verified in ihmc-common-walking-control-modules:
 * </p>
 * <ul>
 * <li>{@code <prefix>HasFootHitGroundFiltered} -- a {@code GlitchFilteredYoBoolean} over
 * {@code <prefix>FootHitGround}. The filtered one is preferred; the raw one chatters.</li>
 * <li>{@code <prefix>FootLoadPercentage} -- an {@code AlphaFilteredYoVariable} of
 * {@code fZ / robotTotalWeight}. Preferred when present: continuous, already normalised by robot
 * weight, and therefore not something that needs retuning when the robot's mass estimate changes.</li>
 * </ul>
 *
 * <h2>When nothing resolves</h2>
 * <p>
 * {@link #isOnGround()} stays {@code false} and {@link #isResolved()} says so. The caller treats an
 * unresolved detector as "assume floating", which pins the ghost. That is the conservative direction:
 * a pinned ghost is a clean overlay that understates the disagreement, whereas a wrongly freed ghost
 * flies off to wherever Motive's origin happens to be and looks like a broken pipeline.
 * </p>
 *
 * <h2>Debounce</h2>
 * <p>
 * Symmetric dwell in both directions. A single-tick force spike during a turnaround is not a state
 * change, and an unfiltered transition would make the ghost jump between the two worlds repeatedly at
 * exactly the moment someone is watching it.
 * </p>
 */
public class GroundContactDetector
{
   public static final String DEFAULT_CONTACT_BOOLEAN_SUFFIX = "HasFootHitGroundFiltered";
   public static final String DEFAULT_LOAD_SUFFIX = "FootLoadPercentage";

   /** Matches {@code AlexMocapGroundTruthTrack.STATIC_DWELL_TICKS}, and for the same reason. */
   public static final int DEFAULT_DWELL_TICKS = 20;

   /** Fraction of body weight on a foot before it counts as loaded. */
   public static final double DEFAULT_LOAD_THRESHOLD = 0.15;

   private final List<YoBoolean> contactBooleans;
   private final List<YoDouble> loadFractions;
   private final double loadThreshold;
   private final int dwellTicks;

   private boolean onGround = false;
   private boolean rawOnGround = false;
   private int consecutiveAgreeingTicks = 0;

   public GroundContactDetector(List<YoBoolean> contactBooleans, List<YoDouble> loadFractions, double loadThreshold, int dwellTicks)
   {
      this.contactBooleans = List.copyOf(contactBooleans);
      this.loadFractions = List.copyOf(loadFractions);
      this.loadThreshold = loadThreshold;
      this.dwellTicks = Math.max(1, dwellTicks);
   }

   /**
    * Searches the session registry for contact signals.
    * <p>
    * Both kinds are collected when both exist; the load fraction is the more informative of the two,
    * but a boolean that the controller already glitch-filtered is a better answer than a threshold
    * this class invented, so neither is discarded.
    * </p>
    */
   public static GroundContactDetector discover(YoRegistry rootRegistry, String booleanSuffix, String loadSuffix, double loadThreshold, int dwellTicks)
   {
      List<YoBoolean> booleans = new ArrayList<>();
      List<YoDouble> loads = new ArrayList<>();

      for (YoVariable variable : rootRegistry.collectSubtreeVariables())
      {
         String name = variable.getName();

         if (variable instanceof YoBoolean && booleanSuffix != null && !booleanSuffix.isEmpty() && name.endsWith(booleanSuffix))
            booleans.add((YoBoolean) variable);
         else if (variable instanceof YoDouble && loadSuffix != null && !loadSuffix.isEmpty() && name.endsWith(loadSuffix))
            loads.add((YoDouble) variable);
      }

      if (booleans.isEmpty() && loads.isEmpty())
      {
         LogTools.warn("No ground-contact signals found (looked for names ending '" + booleanSuffix + "' or '" + loadSuffix
                       + "'). AUTO pin mode will behave as PINNED. Set the suffixes in the ghost configuration, or pick the mode by hand.");
      }
      else
      {
         LogTools.info("Ground contact from " + booleans.size() + " boolean(s) and " + loads.size() + " load fraction(s): " + names(booleans, loads));
      }

      return new GroundContactDetector(booleans, loads, loadThreshold, dwellTicks);
   }

   private static String names(List<YoBoolean> booleans, List<YoDouble> loads)
   {
      List<String> all = new ArrayList<>();

      for (YoBoolean b : booleans)
         all.add(b.getName());
      for (YoDouble d : loads)
         all.add(d.getName());

      return all.toString();
   }

   /** Call once per tick. */
   public void update()
   {
      boolean raw = false;

      for (YoBoolean contact : contactBooleans)
         raw |= contact.getValue();

      for (YoDouble load : loadFractions)
         raw |= load.getValue() > loadThreshold;

      rawOnGround = raw;

      if (raw == onGround)
      {
         consecutiveAgreeingTicks = 0;
         return;
      }

      if (++consecutiveAgreeingTicks >= dwellTicks)
      {
         onGround = raw;
         consecutiveAgreeingTicks = 0;
      }
   }

   /** Debounced. {@code false} when nothing resolved, which the caller reads as "floating". */
   public boolean isOnGround()
   {
      return onGround;
   }

   /** Undebounced, for diagnosis: if this chatters and {@link #isOnGround()} does not, the dwell is working. */
   public boolean isRawOnGround()
   {
      return rawOnGround;
   }

   public boolean isResolved()
   {
      return !contactBooleans.isEmpty() || !loadFractions.isEmpty();
   }

   public int getSignalCount()
   {
      return contactBooleans.size() + loadFractions.size();
   }
}
