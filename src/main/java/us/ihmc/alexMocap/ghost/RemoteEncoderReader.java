package us.ihmc.alexMocap.ghost;

import us.ihmc.euclid.tuple3D.Point3D;
import us.ihmc.euclid.tuple3D.interfaces.Point3DReadOnly;
import us.ihmc.euclid.tuple4D.Quaternion;
import us.ihmc.euclid.tuple4D.interfaces.QuaternionReadOnly;
import us.ihmc.log.LogTools;
import us.ihmc.yoVariables.registry.YoRegistry;
import us.ihmc.yoVariables.tools.YoSearchTools;
import us.ihmc.yoVariables.variable.YoDouble;
import us.ihmc.yoVariables.variable.YoVariable;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;

/**
 * Reads the remote robot's joint angles and root translation out of the session's YoVariables.
 *
 * <h2>Why by name, and not from the robot</h2>
 * <p>
 * {@code RemoteSession} builds an SCS2 {@code Robot} from the log handshake and updates it every
 * data packet, but it exposes no {@code getRobots()} -- only {@code LogSession} does. What it does
 * do, in {@code RobotModelLoader.setupRobotUpdater}, is
 * {@code rootRegistry.addChild(robot.getRegistry())}. So the joints are reachable as YoVariables
 * even though the joint objects are not.
 * </p>
 * <p>
 * The names are a mecano convention, verified against {@code mecano-yovariables 17-0.19.3}:
 * </p>
 * <ul>
 * <li>{@code YoOneDoFJoint}: {@code q = new YoDouble("q_" + getName(), registry)} -- so
 * {@code q_<jointName>}.</li>
 * <li>{@code YoSixDoFJoint}: {@code varName = "_" + name + "_"} and the position is a
 * {@code YoFramePoint3D("q" + varName, ...)} -- so {@code q_<rootJointName>_X}, {@code _Y},
 * {@code _Z}. Its orientation is a {@code YoFrameQuaternion("q" + varName, ...)} of its own four
 * components -- {@code q_<rootJointName>_qx}, {@code _qy}, {@code _qz}, {@code _qs}.</li>
 * </ul>
 * <p>
 * A convention is not an API. {@code RemoteEncoderReaderTest} pins it against the real Alex model so
 * that a rename in mecano breaks the build rather than the gantry session.
 * </p>
 *
 * <h2>The two failure modes, which are different</h2>
 * <p>
 * <b>Unresolved</b> is a joint whose variable does not exist. It is detectable and it is named.
 * </p>
 * <p>
 * <b>Never updated</b> is worse: {@code setupRobotUpdater} only wires joints the handshake actually
 * publishes, and every other joint keeps its {@code YoDouble} at exactly 0.0 forever. That resolves,
 * reads cleanly, and poses the ghost wrong with no indication anywhere. So this class watches for
 * joints that never leave zero and reports them, which is the only way that condition becomes
 * visible.
 * </p>
 */
public class RemoteEncoderReader
{
   /**
    * How many ticks to watch before believing a joint is stuck at zero.
    * <p>
    * Generous on purpose. A robot standing still legitimately holds some joints near zero, and this
    * check only claims "never moved at all", which needs long enough that a quiet start does not
    * trip it. At a 100 Hz-ish remote tick this is a few seconds.
    * </p>
    */
   private static final int NEVER_UPDATED_OBSERVATION_TICKS = 400;

   private final List<String> jointNames;
   private final YoDouble[] jointVariables;
   private final boolean[] hasEverBeenNonZero;

   private final YoDouble rootX;
   private final YoDouble rootY;
   private final YoDouble rootZ;

   private final YoDouble rootQx;
   private final YoDouble rootQy;
   private final YoDouble rootQz;
   private final YoDouble rootQs;

   private final Point3D rootTranslation = new Point3D();
   private final Quaternion rootOrientation = new Quaternion();

   private final List<String> unresolvedJointNames;
   private final String rootJointName;

   private int ticksObserved = 0;
   private boolean neverUpdatedReported = false;
   private int neverUpdatedCount = 0;

   /**
    * @param rootRegistry  the session root registry, from {@code Session.getRootRegistry()}.
    * @param robotName     the remote robot's name, used to scope the search before falling back to a
    *                      tree-wide one.
    * @param rootJointName the floating joint's name, from
    *                      {@code robotDefinition.getRootJointDefinitions().get(0).getName()}. Asked
    *                      for rather than assumed to be {@code PELVIS_LINK}.
    * @param jointNames    one-DoF joint names, in the order {@link #pack} writes them.
    */
   public RemoteEncoderReader(YoRegistry rootRegistry, String robotName, String rootJointName, List<String> jointNames)
   {
      this.jointNames = List.copyOf(jointNames);
      this.rootJointName = rootJointName;

      jointVariables = new YoDouble[this.jointNames.size()];
      hasEverBeenNonZero = new boolean[this.jointNames.size()];

      List<String> unresolved = new ArrayList<>();

      for (int j = 0; j < this.jointNames.size(); j++)
      {
         jointVariables[j] = findDouble(rootRegistry, robotName, "q_" + this.jointNames.get(j));

         if (jointVariables[j] == null)
            unresolved.add(this.jointNames.get(j));
      }

      unresolvedJointNames = Collections.unmodifiableList(unresolved);

      rootX = findDouble(rootRegistry, robotName, "q_" + rootJointName + "_X");
      rootY = findDouble(rootRegistry, robotName, "q_" + rootJointName + "_Y");
      rootZ = findDouble(rootRegistry, robotName, "q_" + rootJointName + "_Z");

      rootQx = findDouble(rootRegistry, robotName, "q_" + rootJointName + "_qx");
      rootQy = findDouble(rootRegistry, robotName, "q_" + rootJointName + "_qy");
      rootQz = findDouble(rootRegistry, robotName, "q_" + rootJointName + "_qz");
      rootQs = findDouble(rootRegistry, robotName, "q_" + rootJointName + "_qs");

      if (!unresolved.isEmpty())
         LogTools.warn("Could not resolve " + unresolved.size() + " of " + this.jointNames.size() + " joint variables: " + unresolved);

      if (!isRootTranslationAvailable())
      {
         LogTools.warn("Could not resolve the root translation (q_" + rootJointName
                       + "_X/_Y/_Z). Pin mode has nothing to pin to and will behave as FREE.");
      }

      if (!isRootOrientationAvailable())
      {
         LogTools.warn("Could not resolve the root orientation (q_" + rootJointName
                       + "_qx/_qy/_qz/_qs). The ghost's yaw registration has nothing to compare against.");
      }
   }

   /**
    * Scoped lookup first, then a tree-wide short-name search.
    * <p>
    * The fallback matters: {@code setupRobotUpdater} has a {@code NameCollisionException} branch
    * that folds the robot's variables into an existing registry of the same name rather than adding
    * the subtree, so the scoped path legitimately misses on some logs.
    * </p>
    */
   private static YoDouble findDouble(YoRegistry rootRegistry, String robotName, String variableName)
   {
      if (robotName != null)
      {
         YoRegistry robotRegistry = rootRegistry.getChild(robotName);

         if (robotRegistry != null)
         {
            YoVariable scoped = robotRegistry.findVariable(variableName);

            if (scoped instanceof YoDouble)
               return (YoDouble) scoped;
         }
      }

      YoVariable found = YoSearchTools.findFirstVariable(null, variableName, YoDouble.class::isInstance, rootRegistry);

      return found instanceof YoDouble ? (YoDouble) found : null;
   }

   /**
    * Packs the current joint angles.
    * <p>
    * An unresolved joint is left at whatever the array already held, so a caller that pre-fills with
    * the model's initial configuration gets that rather than a fold to zero.
    * </p>
    */
   public void pack(double[] jointAnglesToPack)
   {
      for (int j = 0; j < jointVariables.length; j++)
      {
         if (jointVariables[j] == null)
            continue;

         double q = jointVariables[j].getValue();
         jointAnglesToPack[j] = q;

         if (q != 0.0)
            hasEverBeenNonZero[j] = true;
      }

      if (ticksObserved <= NEVER_UPDATED_OBSERVATION_TICKS)
         ticksObserved++;
   }

   /**
    * The remote robot's root translation, for pin mode.
    *
    * @return {@code null} if the root variables did not resolve, so a caller must not silently pin to
    *         the origin.
    */
   public Point3DReadOnly getRootTranslation()
   {
      if (!isRootTranslationAvailable())
         return null;

      rootTranslation.set(rootX.getValue(), rootY.getValue(), rootZ.getValue());
      return rootTranslation;
   }

   public boolean isRootTranslationAvailable()
   {
      return rootX != null && rootY != null && rootZ != null;
   }

   /**
    * The remote robot's root orientation, for the ghost's yaw registration.
    *
    * @return {@code null} if the root orientation variables did not resolve.
    */
   public QuaternionReadOnly getRootOrientation()
   {
      if (!isRootOrientationAvailable())
         return null;

      rootOrientation.setUnsafe(rootQx.getValue(), rootQy.getValue(), rootQz.getValue(), rootQs.getValue());
      return rootOrientation;
   }

   public boolean isRootOrientationAvailable()
   {
      return rootQx != null && rootQy != null && rootQz != null && rootQs != null;
   }

   /**
    * Joints that resolved but have never once been non-zero after the observation window.
    * <p>
    * Empty until the window closes, because "has not moved yet" and "is not being published" are
    * indistinguishable before then.
    * </p>
    */
   public List<String> getNeverUpdatedJointNames()
   {
      if (ticksObserved <= NEVER_UPDATED_OBSERVATION_TICKS)
         return List.of();

      List<String> neverUpdated = new ArrayList<>();

      for (int j = 0; j < jointVariables.length; j++)
      {
         if (jointVariables[j] != null && !hasEverBeenNonZero[j])
            neverUpdated.add(jointNames.get(j));
      }

      return neverUpdated;
   }

   /** Logs the never-updated joints exactly once, the first time the observation window closes. */
   public int updateNeverUpdatedReport()
   {
      if (neverUpdatedReported || ticksObserved <= NEVER_UPDATED_OBSERVATION_TICKS)
         return neverUpdatedCount;

      List<String> neverUpdated = getNeverUpdatedJointNames();
      neverUpdatedCount = neverUpdated.size();
      neverUpdatedReported = true;

      if (!neverUpdated.isEmpty())
      {
         LogTools.warn("These joint variables resolved but have never left 0.0 in " + NEVER_UPDATED_OBSERVATION_TICKS
                       + " ticks, which usually means the log handshake does not publish them: " + neverUpdated
                       + ". The ghost is posed with 0.0 for each, silently.");
      }

      return neverUpdatedCount;
   }

   public int getNeverUpdatedCount()
   {
      return neverUpdatedCount;
   }

   public List<String> getUnresolvedJointNames()
   {
      return unresolvedJointNames;
   }

   /** The joint order {@link #pack} writes, which a capture log's header must match. */
   public List<String> getJointNames()
   {
      return jointNames;
   }

   public String getRootJointName()
   {
      return rootJointName;
   }

   /**
    * The unresolved joints that actually matter: those on the kinematic chain from the base to any
    * marked link.
    * <p>
    * A missing finger joint wiggles a finger. A missing knee puts the whole shank and foot somewhere
    * else, and since the ghost's whole purpose is to be compared against the real robot, that reads
    * as a mocap error rather than as a missing variable. The caller should refuse to enable the ghost
    * if this is non-empty.
    * </p>
    *
    * @param markedLinks   links carrying marker clusters, from {@code calibration.getLinkNames()}.
    * @param parentLinkOf  link name to its parent link name, {@code null} at the base.
    * @param parentJointOf link name to the name of the joint above it.
    */
   public List<String> getUnresolvedJointsOnMarkedChains(List<String> markedLinks,
                                                         java.util.function.UnaryOperator<String> parentLinkOf,
                                                         java.util.function.UnaryOperator<String> parentJointOf)
   {
      Set<String> required = new LinkedHashSet<>();

      for (String markedLink : markedLinks)
      {
         String link = markedLink;

         // Walk to the base. The guard is a belt-and-braces stop against a malformed tree; a cycle
         // here would hang the visualizer's session-changed callback on the JavaFX thread.
         for (int depth = 0; link != null && depth < 512; depth++)
         {
            String joint = parentJointOf.apply(link);

            if (joint != null)
               required.add(joint);

            link = parentLinkOf.apply(link);
         }
      }

      List<String> critical = new ArrayList<>();

      for (String unresolved : unresolvedJointNames)
      {
         if (required.contains(unresolved))
            critical.add(unresolved);
      }

      return critical;
   }
}
