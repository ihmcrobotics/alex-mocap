package us.ihmc.alexMocap.ghost;

import us.ihmc.euclid.tuple3D.interfaces.Tuple3DReadOnly;
import us.ihmc.euclid.orientation.interfaces.Orientation3DReadOnly;
import us.ihmc.euclid.referenceFrame.ReferenceFrame;
import us.ihmc.euclid.referenceFrame.interfaces.FrameQuaternionReadOnly;
import us.ihmc.euclid.referenceFrame.interfaces.FrameTuple3DReadOnly;
import us.ihmc.scs2.definition.robot.RigidBodyDefinition;
import us.ihmc.scs2.definition.robot.RobotDefinition;
import us.ihmc.scs2.definition.visual.ColorDefinition;
import us.ihmc.scs2.definition.visual.MaterialDefinition;
import us.ihmc.scs2.definition.visual.VisualDefinition;
import us.ihmc.scs2.definition.yoGraphic.YoGraphicDefinitionFactory;
import us.ihmc.scs2.definition.yoGraphic.YoGraphicRobotDefinition;
import us.ihmc.scs2.definition.yoGraphic.YoGraphicRobotDefinition.YoOneDoFJointStateDefinition;
import us.ihmc.scs2.definition.yoGraphic.YoGraphicRobotDefinition.YoRobotStateDefinition;
import us.ihmc.yoVariables.euclid.referenceFrame.YoFramePoint3D;
import us.ihmc.yoVariables.euclid.referenceFrame.YoFrameQuaternion;
import us.ihmc.yoVariables.registry.YoRegistry;
import us.ihmc.yoVariables.variable.YoDouble;

import java.util.ArrayList;
import java.util.List;

/**
 * The translucent cyan Alex drawn at the pose the markers reconstruct.
 * <p>
 * Ported from {@code AlexMocapGroundTruthTrack.MocapGhost}. Same construction, different consumer:
 * there it hangs off a simulation session, here off a {@code RemoteSession} that is mirroring a real
 * robot. The two rules below survive the move unchanged and are the ones worth not relearning.
 * </p>
 *
 * <h2>A YoGraphic, not a second robot</h2>
 * <p>
 * {@code addRobot} would hand the ghost to a physics engine and it would fall through the floor
 * between the ticks that pose it. {@link YoGraphicRobotDefinition} is pure visualisation: SCS2 reads
 * the pose out of YoVariables and draws meshes, and no dynamics ever touch it. In a remote session
 * {@code addRobot} is not even available -- there is no local session to add a robot to -- so this
 * is the only route regardless.
 * </p>
 *
 * <h2>The definition must be a copy</h2>
 * <p>
 * {@code Session.getRobotDefinitions()} hands back the instance the real robot is drawn from.
 * Recolouring it in place turns the real robot cyan.
 * </p>
 *
 * <h2>This class holds no policy</h2>
 * <p>
 * It is a sink. Whether the translation comes from mocap or from the real robot, and what happens
 * when the pelvis is refused, are decisions that live in {@link MocapGhostPipeline}, because they
 * depend on state this class has no business knowing about. The one thing it does enforce is that
 * NaN never reaches a YoVariable -- defence in depth, since a NaN pose does not merely draw wrong,
 * it propagates into the rendering transform and the ghost disappears for good.
 * </p>
 */
public class MocapGhostRobot
{
   /** The YoGraphic's name, and the handle for {@code removeYoGraphic} / {@code setYoGraphicVisible}. */
   public static final String GRAPHIC_NAME = "mocapGhost";

   /** Pale cyan at 35 % opacity, matching the simulation track's ghost and the offline visualizer's. */
   private static final ColorDefinition GHOST_COLOR = new ColorDefinition(0.35, 0.85, 0.95, 0.35);

   private final YoRegistry registry = new YoRegistry(GRAPHIC_NAME);
   private final RobotDefinition ghostDefinition;

   private final YoFramePoint3D position;
   private final YoFrameQuaternion orientation;
   private final YoDouble[] jointPositions;
   private final List<String> jointNames;

   private long refusedNonFinitePoseCount = 0;

   /**
    * @param sharedDefinition the session's own robot definition. Copied, never mutated.
    * @param jointNames       one-DoF joint names, in the order {@link #setJointPosition} indexes.
    * @param inertialFrame    the session's inertial frame, from {@code Session.getInertialFrame()}.
    *                         Not {@code ReferenceFrame.getWorldFrame()} -- SCS2 does not simulate or
    *                         visualise in Euclid's world frame, and mixing the two roots throws on
    *                         the first transform.
    */
   public MocapGhostRobot(RobotDefinition sharedDefinition, List<String> jointNames, ReferenceFrame inertialFrame)
   {
      this.jointNames = List.copyOf(jointNames);

      ghostDefinition = new RobotDefinition(sharedDefinition);
      ghostDefinition.setName(GRAPHIC_NAME);
      makeTranslucent(ghostDefinition, GHOST_COLOR);

      position = new YoFramePoint3D("mocapGhostPosition", inertialFrame, registry);
      orientation = new YoFrameQuaternion("mocapGhostOrientation", inertialFrame, registry);

      jointPositions = new YoDouble[this.jointNames.size()];

      for (int j = 0; j < this.jointNames.size(); j++)
         jointPositions[j] = new YoDouble("mocapGhost_" + this.jointNames.get(j), registry);
   }

   /**
    * Repaints every visual in one translucent colour.
    * <p>
    * Materials are <b>replaced</b>, never modified in place: a URDF visual may share one
    * {@code MaterialDefinition} instance between links, and mutating it would repaint whatever else
    * points at it -- including, via the copy's shared references, the real robot.
    * </p>
    */
   private static void makeTranslucent(RobotDefinition robotDefinition, ColorDefinition color)
   {
      for (RigidBodyDefinition body : robotDefinition.getAllRigidBodies())
      {
         for (VisualDefinition visual : body.getVisualDefinitions())
         {
            MaterialDefinition material = new MaterialDefinition(color);
            material.setDiffuseColor(color);
            visual.setMaterialDefinition(material);
         }
      }
   }

   /**
    * Builds the graphic.
    * <p>
    * Must be added to the visualizer <b>after</b> this ghost's registry has been attached to the
    * session, because the joint-position strings below are resolved against the visualizer's mirror
    * of the session registry. Resolving them before the variables exist yields a graphic that is
    * silently inert rather than one that reports a missing variable.
    * </p>
    */
   public YoGraphicRobotDefinition createYoGraphic()
   {
      List<YoOneDoFJointStateDefinition> jointStates = new ArrayList<>();

      for (int j = 0; j < jointNames.size(); j++)
      {
         // Full names, not short ones: SCS2 resolves these against the whole registry tree, and the
         // ghost's joint variables are named after joints the real robot also has.
         jointStates.add(new YoOneDoFJointStateDefinition(jointNames.get(j), jointPositions[j].getFullNameString()));
      }

      YoRobotStateDefinition state = new YoRobotStateDefinition();
      state.setRootJointPosition(YoGraphicDefinitionFactory.newYoTuple3DDefinition(position));
      state.setRootJointOrientation(YoGraphicDefinitionFactory.newYoQuaternionDefinition(orientation));
      state.setJointPositions(jointStates);

      YoGraphicRobotDefinition graphic = new YoGraphicRobotDefinition(ghostDefinition);
      graphic.setName(GRAPHIC_NAME);
      graphic.setRobotStateDefinition(state);
      graphic.setVisible(true);

      return graphic;
   }

   /** @return {@code false} and holds the previous value if the translation is not finite. */
   public boolean setPosition(Tuple3DReadOnly translation)
   {
      if (!Double.isFinite(translation.getX()) || !Double.isFinite(translation.getY()) || !Double.isFinite(translation.getZ()))
      {
         refusedNonFinitePoseCount++;
         return false;
      }

      position.set(translation);
      return true;
   }

   /**
    * Takes any orientation, not a quaternion specifically: the pose arrives as a
    * {@code RigidBodyTransform}, whose {@code getRotation()} is a rotation matrix.
    *
    * @return {@code false} and holds the previous value if the orientation is not finite.
    */
   public boolean setOrientation(Orientation3DReadOnly quaternion)
   {
      if (quaternion.containsNaN())
      {
         refusedNonFinitePoseCount++;
         return false;
      }

      orientation.set(quaternion);
      return true;
   }

   /**
    * Non-finite joint angles are held rather than written, for the same reason as the pose: a NaN
    * joint takes the whole subtree below it out of the render, so one bad encoder reading would
    * remove a leg rather than wiggle it.
    */
   public void setJointPosition(int jointIndex, double q)
   {
      if (Double.isFinite(q))
         jointPositions[jointIndex].set(q);
   }

   public int getJointCount()
   {
      return jointPositions.length;
   }

   public List<String> getJointNames()
   {
      return jointNames;
   }

   /** The ghost's own registry. Attach it to the session with {@code session.getRootRegistry().addChild(...)}. */
   public YoRegistry getRegistry()
   {
      return registry;
   }

   /** Where the ghost is being drawn. The same variables the YoGraphic reads. */
   public FrameTuple3DReadOnly getPosition()
   {
      return position;
   }

   /** How the ghost is oriented. Always mocap's answer; {@link MocapGhostPipeline} never pins this. */
   public FrameQuaternionReadOnly getOrientation()
   {
      return orientation;
   }

   public double getJointPosition(int jointIndex)
   {
      return jointPositions[jointIndex].getValue();
   }

   /** Exposed so a test can assert the source definition was not recoloured. */
   public RobotDefinition getGhostDefinition()
   {
      return ghostDefinition;
   }

   /** How often a non-finite pose or joint angle was refused. Should stay at zero. */
   public long getRefusedNonFinitePoseCount()
   {
      return refusedNonFinitePoseCount;
   }
}
