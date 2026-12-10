package us.ihmc.alexMocap.ghost;

import us.ihmc.euclid.transform.RigidBodyTransform;
import us.ihmc.euclid.transform.interfaces.RigidBodyTransformReadOnly;
import us.ihmc.scs2.definition.geometry.Box3DDefinition;
import us.ihmc.scs2.definition.visual.ColorDefinition;
import us.ihmc.scs2.definition.visual.MaterialDefinition;
import us.ihmc.scs2.definition.visual.VisualDefinition;

import java.util.ArrayList;
import java.util.List;

/**
 * Motive's calibrated floor, drawn where Motive says it is.
 *
 * <h2>Why this is worth drawing at all</h2>
 * <p>
 * The floor is the one part of the mocap world that was surveyed rather than estimated: Motive's
 * L-frame calibration puts {@code z = 0} on the ground, and that plane is the reference every
 * marker height is quoted against. Drawing it asserts exactly that and nothing more -- no plane
 * fitting, no inference from where the feet happen to be.
 * </p>
 *
 * <h2>The tilt is the whole point of the geometry</h2>
 * <p>
 * The grid is built at {@code z = 0} of the <b>Motive</b> frame and then carried into the
 * visualizer's inertial frame through {@code Wg}. Drawn at the visualizer's own {@code z = 0} it
 * would coincide with SCS2's world grid and silently hide the tilt; drawn through the frame chain
 * it visibly leans against that grid the moment the tilt is non-zero, which is the only way anyone
 * notices a floor that is 0.2° out.
 * </p>
 *
 * <h2>Amber means nobody measured it</h2>
 * <p>
 * A grid drawn from {@link us.ihmc.alexMocap.frames.TiltMeasurement#assumedLevel} is exactly as
 * crisp as one drawn from a precision level, and looks identical. So it is drawn amber instead of
 * grey. A guess has to look like a guess, or the picture launders it into a measurement.
 * </p>
 */
public class MotiveFloorVisual
{
   /** Grey for a measured floor. Faint on purpose: this is a reference, not a subject. */
   public static final ColorDefinition MEASURED_SLAB_COLOR = new ColorDefinition(0.55, 0.58, 0.62, 0.08);
   public static final ColorDefinition MEASURED_LINE_COLOR = new ColorDefinition(0.62, 0.66, 0.70, 0.30);

   /** Amber for an assumed one. The picture must not launder an assumption into a measurement. */
   public static final ColorDefinition ASSUMED_SLAB_COLOR = new ColorDefinition(0.95, 0.65, 0.10, 0.08);
   public static final ColorDefinition ASSUMED_LINE_COLOR = new ColorDefinition(1.00, 0.72, 0.15, 0.30);

   private static final double SLAB_THICKNESS = 0.001;
   private static final double LINE_WIDTH = 0.004;
   private static final double LINE_THICKNESS = 0.0012;

   private MotiveFloorVisual()
   {
   }

   /**
    * Builds the floor.
    * <p>
    * The returned instances must be <b>retained</b>: SCS2's environment manager keys its scene-graph
    * node map on the {@code VisualDefinition} instance, so {@code removeStaticVisual} only works on
    * the very objects that were added. Rebuilding an equal-looking list at teardown removes nothing
    * and leaves a second floor behind on the next session.
    * </p>
    *
    * @param motiveToInertial where Motive's {@code z = 0} plane sits in the session's inertial
    *                         frame. Get it with
    *                         {@code world.getMotiveWorld().getTransformToDesiredFrame(t, session.getInertialFrame())}.
    * @param halfExtentMetres half the grid's side length. 3 m covers a gantry volume.
    * @param spacingMetres    grid pitch. Ignored if it is not positive, leaving the bare slab.
    * @param tiltMeasured     false to draw the whole thing amber.
    */
   public static List<VisualDefinition> create(RigidBodyTransformReadOnly motiveToInertial,
                                               double halfExtentMetres,
                                               double spacingMetres,
                                               boolean tiltMeasured)
   {
      List<VisualDefinition> visuals = new ArrayList<>();

      if (!(halfExtentMetres > 0.0) || !Double.isFinite(halfExtentMetres))
         return visuals;

      ColorDefinition slabColor = tiltMeasured ? MEASURED_SLAB_COLOR : ASSUMED_SLAB_COLOR;
      ColorDefinition lineColor = tiltMeasured ? MEASURED_LINE_COLOR : ASSUMED_LINE_COLOR;

      double side = 2.0 * halfExtentMetres;

      visuals.add(box(motiveToInertial, 0.0, 0.0, side, side, SLAB_THICKNESS, slabColor));

      if (!(spacingMetres > 0.0) || !Double.isFinite(spacingMetres))
         return visuals;

      // Lines sit a hair above the slab so the two coplanar surfaces do not z-fight, which reads as
      // a flickering floor and gets blamed on the graphics driver.
      int lineCount = (int) Math.floor(halfExtentMetres / spacingMetres);

      for (int i = -lineCount; i <= lineCount; i++)
      {
         double offset = i * spacingMetres;

         visuals.add(box(motiveToInertial, 0.0, offset, side, LINE_WIDTH, LINE_THICKNESS, lineColor));
         visuals.add(box(motiveToInertial, offset, 0.0, LINE_WIDTH, side, LINE_THICKNESS, lineColor));
      }

      return visuals;
   }

   /**
    * One box, positioned in the Motive frame and then carried into the inertial frame.
    * <p>
    * The offset is applied <b>before</b> the transform, not after: a grid line 2 m out on a floor
    * tilted by θ is 2 sin θ above the inertial z = 0, and appending the offset afterwards would
    * flatten every line back onto a level plane and draw a level grid at a tilted pose -- which is
    * the one thing this visual exists not to do.
    * </p>
    */
   private static VisualDefinition box(RigidBodyTransformReadOnly motiveToInertial,
                                       double xInMotive,
                                       double yInMotive,
                                       double sizeX,
                                       double sizeY,
                                       double sizeZ,
                                       ColorDefinition color)
   {
      RigidBodyTransform pose = new RigidBodyTransform(motiveToInertial);
      pose.appendTranslation(xInMotive, yInMotive, 0.0);

      MaterialDefinition material = new MaterialDefinition(color);
      material.setDiffuseColor(color);

      return new VisualDefinition(pose, new Box3DDefinition(sizeX, sizeY, sizeZ), material);
   }
}
