package us.ihmc.alexMocap.ghost;

import javafx.animation.KeyFrame;
import javafx.animation.Timeline;
import javafx.application.Platform;
import javafx.beans.binding.Bindings;
import javafx.geometry.Insets;
import javafx.scene.control.Button;
import javafx.scene.control.CheckBox;
import javafx.scene.control.Label;
import javafx.scene.control.Separator;
import javafx.scene.control.TextField;
import javafx.scene.layout.HBox;
import javafx.scene.layout.Pane;
import javafx.scene.layout.VBox;
import javafx.scene.text.Font;
import javafx.scene.text.FontWeight;
import javafx.util.Duration;
import us.ihmc.alexMocap.ghost.MocapGhostPipeline.GhostState;
import us.ihmc.alexMocap.ghost.MocapGhostPipeline.PinMode;
import us.ihmc.scs2.sessionVisualizer.jfx.properties.YoDoubleProperty;
import us.ihmc.scs2.sessionVisualizer.jfx.properties.YoEnumAsStringProperty;

import java.nio.file.Path;
import java.util.List;
import java.util.function.Consumer;
import java.util.function.Supplier;

/**
 * The operator's side of the ghost: what it is doing, and the two things worth changing while it does.
 *
 * <h2>Intent travels through YoVariables, never through the pipeline</h2>
 * <p>
 * The pin-mode button writes a {@code YoEnumAsStringProperty}, which SCS2 pushes through
 * {@code LinkedYoVariable} into the session-side variable on the session's own thread. This class
 * holds no reference to {@link MocapGhostPipeline} and could not call it if it wanted to. That is
 * the same route the parent visualizer's startup buttons take, and it is why a click cannot land in
 * the middle of a tick.
 * </p>
 * <p>
 * The one exception is visibility, which is a rendering concern rather than pipeline state, so it
 * goes straight to {@code SessionVisualizerControls} on this thread.
 * </p>
 *
 * <h2>An assumed tilt has to look assumed</h2>
 * <p>
 * A floor nobody measured produces exactly the same crisp picture as one measured with a precision
 * level. So when the tilt is assumed this pane carries a red banner saying so, and quotes what the
 * assumption costs in millimetres of centre-of-mass height rather than describing it as a caveat.
 * </p>
 *
 * <h2>Scrubbing</h2>
 * <p>
 * Dragging the buffer slider writes buffer contents back into the session variables, so the pin-mode
 * button will appear to change by itself while scrubbing. That is SCS2 working correctly on a
 * variable that happens to be an input; it is noted here and in RUNNING.md so it is not diagnosed
 * twice.
 * </p>
 */
public class MocapGhostPane
{
   private static final Font HEADING_FONT = Font.font("System", FontWeight.BOLD, 13.0);
   private static final String BANNER_STYLE = "-fx-background-color: #b00020; -fx-text-fill: white; -fx-padding: 4 8 4 8;";
   private static final String DETAIL_STYLE = "-fx-text-fill: #555555;";

   private final VBox root = new VBox(6.0);

   private final Label stateLabel = new Label("Mocap ghost: not attached");
   private final Label tiltBanner = new Label();
   private final Label disagreementLabel = new Label();
   private final Label rawDisagreementLabel = new Label();
   private final Label yawDisagreementLabel = new Label();
   private final Label detailLabel = new Label();
   private final Label warningLabel = new Label();
   private final Button pinModeButton = new Button("Pin mode: —");

   private final Label captureLabel = new Label();
   private final Button poseCaptureButton = new Button("Capture pose");
   private final Button continuousCaptureButton = new Button("Record continuous");
   private final TextField captureNameField = new TextField("capture");

   /**
    * Polls the live recorder so the row count is on screen.
    * <p>
    * Rows are written on the session thread, one per arriving frame, so a press cannot report its
    * own result -- and an operator who cannot see the count has no way to tell "the button did
    * nothing" from "no markers are arriving". Both happen, and they need different fixes.
    * </p>
    */
   private final Timeline captureCounterPoll = new Timeline(new KeyFrame(Duration.millis(200.0), event -> updateCaptureCounter()));

   private Supplier<MocapCaptureRecorder> recorderSupplier;
   private MocapGhostConfiguration captureConfiguration;
   private CaptureStarter captureStarter;
   private Runnable captureStopper;
   private Runnable poseRequester;
   private boolean recording = false;
   private MocapCaptureRecorder.Mode recordingMode;
   private final CheckBox showGhostBox = new CheckBox("Show ghost");

   private YoEnumAsStringProperty<PinMode> pinModeProperty;
   private Consumer<Boolean> visibilitySetter;

   public MocapGhostPane()
   {
      stateLabel.setFont(HEADING_FONT);

      tiltBanner.setStyle(BANNER_STYLE);
      tiltBanner.setWrapText(true);
      tiltBanner.setVisible(false);
      tiltBanner.setManaged(false);

      rawDisagreementLabel.setStyle(DETAIL_STYLE);
      yawDisagreementLabel.setStyle(DETAIL_STYLE);

      detailLabel.setStyle(DETAIL_STYLE);
      detailLabel.setWrapText(true);

      warningLabel.setStyle("-fx-text-fill: #8a5a00;");
      warningLabel.setWrapText(true);
      warningLabel.setVisible(false);
      warningLabel.setManaged(false);

      pinModeButton.setOnAction(event -> cyclePinMode());
      pinModeButton.setDisable(true);

      showGhostBox.setSelected(true);
      showGhostBox.setDisable(true);
      showGhostBox.selectedProperty().addListener((observable, wasSelected, isSelected) ->
                                                  {
                                                     if (visibilitySetter != null)
                                                        visibilitySetter.accept(isSelected);
                                                  });

      captureLabel.setStyle(DETAIL_STYLE);
      captureLabel.setWrapText(true);
      captureNameField.setPromptText("capture name");

      poseCaptureButton.setOnAction(event -> onPoseCapture());
      continuousCaptureButton.setOnAction(event -> onContinuousCapture());
      setCaptureControlsEnabled(false);

      captureCounterPoll.setCycleCount(Timeline.INDEFINITE);

      root.setPadding(new Insets(8.0));
      root.getChildren().addAll(stateLabel,
                                tiltBanner,
                                pinModeButton,
                                showGhostBox,
                                disagreementLabel,
                                rawDisagreementLabel,
                                yawDisagreementLabel,
                                detailLabel,
                                warningLabel,
                                new Separator(),
                                new Label("Capture"),
                                captureNameField,
                                new HBox(6.0, poseCaptureButton, continuousCaptureButton),
                                captureLabel);
   }

   public Pane getPane()
   {
      return root;
   }

   /**
    * Wires the pane to a ghost that just came up.
    * <p>
    * Called from the session-changed callback, after the pipeline's registry is attached, so the
    * properties below resolve against variables that exist.
    * </p>
    *
    * @param visibilitySetter what to call when the operator toggles the ghost. Given rather than
    *                         taken so this class does not need {@code SessionVisualizerControls}.
    */
   public void bind(MocapGhostConfiguration configuration,
                    YoEnumAsStringProperty<PinMode> pinMode,
                    YoEnumAsStringProperty<GhostState> ghostState,
                    YoDoubleProperty mocapMinusRobotMagnitude,
                    YoDoubleProperty rawMocapMinusRobotMagnitude,
                    YoDoubleProperty yawDisagreementDegrees,
                    YoDoubleProperty rawYawDisagreementDegrees,
                    Consumer<Boolean> visibilitySetter,
                    CaptureStarter captureStarter,
                    Runnable captureStopper,
                    Runnable poseRequester,
                    Supplier<MocapCaptureRecorder> recorderSupplier)
   {
      runOnFxThread(() ->
                    {
                       this.pinModeProperty = pinMode;
                       this.visibilitySetter = visibilitySetter;
                       this.captureConfiguration = configuration;
                       this.captureStarter = captureStarter;
                       this.captureStopper = captureStopper;
                       this.poseRequester = poseRequester;
                       this.recorderSupplier = recorderSupplier;
                       setCaptureControlsEnabled(captureStarter != null);

                       unbindLabels();

                       if (ghostState != null)
                          stateLabel.textProperty().bind(Bindings.createStringBinding(() -> "Mocap ghost: " + ghostState.getValue(), ghostState));
                       else
                          stateLabel.setText("Mocap ghost: attached");

                       if (mocapMinusRobotMagnitude != null)
                          disagreementLabel.textProperty()
                                           .bind(Bindings.createStringBinding(() -> String.format("mocap - robot: %.4f m", mocapMinusRobotMagnitude.get()),
                                                                              mocapMinusRobotMagnitude));
                       else
                          disagreementLabel.setText("");

                       if (rawMocapMinusRobotMagnitude != null)
                          rawDisagreementLabel.textProperty()
                                              .bind(Bindings.createStringBinding(() -> String.format("raw (pre-registration): %.4f m",
                                                                                                       rawMocapMinusRobotMagnitude.get()),
                                                                                 rawMocapMinusRobotMagnitude));
                       else
                          rawDisagreementLabel.setText("");

                       if (yawDisagreementDegrees != null && rawYawDisagreementDegrees != null)
                          yawDisagreementLabel.textProperty()
                                              .bind(Bindings.createStringBinding(() -> String.format("yaw: %.2f deg (raw %.2f deg)",
                                                                                                       yawDisagreementDegrees.get(),
                                                                                                       rawYawDisagreementDegrees.get()),
                                                                                 yawDisagreementDegrees,
                                                                                 rawYawDisagreementDegrees));
                       else
                          yawDisagreementLabel.setText("");

                       if (pinMode != null)
                       {
                          pinModeButton.textProperty().bind(Bindings.createStringBinding(() -> "Pin mode: " + pinMode.getValue(), pinMode));
                          pinModeButton.setDisable(false);
                       }

                       showGhostBox.setDisable(visibilitySetter == null);
                       showGhostBox.setSelected(true);

                       showTilt(configuration);
                       showDetails(configuration);
                       showWarnings(configuration == null ? List.of() : configuration.warnings());
                    });
   }

   /** What {@link MocapGhostSession} hands the pane so a button can start a recording. */
   public interface CaptureStarter
   {
      boolean start(Path directory, String name, MocapCaptureRecorder.Mode mode);
   }

   /**
    * Wires the capture controls. Available with or without a calibration.
    * <p>
    * Deliberately separate from {@link #bind}: before a calibration exists there is no ghost to
    * bind, and recording is the only thing that can usefully happen -- it is how the capture set the
    * calibration will be solved from gets made in the first place.
    * </p>
    */
   public void bindCaptureOnly(MocapGhostConfiguration configuration,
                               CaptureStarter starter,
                               Runnable stopper,
                               Runnable poseRequest,
                               Supplier<MocapCaptureRecorder> recorderSupplier)
   {
      runOnFxThread(() ->
                    {
                       unbindLabels();

                       this.captureConfiguration = configuration;
                       this.recorderSupplier = recorderSupplier;
                       this.captureStarter = starter;
                       this.captureStopper = stopper;
                       this.poseRequester = poseRequest;

                       stateLabel.setText("Mocap ghost: CAPTURE ONLY");
                       pinModeButton.setText("Pin mode: —");
                       pinModeButton.setDisable(true);
                       showGhostBox.setDisable(true);
                       disagreementLabel.setText("");
                       rawDisagreementLabel.setText("");
                       yawDisagreementLabel.setText("");

                       detailLabel.setText(configuration == null ? "" : String.valueOf(configuration.disabledReason()));

                       tiltBanner.setVisible(false);
                       tiltBanner.setManaged(false);

                       showWarnings(configuration == null ? List.of() : configuration.warnings());
                       setCaptureControlsEnabled(true);
                       captureLabel.setText("Not recording. \"Capture pose\" writes one row per press -- that is what a calibration capture set is. "
                                            + "\"Record continuous\" logs every frame, for sigma and G1.");
                    });
   }

   private void setCaptureControlsEnabled(boolean enabled)
   {
      poseCaptureButton.setDisable(!enabled);
      continuousCaptureButton.setDisable(!enabled);
      captureNameField.setDisable(!enabled);
   }

   private void onPoseCapture()
   {
      if (captureStarter == null)
         return;

      if (!recording)
      {
         if (!captureStarter.start(captureDirectory(), captureNameField.getText(), MocapCaptureRecorder.Mode.POSE))
            return;

         recording = true;
         recordingMode = MocapCaptureRecorder.Mode.POSE;
         captureCounterPoll.play();
         continuousCaptureButton.setDisable(true);
         poseCaptureButton.setText("Capture pose (stop below)");
         continuousCaptureButton.setText("Stop and write");
         continuousCaptureButton.setDisable(false);
      }

      if (poseRequester != null)
         poseRequester.run();

      captureLabel.setText("POSE capture recording to " + captureDirectory().resolve(captureNameField.getText()) + ".*.csv -- "
                           + "move the robot to a new configuration and press again. Stop to write the encoder CSV.");
   }

   private void onContinuousCapture()
   {
      if (captureStarter == null)
         return;

      if (recording)
      {
         if (captureStopper != null)
            captureStopper.run();

         recording = false;
         recordingMode = null;
         captureCounterPoll.stop();
         poseCaptureButton.setText("Capture pose");
         continuousCaptureButton.setText("Record continuous");
         setCaptureControlsEnabled(true);
         captureLabel.setText("Stopped. Both CSVs are written; the encoder log only exists on disk after a stop.");
         return;
      }

      if (!captureStarter.start(captureDirectory(), captureNameField.getText(), MocapCaptureRecorder.Mode.CONTINUOUS))
         return;

      recording = true;
      recordingMode = MocapCaptureRecorder.Mode.CONTINUOUS;
      captureCounterPoll.play();
      poseCaptureButton.setDisable(true);
      continuousCaptureButton.setText("Stop and write");
      captureLabel.setText("CONTINUOUS recording -- a frame log for sigma and G1, NOT a calibration capture set. "
                           + "CalibrationRunner turns every row into one capture.");
   }

   /**
    * The row count, the refusals, and the clock skew, twice a second.
    * <p>
    * The count is the only thing that distinguishes a press that did nothing from a stream that is
    * not arriving, and the skew is the only warning that the two clocks are on different epochs --
    * which makes the pairing meaningless and is otherwise invisible until calibration time.
    * </p>
    */
   private void updateCaptureCounter()
   {
      MocapCaptureRecorder recorder = recorderSupplier == null ? null : recorderSupplier.get();

      if (recorder == null)
         return;

      captureLabel.setText(String.format("%s: %d rows, %d refused, clock skew %.3f s%n%s",
                                         recorder.getMode(),
                                         recorder.getRowsWritten(),
                                         recorder.getRefusedRows(),
                                         recorder.getLastSkewSeconds(),
                                         recorder.getMocapFile()));
   }

   /**
    * Beside the configuration, so a capture lands next to the labelling it was recorded against.
    * <p>
    * Not the working directory: Gradle forks a JavaExec somewhere nobody chose, and a capture set
    * you cannot find afterwards is a capture set you take again.
    * </p>
    */
   private Path captureDirectory()
   {
      return captureConfiguration != null ? captureConfiguration.captureDirectory() : Path.of(System.getProperty("user.dir"));
   }

   /** The ghost is gone: a session ended, or it never came up. {@code reason} is shown verbatim. */
   public void setDisabled(String reason)
   {
      runOnFxThread(() ->
                    {
                       unbindLabels();

                       pinModeProperty = null;
                       visibilitySetter = null;

                       stateLabel.setText("Mocap ghost: DISABLED");
                       pinModeButton.setText("Pin mode: —");
                       pinModeButton.setDisable(true);
                       showGhostBox.setDisable(true);
                       disagreementLabel.setText("");
                       rawDisagreementLabel.setText("");
                       yawDisagreementLabel.setText("");

                       detailLabel.setText(reason == null ? "" : reason);

                       tiltBanner.setVisible(false);
                       tiltBanner.setManaged(false);
                       warningLabel.setVisible(false);
                       warningLabel.setManaged(false);
                    });
   }

   private void unbindLabels()
   {
      stateLabel.textProperty().unbind();
      disagreementLabel.textProperty().unbind();
      rawDisagreementLabel.textProperty().unbind();
      yawDisagreementLabel.textProperty().unbind();
      pinModeButton.textProperty().unbind();
   }

   /**
    * Cycles AUTO → PINNED → FREE.
    * <p>
    * A cycling button rather than a combo box because it is one click from any state, and at the
    * gantry the operator's other hand is on an e-stop.
    * </p>
    */
   private void cyclePinMode()
   {
      if (pinModeProperty == null)
         return;

      PinMode current;

      try
      {
         current = PinMode.valueOf(pinModeProperty.getValue());
      }
      catch (RuntimeException e)
      {
         current = PinMode.AUTO;
      }

      PinMode[] modes = PinMode.values();
      pinModeProperty.set(modes[(current.ordinal() + 1) % modes.length].name());
   }

   private void showTilt(MocapGhostConfiguration configuration)
   {
      boolean assumed = configuration != null && !configuration.isWorldTiltMeasured();

      if (assumed)
      {
         // The cost as a number, not as a caveat. 0.9 m is roughly Alex's standing CoM height, so
         // this is what the unmeasured floor is worth in the quantity the ghost exists to check.
         double comHeightErrorMillimetres = 1000.0 * configuration.worldTilt().getComHeightError(0.9);

         tiltBanner.setText(String.format("WORLD TILT: ASSUMED LEVEL — nobody measured the floor. "
                                          + "Worth up to %.1f mm of CoM height at 0.9 m. The floor grid is drawn amber for the same reason.",
                                          comHeightErrorMillimetres));
      }

      tiltBanner.setVisible(assumed);
      tiltBanner.setManaged(assumed);
   }

   private void showDetails(MocapGhostConfiguration configuration)
   {
      if (configuration == null || !configuration.isEnabled())
      {
         detailLabel.setText("");
         return;
      }

      detailLabel.setText(configuration.calibrationPath() + "\n" + configuration.labelingPath() + "\ntopic " + configuration.topicName() + " · "
                          + configuration.calibration().getLinkNames().size() + " marked links · " + configuration.labeling().getLabelledCount()
                          + " labelled markers\n" + configuration.worldTilt());
   }

   private void showWarnings(List<String> warnings)
   {
      boolean any = warnings != null && !warnings.isEmpty();

      if (any)
         warningLabel.setText("• " + String.join("\n• ", warnings));

      warningLabel.setVisible(any);
      warningLabel.setManaged(any);
   }

   /**
    * Runs now if this already is the JavaFX thread, and defers otherwise.
    * <p>
    * Not an unconditional {@code runLater}: the session-changed callback already runs on the FX
    * thread, and deferring there would let a teardown and the rebuild that follows it queue in an
    * order the caller did not write.
    * </p>
    */
   private static void runOnFxThread(Runnable runnable)
   {
      if (Platform.isFxApplicationThread())
         runnable.run();
      else
         Platform.runLater(runnable);
   }
}
