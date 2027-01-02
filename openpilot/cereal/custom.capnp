using Cxx = import "/include/c++.capnp";
$Cxx.namespace("cereal");
using Car = import "/car.capnp";

@0xb526ba661d550a59;

# custom.capnp: a home for empty structs reserved for custom forks
# These structs are guaranteed to remain reserved and empty in mainline
# cereal, so use these if you want custom events in your fork.

# DO rename the structs
# DON'T change the identifier (e.g. @0x81c2f05a394cf4af)

struct StarPilotCarControl @0x81c2f05a394cf4af {
  hudControl @0 :HUDControl;
  steeringLimitInfo @1 :SteeringLimitInfo;

  struct HUDControl {
    audibleAlert @0 :AudibleAlert;

    enum AudibleAlert {
      none @0;

      engage @1;
      disengage @2;
      refuse @3;

      warningSoft @4;
      warningImmediate @5;

      prompt @6;
      promptRepeat @7;
      promptDistracted @8;

      # Random Events
      angry @9;
      continued @10;
      dejaVu @11;
      doc @12;
      fart @13;
      firefox @14;
      goat @15;
      hal9000 @16;
      mail @17;
      nessie @18;
      noice @19;
      startup @20;
      thisIsFine @21;
      uwu @22;
    }
  }

  struct SteeringLimitInfo {
    valid @0 :Bool;
    modelLimitErrorDeg @1 :Float32;
    resumeLimitErrorDeg @2 :Float32;
    cooperativeLimitErrorDeg @3 :Float32;
    cooperativeOffsetDeg @4 :Float32;
    monoTime @5 :UInt64;
    combinedLimitErrorDeg @6 :Float32;
  }

  navigation @2 :Navigation;

  struct Navigation {
  sessionId @0 :Text;
    frameMonoTime @1 :UInt64;
    startedMonoTime @2 :UInt64;
    revision @3 :Text;
    enabled @4 :Bool;
    status @5 :Text;
    destinationName @6 :Text;
    instruction @7 :Instruction;
    route @8 :List(Coordinate);
    nextManeuver @9 :Instruction;
    locationMonoTime @10 :UInt64;
    controlValid @11 :Bool;

    struct Coordinate {
      latitude @0 :Float64;
      longitude @1 :Float64;
    }
    struct Instruction {
      text @0 :Text;
      maneuverType @1 :Text;
      maneuverModifier @2 :Text;
      distanceMeters @3 :Float32;
      remainingDistanceMeters @4 :Float32;
      remainingDurationSeconds @5 :Float32;
      lanes @6 :List(Lane);
    }
    struct Lane {
      active @0 :Bool;
      directions @1 :List(Text);
      activeDirection @2 :Text;
    }
    version @12 :UInt16;
  }

  phoneGps @3 :StarPilotCarState.Gps;  # sourceMonoTime is comma receive time minus the phone's fix age


  struct PreapRadarStartup {
    version @0 :UInt16;
    kind @1 :UInt16;
    carParamsSha256 @2 :Data;
    safetyModel @3 :UInt16;
    safetyParam @4 :UInt16;
    lateralOffset @5 :Float32;
    upsideDown @6 :Bool;  # NAPRadarUpsideDown; absent in older records = false
    ignoreHwFail @7 :Bool;  # Ignore Radar Hardware Fault; absent in older records = false
  }

  struct PreapPedalStartup {
    version @0 :UInt16;
    kind @1 :UInt16;
    carParamsSha256 @2 :Data;
    safetyModel @3 :UInt16;
    safetyParam @4 :UInt16;
    factor @5 :Float32;  # original DI units per physical pedal unit
    zero @6 :Float32;  # original physical pedal unit offset
    pedalBus @7 :UInt16;
    sourceMonoTime @8 :UInt64;  # CLOCK_MONOTONIC ns from actual Card startup
  }
}
struct StarPilotCarParams @0xaedffd8f31e7b55d {
  alternativeExperience @0 :Int16;
  canUsePedal @1 :Bool;
  canUseSDSU @2 :Bool;
  flags @3 :UInt32;
  isHDA2 @4 :Bool;
  openpilotLongitudinalControlDisabled @5 :Bool;
  safetyConfigs @6 :List(SafetyConfig);
  pcmCruiseSpeed @7 :Bool = true;
  redneckCruiseAvailable @8 :Bool;

  struct SafetyConfig {
    safetyParam @0 :UInt16;
  }

  learning @9 :AutoSteeringLearning;

  struct AutoSteeringLearning {
    version @0 :UInt16;
    status @1 :Status;
    reason @2 :Text;
    identity @3 :Identity;
    session @4 :Text;
    sequence @5 :UInt64;
    observedMonoTime @6 :UInt64;  # MONOTONIC, separate from Event BOOTTIME.
    validUntilMonoTime @7 :UInt64;
    sourceWindowStartMonoTime @8 :UInt64;
    sourceWindowEndMonoTime @9 :UInt64;
    family @10 :Family;
    latAccelFactor @11 :Float64;
    acceptancePolicyId @12 :Text;
    trainWindows @13 :UInt32;
    heldoutWindows @14 :UInt32;
    trainBaselineLoss @15 :Float64;
    trainCandidateLoss @16 :Float64;
    heldoutBaselineLoss @17 :Float64;
    heldoutCandidateLoss @18 :Float64;

    enum Status { unavailable @0; collecting @1; candidate @2; rejected @3; qualifiedFit @4; }
    enum Family { none @0; linearFactor @1; runtimeProfile @2; }
    runtimeProfile @19 :AutomaticRuntimeProfile;
    sourceReceipt @20 :AutomaticLearningSourceReceipt;
    centreApplicationWitness @21 :CentreApplicationWitness;
    struct Identity {
      vehicle @0 :Text;
      brand @1 :Text;
      controller @2 :Text;
      policy @3 :Text;
      profile @4 :Text;
      conversionVersion @5 :Text;
      firmwareSha256 @6 :Text;
      basis @7 :List(Float64);
      baselineSha256 @8 :Text;
      preferenceSha256 @9 :Text;
      resetGeneration @10 :Text;
      controllerRevision @11 :Text;
    }
  }
}

struct StarPilotCarState @0xf35cc4560bbf6ec2 {
  accelPressed @0 :Bool;
  alwaysOnLateralEnabled @1 :Bool;
  brakeLights @2 :Bool;
  dashboardSpeedLimit @3 :Float32;
  decelPressed @4 :Bool;
  distancePressed @5 :Bool;
  distanceLongPressed @6 :Bool;
  distanceVeryLongPressed @7 :Bool;
  ecoGear @8 :Bool;
  forceCoast @9 :Bool;
  isParked @10 :Bool;
  pauseLateral @11 :Bool;
  pauseLongitudinal @12 :Bool;
  sportGear @13 :Bool;
  trafficModeEnabled @14 :Bool;
  gasStack @15 :Bool;  # Compatibility with older StarPilot payloads
  modePressed @16 :Bool;
  customPressed @17 :Bool;
  alwaysOnLateralAllowed @18 :Bool;
  dashboardStopSign @19 :UInt8;  # 0 = no signal / platform doesn't publish
  cancelPressed @20 :Bool;
  cancelLongPressed @21 :Bool;
  cancelVeryLongPressed @22 :Bool;
  pedalMaxRegen @23 :Bool;  # pedal at max regen, driver should use brake for more decel
  pedalLongActive @24 :Bool;  # Pre-AP pedal longitudinal mode is active (enableLongControl)
  teslaCCEngaged @25 :Bool;  # rising edge of stock Tesla CC engaging (no-pedal mode)
  teslaCCDisengaged @26 :Bool;  # falling edge of stock Tesla CC
  teslaCCNotArmed @27 :Bool;  # lateral engaged but DI_cruiseState != STANDBY/ENABLED
  accelHardCruise @28 :Bool;  # current/releasing accel cruise button came from GM hard-press signal
  decelHardCruise @29 :Bool;  # current/releasing decel cruise button came from GM hard-press signal
  pulseAndGlide @30 :Bool;  # developer-only wheel-button pulse-and-glide mode is enabled
  gps @31 :Gps;
  lateralAuthorityUnavailable @32 :Bool;
  sourceCarStateMonoTime @33 :UInt64;
  appliedEvidence @34 :LearningAppliedEvidence;
  fordLearningEvidence @35 :FordLearningEvidence;
  learningApplication @36 :LearningApplication;
  feedbackPublication @37 :FeedbackPublication;
  steeringLimitInfo @39 :StarPilotCarControl.SteeringLimitInfo;
  toyotaCruise @38 :ToyotaCruise;
  gmRegenGear @40 :Bool;
  toyotaDashGap @41 :UInt8;  # 0 unavailable, 1 far, 2 medium, 3 close
  toyotaRadarBrakeHold @42 :Bool;  # paired carState is in the brake-only Prius radar hold
  preapRadarStatus @43 :UInt8;  # Tesla pre-AP radar: 0 = leads available, 1 = points withheld, 2 = radar silent
  preapFollowDial @44 :UInt8;  # Tesla pre-AP cruise-stalk distance dial: 1..7, 0 = not reported

  struct ToyotaCruise {
    version @0 :UInt16;
    status @1 :Text;
    targetKph @2 :Float32;
    nativeKph @3 :Float32;
    nativeClusterKph @4 :Float32;
    sessionId @5 :Text;
    acceptedMonoTime @6 :UInt64;
    approvedTargetMps @7 :Float32;
  }

  struct Gps {
    sourceMonoTime @0 :UInt64;  # CAN observation converted to CLOCK_MONOTONIC
    latitude @1 :Float64;
    longitude @2 :Float64;
    altitude @3 :Float64;
    speed @4 :Float32;
    bearingDeg @5 :Float32;
    horizontalAccuracy @6 :Float32;
    verticalAccuracy @7 :Float32;
    bearingAccuracyDeg @8 :Float32;
    speedAccuracy @9 :Float32;
    unixTimestampMillis @10 :Int64;
    hasFix @11 :Bool;
    vNED @12 :List(Float32);
  }

  struct FeedbackPublication {
    version @0 :UInt16;
    cardSession @1 :Data; # Exactly16 bytes, never default-empty proof.
    publicationSequence @2 :UInt64;
    publicationMonoTime @3 :UInt64;
    sourceCarStateMonoTime @4 :UInt64; # Held AppliedEvidence.state_ns.
    outputKnown @5 :Bool;
    outputControlMonoTime @6 :UInt64;
    outputApplyMonoTime @7 :UInt64;
    outputNativeIdentity @8 :Text; # Optional reference only; child verifies original native proof.
    outputCarrierSequence @9 :UInt64; # Held AppliedEvidence.carrier_frame, NOT a local apply serial.
    reportedTorque @10 :Float32;
    outputValid @11 :Bool; # Exact CO Event.valid, not held evidence validity.
    coBodySha256 @12 :Data; # Exactly32 bytes.
    applyEvidenceSha256 @13 :Data; # Exactly32 bytes when known; empty when unknown.
    sourceEpoch @14 :Text;
    cpSha256 @15 :Text;
    carrierObservedMonoTime @16 :UInt64; # Exact held carrier receipt; never CO/apply relabel.
  }
}

struct StarPilotLongitudinalPlan @0xda96579883444c35 {
  version @0 :UInt16;
  sourcePlanMonoTime @1 :UInt64;
  modelMonoTime @2 :UInt64;
  driveStartMonoTime @3 :UInt64;
  forceStopHolding @4 :Bool;
  forceStopBraking @5 :Bool;
  forceStopEpisodeMonoTime @6 :UInt64;
  departureAlertKind @7 :UInt8; # 0: none, 1: green-light advisory, 2: lead departing
  departureAlertMonoTime @8 :UInt64; # Original advisory model-source timestamp, ns
  extraBoostMps2 @9 :Float32;
  # Fork fields. They were @5/@6 before the 2026-11-21 merge and @9/@10 before the 2026-12-09 7.1 merge, when
  # upstream took those ordinals: logs recorded before either decode them as upstream fields.
  accelLimitMin @10 :Float32;  # m/s^2, the cruise accel floor in force this cycle (post profile/toggle overrides)
  accelLimitMax @11 :Float32;  # m/s^2, the cruise accel ceiling in force this cycle
}

struct SlcState @0xa1680744031fdb2d {
  # Retain the historical model-status fields for log compatibility.
  slotId @0 :Text;
  slotName @1 :Text;
  variant @2 :Text;
  variantLabel @3 :Text;
  reason @4 :Text;
  wallTimeNanos @5 :UInt64;

  sessionId @6 :Text;
  frameMonoTime @7 :UInt64;
  enabled @8 :Bool;
  displayOnly @9 :Bool;
  observationKind @10 :Text;
  source @11 :Text;
  speedLimit @12 :Float32; # m/s, meaningful only for a valid observation
  acceptedSpeedLimit @13 :Float32; # m/s, meaningful only when hasAccepted is true
  hasAccepted @14 :Bool;
  offset @15 :Float32; # m/s
  effectiveCap @16 :Float32; # m/s, meaningful only when hasCeiling is true
  hasCeiling @17 :Bool;
  pendingSpeedLimit @18 :Float32; # m/s, meaningful only when hasPending is true
  hasPending @19 :Bool;
  decisionId @20 :UInt64;
  presentationId @21 :UInt64;
  status @22 :Text;
  actionSequenceId @23 :UInt64;
  actionStatus @24 :Text;
  sourceProducerSessionId @25 :Text;
  sourceEpisode @26 :UInt32;
  sourceObservedMonoTime @27 :UInt64;
  sourceValidUntilMonoTime @28 :UInt64;
  commandId @29 :UInt64;
  commandStatus @30 :Text;
  # Independently qualified diagnostics from the same plannerd publisher.
  # Existing SLC fields keep their meaning when the curve runtime is present.
  curve @31 :CurveState;
  # Saved conditional-mode proposal from this plannerd cycle. Consumers must
  # independently join it to live authority and the current saved revision.
  conditionalMode @32 :ConditionalModeState;
  # Exact Ioniq physical media intent, accepted by this planner only while
  # its original source and current longitudinal authority remain qualified.
  trafficMode @33 :TrafficModeState;
  switchbackMode @34 :SwitchbackModeState;
  # Presentation metadata only; planner/control consumers retain existing fields.
  acceptedSource @35 :Text;
  pendingSource @36 :Text;
  effectiveClusterTarget @37 :Float32; # m/s in the selected-cruise cluster coordinate
  hasEffectiveClusterTarget @38 :Bool;
  isLimitingMaxSet @39 :Bool; # adjusted limit at or below SET, in displayed units
  driverOverrideActive @40 :Bool;
  # Presentation only. Qualified source observations from this publisher cycle;
  # consumers use the outer session and frame freshness, never these rows for control.
  sourceReadings @41 :List(SourceReading);
  acceptedAdjustedLimit @42 :Float32;
  hasAcceptedAdjustedLimit @43 :Bool;
  pendingAdjustedLimit @44 :Float32;
  hasPendingAdjustedLimit @45 :Bool;
  presentationAdjustedLimit @46 :Float32;
  hasPresentationAdjustedLimit @47 :Bool;
  overrideBasis @48 :Text; # none/pedal/persistent/wheel; qualified contribution only
  retainedOverride @49 :Bool;
  commandActionSequenceId @50 :UInt64; # UI sequence that issued this command
  automaticAdoptionPending @51 :Bool;
  pendingSinceMonoTime @52 :UInt64;
  # Presentation only; zero means no limit received in this session.
  lastReceivedSpeedLimit @53 :Float32;
  lastReceivedSource @54 :Text;
  lastReceivedAdjustedLimit @55 :Float32;
  acceptedMonoTime @56 :UInt64;
  # Qualified adoption proposal; the current displayed observation stays above.
  upcomingSpeedLimit @57 :Float32;
  upcomingBoundaryId @58 :Text;
  acceptedIsPreview @59 :Bool; # a temporary ceiling, ineligible for initializing SET
  wheelOverrideSince @60 :UInt64; # nonzero while a wheel tap may cross the current adjusted limit
  wheelAdoptMonoTime @61 :UInt64; # Card's original wheel event timestamp, only on the approval frame
  wheelAdoptTargetMps @62 :Float32; # exact adjusted SET approved for that event
  struct SourceReading {
    source @0 :Text;
    enabled @1 :Bool;
    observationKind @2 :Text; # valid/absent/stale/unknown; numeric defaults are not readings
    speedLimit @3 :Float32; # raw m/s only when observationKind is valid
  }

  struct SwitchbackModeState {
    version @0 :UInt16;
    sessionId @1 :Text;
    sequence @2 :UInt64;
    observedMonoTime @3 :UInt64;
    validUntilMonoTime @4 :UInt64;
    driveStartMonoTime @5 :UInt64;
    requested @6 :Bool;
    effective @7 :Bool;
    sourceCarControlMonoTime @8 :UInt64;
  }

  struct TrafficModeState {
    version @0 :UInt16;
    sessionId @1 :Text;
    sequence @2 :UInt64;
    observedMonoTime @3 :UInt64;
    validUntilMonoTime @4 :UInt64;
    driveStartMonoTime @5 :UInt64;
    sourceEpoch @6 :UInt64;
    sourceBootTime @7 :UInt64;
    accepted @8 :Bool;
    effective @9 :Bool;
    reason @10 :Text;
    settingsFingerprint @11 :Text;
    buttonMapFingerprint @12 :Text;
    profileTargetReady @13 :Bool;
    profileReason @14 :Text;
    controllerSource @15 :Bool;
  }

  struct CurveState {
    version @0 :UInt16;
    sessionId @1 :Text;
    sequence @2 :UInt64;
    observedMonoTime @3 :UInt64;
    validUntilMonoTime @4 :UInt64;
    modelMonoTime @5 :UInt64;
    configured @6 :Bool;
    documentValid @7 :Bool;
    hasCandidate @8 :Bool;
    candidateMps @9 :Float32;
    hasCeiling @10 :Bool;
    ceilingMps @11 :Float32;
    applied @12 :Bool;
    controlling @13 :Bool;
    training @14 :Bool;
    calibrationProgress @15 :Float32; # percent, 0..100
    comfortAccel @16 :Float32;
    bindingDistance @17 :Float32;
    reason @18 :Text;
    plannerStatus @19 :Text;
    persistenceStatus @20 :Text;
    glow @21 :Bool;
    curveOnly @22 :Bool;
    hasRoadCurvature @23 :Bool;
    roadCurvature @24 :Float32; # 1/m, diagnostic prediction for display
  }

  struct ConditionalModeState {
    version @0 :UInt16;
    sessionId @1 :Text;
    sequence @2 :UInt64;
    observedMonoTime @3 :UInt64;
    validUntilMonoTime @4 :UInt64;
    driveStartMonoTime @5 :UInt64;
    modelMonoTime @6 :UInt64;
    carStateMonoTime @7 :UInt64;
    settingsRevision @8 :UInt64;
    settingsFingerprint @9 :Text;
    choice @10 :Choice;
    hasOverride @11 :Bool;
    experimental @12 :Bool;
    status @13 :Text;
    reason @14 :Text;
    statusCode @15 :UInt16;
    # Informational CEM stop scene, not a mode request or braking authority.
    perceivedStop @16 :Bool;

    enum Choice {
      stock @0;
      conditionalExperimental @1;
      conditionalChill @2;
    }
  }
}

struct SlcAction @0x9ccdc8676701b412 {
  sessionId @0 :Text;
  sequenceId @1 :UInt64;
  decisionId @2 :UInt64;
  presentationId @3 :UInt64;
  kind @4 :Kind;
  conditionalManual @5 :ConditionalManualAction;
  controllerCruise @6 :ControllerCruiseAction;
  controllerMode @7 :ControllerCruiseAction;
  wheelAdoptMonoTime @8 :UInt64; # original timestamp of a qualified Adopt Speed Limit wheel event

  struct ControllerCruiseAction {
    version @0 :UInt16;
    sessionId @1 :Text;
    sequence @2 :UInt64;
    observedMonoTime @3 :UInt64;
    validUntilMonoTime @4 :UInt64;
    driveStartMonoTime @5 :UInt64;
    carFingerprint @6 :Text;
    sourceCarControlMonoTime @7 :UInt64;
    actionCode @8 :UInt8;
    buttonKey @9 :Text;
    sourceCarStateMonoTime @10 :UInt64;
    carParamsFingerprint @11 :Text;
    targetSpeedMps @12 :Float32;
    stepUnits @13 :Int8; # Tesla scroll: +-1 display unit, or +-5 to the next multiple of five
    sourceTeslaGesture @14 :TeslaGesture; # optional Tesla wheel-gesture provenance; never an action
  }

  struct TeslaGesture {
    version @0 :UInt16;
    workerSession @1 :Text;
    sequence @2 :UInt64;
    sourceCanBootTime @3 :UInt64;
    sourceCanFrameIndex @4 :UInt16;
    name @5 :Text;
    fast @6 :Bool;
    assignmentsHash @7 :Text;
    vehicleHash @8 :Text;
    driveStartMonoTime @9 :UInt64;
  }

  struct ConditionalManualAction {
    version @0 :UInt16;
    sessionId @1 :Text;
    sequence @2 :UInt64;
    observedMonoTime @3 :UInt64;
    validUntilMonoTime @4 :UInt64;
    driveStartMonoTime @5 :UInt64;
    settingsFingerprint @6 :Text;
    choice @7 :SlcState.ConditionalModeState.Choice;
    plannerSessionId @8 :Text;
    sourceCarStateMonoTime @9 :UInt64;
    sourceSelfdriveStateMonoTime @10 :UInt64;
    expectedManualCode @11 :UInt8;
    expectedExperimental @12 :Bool;
  }

  enum Kind {
    unknown @0;
    accept @1;
    reject @2;
    adopt @3;
    conditionalModeCycle @4;
    cruiseIncrease @5;
    cruiseDecrease @6;
    trafficModeToggle @7;
    switchbackModeToggle @8;
    cruiseSet @9;
    forceCoastToggle @10;
    pulseGlideToggle @11;
    disengageRequest @12;
    cruiseStep @13;
    disengageLateral @14;
    controllerAolToggle @15;
  }
}

struct SlcCruiseEvent @0xcd96dafb67a082d0 {
  eventId @0 :UInt64;
  observedMonoTime @1 :UInt64;
  previousMps @2 :Float32;
  selectedMps @3 :Float32;
  button @4 :Button;
  longPress @5 :Bool;
  producerSessionId @6 :Text;
  kind @7 :Kind;
  sessionId @8 :Text;
  decisionId @9 :UInt64;
  presentationId @10 :UInt64;
  commandId @11 :UInt64;
  manualMode @12 :ManualModeGesture;
  trafficMode @13 :TrafficModeGesture;
  wheelAction @14 :SlcAction.ControllerCruiseAction;
  teslaStockCruise @15 :TeslaStockCruise;
  wheelOverrideSince @16 :UInt64; # SLC eligibility captured by a physical + tap; zero for ordinary SET changes

  struct TeslaStockCruise {
    version @0 :UInt16;
    carStateMonoTime @1 :UInt64;
    cpFingerprint @2 :Text;
    engaged @3 :Bool;
    notArmed @4 :Bool;
    brakeHandoff @5 :Bool;
  }

  enum Kind {
    unknown @0;
    driverChange @1;
    confirmationAccept @2;
    confirmationReject @3;
    commandApplied @4;
    commandRejected @5;
    curveAccelPress @6;
    conditionalMode @7;
    trafficMode @8;
    switchbackMode @9;
    wheelAction @10;
    teslaStockCruise @11;
    engagementAdopt @12;
  }

  struct TrafficModeGesture {
    version @0 :UInt16;
    sessionId @1 :Text;
    sequence @2 :UInt64;
    observedMonoTime @3 :UInt64;
    driveStartMonoTime @4 :UInt64;
    settingsFingerprint @5 :Text;
    buttonMapFingerprint @6 :Text;
    sourceEpoch @7 :UInt64;
    sourceBootTime @8 :UInt64;
    sourceCarStateMonoTime @9 :UInt64;
    validUntilMonoTime @10 :UInt64;
    toggle @11 :Bool;
    button @12 :Button;
    press @13 :Press;

    enum Button { unknown @0; mode @1; custom @2; distance @3; }
    enum Press { unknown @0; short @1; long @2; veryLong @3; }
  }

  enum Button {
    unknown @0;
    accel @1;
    decel @2;
  }

  struct ManualModeGesture {
    version @0 :UInt16;
    sessionId @1 :Text;
    sequence @2 :UInt64;
    observedMonoTime @3 :UInt64;
    driveStartMonoTime @4 :UInt64;
    settingsFingerprint @5 :Text;
    choice @6 :Choice;
    button @7 :Button;
    press @8 :Press;
    sourceCarStateMonoTime @9 :UInt64;
    validUntilMonoTime @10 :UInt64;

    enum Choice {
      stock @0;
      conditionalExperimental @1;
      conditionalChill @2;
    }

    enum Button {
      unknown @0;
      lkas @1;
      distance @2;
      mode @3;
      custom @4;
    }

    enum Press {
      unknown @0;
      short @1;
      long @2;
      veryLong @3;
    }
  }
}

struct SlcDashboardObservation @0xb057204d7deadf3f {
  producerSessionId @0 :Text;
  carStateLogMonoTime @1 :UInt64;
  status @2 :Status;
  speedMps @3 :Float32; # SI, only meaningful when valid
  observedMonoTime @4 :UInt64;
  validUntilMonoTime @5 :UInt64;
  episode @6 :UInt32;

  enum Status {
    unknown @0;
    valid @1;
    absent @2;
    stale @3;
  }
}

struct StarPilotModelDataV2 @0x80ae746ee2596b11 {
  turnDirection @0 :TurnDirection;
  vision @1 :VisionObservation;

  enum TurnDirection @0xab5928774e6e64fc {
    none @0;
    turnLeft @1;
    turnRight @2;
  }

  struct VisionObservation @0x9e04a179bcb4ab72 {
    producerSessionId @0 :Text;
    status @1 :Status;
    speedMps @2 :Float32; # meaningful only for valid
    confidence @3 :Float32; # 0..1, meaningful only for valid
    supportCount @4 :UInt16;
    observedMonoTime @5 :UInt64; # Python CLOCK_MONOTONIC at inference completion
    validUntilMonoTime @6 :UInt64; # short producer support TTL in CLOCK_MONOTONIC
    cameraFrameEofBootTime @7 :UInt64; # VisionIPC/camerad CLOCK_BOOTTIME
    episode @8 :UInt32;
    modelId @9 :Text; # exact bundled detector/classifier identity
    frameId @10 :UInt32;
    stream @11 :Stream;
    stopSigns @12 :StopObservation;

    struct StopObservation {
      status @0 :Status;
      observedMonoTime @1 :UInt64;
      validUntilMonoTime @2 :UInt64;
      cameraFrameEofBootTime @3 :UInt64;
      frameId @4 :UInt32;
      imageWidth @5 :UInt16;
      imageHeight @6 :UInt16;
      detections @7 :List(StopDetection);
    }

    struct StopDetection {
      confidence @0 :Float32;
      x1Pixels @1 :UInt16;
      y1Pixels @2 :UInt16;
      x2Pixels @3 :UInt16;
      y2Pixels @4 :UInt16;
    }


    enum Status @0xc97a1c56dc1427ae {
      unknown @0;
      valid @1;
      stale @2;
      unavailable @3;
    }

    enum Stream @0xb45fd9e3634d228f {
      unknown @0;
      road @1;
      wideRoad @2;
    }
  }
}

struct StarPilotSteeringTracking @0xa5cd762cd951a455 {
  version @0 :UInt16;
  sourceReceipt @1 :AutomaticLearningSourceReceipt;
  trial @2 :LiveTrackingTrial;
  restore @3 :LiveTrackingRestore;
}

struct CustomReserved6 @0xf98d843bfd7004a3 {
  # Temporary old StarPilot route replay compatibility: historical starpilotPlan at Event @113.
  # Adapter and retirement instructions: openpilot/starpilot/ui/old_starpilot_route_shim.py.
  # Keep field ordinals/types frozen. When old-route replay support is removed,
  # empty this struct but retain its type ID.
  # Historical prefix fields preserve the wire layout needed to decode the SLC fields below.
  accelerationJerk @0 :Float32; cscControllingSpeed @1 :Bool; cscSpeed @2 :Float32;
  cscTraining @3 :Bool; dangerFactor @4 :Float32; dangerJerk @5 :Float32;
  desiredFollowDistance @6 :Int64; experimentalMode @7 :Bool; forcingStop @8 :Bool;
  forcingStopLength @9 :Float32; starpilotEvents @10 :AnyPointer; starpilotToggles @11 :Text;
  increasedStoppedDistance @12 :Float32; lateralCheck @13 :Bool; laneWidthLeft @14 :Float32;
  laneWidthRight @15 :Float32; maxAcceleration @16 :Float32; minAcceleration @17 :Float32;
  redLight @18 :Bool; roadCurvature @19 :Float32;
  # Historical SLC values (speeds/offsets in m/s); replay display only.
  slcMapSpeedLimit @20 :Float32;
  slcMapboxSpeedLimit @21 :Float32; slcNextSpeedLimit @22 :Float32; slcOverriddenSpeed @23 :Float32;
  slcSpeedLimit @24 :Float32; slcSpeedLimitOffset @25 :Float32; slcSpeedLimitSource @26 :Text;
}

struct StarPilotRadarState @0xb86e6369214c01c8 {
  # Frozen 678af783 fields and nested layouts are retained for old log readers.
  # These historical fields are not populated by the new qualified producer.
  leadLeft @0 :LeadData;
  leadRight @1 :LeadData;
  adjacentStopped @2 :AdjacentStopped;

  struct AdjacentStopped {
    status @0 :Bool;
    dRel @1 :Float32;
    yRel @2 :Float32;
    radarTrackId @3 :Int32 = -1;
  }

  struct LeadData {
    dRel @0 :Float32;
    yRel @1 :Float32;
    vRel @2 :Float32;
    aRel @3 :Float32;
    vLead @4 :Float32;
    dPath @6 :Float32;
    vLat @7 :Float32;
    vLeadK @8 :Float32;
    aLeadK @9 :Float32;
    fcw @10 :Bool;
    status @11 :Bool;
    aLeadTau @12 :Float32;
    modelProb @13 :Float32;
    radar @14 :Bool;
    radarTrackId @15 :Int32 = -1;

    aLeadDEPRECATED @5 :Float32;
  }

  qualifiedAdjacent @3 :QualifiedAdjacent;

  struct QualifiedAdjacent {
    version @0 :UInt16;
    status @1 :Status;
    producerSessionId @2 :Text;
    sequence @3 :UInt64;
    radarTracksMonoTime @4 :UInt64;
    modelMonoTime @5 :UInt64;
    carStateMonoTime @6 :UInt64;
    cameraEofBootTime @7 :UInt64;
    observedMonoTime @8 :UInt64;
    validUntilMonoTime @9 :UInt64;
    left @10 :Candidate;
    right @11 :Candidate;

    enum Status {
      unknown @0;
      clear @1;
      ambiguous @2;
    }

    struct Candidate {
      present @0 :Bool;
      trackId @1 :UInt32;
      distanceM @2 :Float32;
      lateralM @3 :Float32;
      speedMps @4 :Float32;
    }
  }
}

struct StarPilotSelfdriveState @0xf416ec09499d9d19 {
  # Exact historical fields @0..6. Old route readers retain their meanings.
  alertText1 @0 :Text;
  alertText2 @1 :Text;
  alertStatus @2 :AlertStatus;
  alertSize @3 :AlertSize;
  alertType @4 :Text;
  alertSound @5 :Car.CarControl.HUDControl.AudibleAlert;
  vEgo @6 :Float32;
  conditionalModeAck @7 :ConditionalModeAck;

  enum AlertStatus @0xc0f486ad93ed68c9 {
    normal @0;
    userPrompt @1;
    critical @2;
    starpilot @3;
  }

  enum AlertSize @0xe22723d973fc2afb {
    none @0;
    small @1;
    mid @2;
    full @3;
  }

  struct ConditionalModeAck @0xb42d77eaa5b93711 {
    version @0 :UInt16;
    sessionId @1 :Text;
    sequence @2 :UInt64;
    observedMonoTime @3 :UInt64;
    validUntilMonoTime @4 :UInt64;
    sourceSelfdriveStateMonoTime @5 :UInt64;
    driveStartMonoTime @6 :UInt64;
    choice @7 :SlcState.ConditionalModeState.Choice;
    accepted @8 :Bool;
    effectiveExperimental @9 :Bool;
    plannerSessionId @10 :Text;
    plannerSequence @11 :UInt64;
    settingsFingerprint @12 :Text;
    settingsRevision @13 :UInt64;
    modelMonoTime @14 :UInt64;
    reason @15 :Text;
    statusCode @16 :UInt16;
  }
}

struct SpotMonitorState @0xcb9fd56c7057593a {
  # Frozen StarPilotLateralManeuverPlanDEPRECATED @136 carried this field.
  # It retains the original 1/m meaning; V-ASM never populates it.
  desiredCurvature @0 :Float32;
  observation @1 :Observation;

  struct Observation {
    version @0 :UInt16;
    producerSessionId @1 :Text;
    sequence @2 :UInt64;
    modelSha256 @3 :Text;
    settingsFingerprint @4 :Text;
    observedMonoTime @5 :UInt64;
    observedBootTime @6 :UInt64;
    sourceFrameId @7 :UInt64;
    sourceFrameEofBootTime @8 :UInt64;
    validUntilBootTime @9 :UInt64;
    # Display sides: left derives from camera-right, right from camera-left.
    left @10 :Side;
    right @11 :Side;

    struct Side {
      status @0 :Status;
      confidence @1 :Float32;
      warning @2 :Bool;
      sourceFrameId @3 :UInt64;
      sourceFrameEofBootTime @4 :UInt64;
      sourceObservedMonoTime @5 :UInt64;
      validUntilBootTime @6 :UInt64;

      enum Status {
        unknown @0;
        clear @1;
        warning @2;
      }
    }
  }
}

struct StarPilotLateralState @0xc2243c65e0340384 {
  active @0 :Bool;
  frictionThreshold @1 :Float32;
  frictionScale @2 :Float32;
  feedforward @3 :Float32;
  frictionJerk @4 :Float32;
  frictionJerkDeadzone @5 :Float32;
  lowSpeedFactor @6 :Float32;
  unwindDetected @7 :Bool;
  laneCentering @8 :LaneCentering;
  learningEvidence @9 :LearningControlEvidence;
  learningApplication @10 :LearningApplication;
  feedbackConsumption @11 :FeedbackConsumption;
  trackingApplication @12 :LiveTrackingApplication;
  torqueTuning @13 :TorqueTuning;

  struct TorqueTuning {
    version @0 :UInt16;
    factor @1 :Float64;
    friction @2 :Float64;
    manualFactor @3 :Bool;
    manualFriction @4 :Bool;
    learned @5 :Bool;
  }

  struct LaneCentering {
    version @0 :UInt16;
    modelMonoTime @1 :UInt64;
    carControlMonoTime @2 :UInt64;
    lateralActive @3 :Bool;
    requestedCorrection @4 :Float32;
    appliedCorrection @5 :Float32;
    reason @6 :Text;
  }

  struct FeedbackConsumption {
    version @0 :UInt16;
    controlMonoTime @1 :UInt64;
    consumedPublicationMonoTime @2 :UInt64;
    consumedRecvFrame @3 :UInt64;
    consumedReceiptMonoTime @4 :UInt64;
    consumedSeen @5 :Bool;
    consumedValid @6 :Bool;
    coBodySha256 @7 :Data; # Exactly32 bytes.
    reportedTorque @8 :Float32;
    requestTorque @9 :Float32;
    latActive @10 :Bool;
    inputSafetyLimited @11 :Bool;
    publishedSafetyLimited @12 :Bool;
    priorPublishControlMonoTime @13 :UInt64;
    sourceEpoch @14 :Text;
    cpSha256 @15 :Text;
  }
}

struct SlcCruiseCommand @0xbd443b539493bc68 {
  kind @0 :Kind;
  sessionId @1 :Text;
  commandId @2 :UInt64;
  actionId @3 :UInt64;
  decisionId @4 :UInt64;
  presentationId @5 :UInt64;
  sourceProducerSessionId @6 :Text;
  sourceEpisode @7 :UInt32;
  sourceObservedMonoTime @8 :UInt64;
  sourceValidUntilMonoTime @9 :UInt64;
  issuedMonoTime @10 :UInt64;
  expiresMonoTime @11 :UInt64;
  expectedSelectedMps @12 :Float32;
  targetMps @13 :Float32;
  source @14 :Text;
  upcomingBoundaryId @15 :Text;

  enum Kind {
    unknown @0;
    adoptAcceptedHigherLimit @1;
    adoptAcceptedLimit @2;
  }
}

struct AolAxisState @0xfc6241ed8877b611 {
  sessionId @0 :Text;
  sequence @1 :UInt64;
  sourceCarStateMonoTime @2 :UInt64;
  observedMonoTime @3 :UInt64;
  validUntilMonoTime @4 :UInt64;
  mode @5 :Mode;
  lateralActive @6 :Bool;
  longitudinalActive @7 :Bool;
  qualified @8 :Bool;
  desiredLateral @9 :Bool;
  desiredLongitudinal @10 :Bool;
  # Fresh negotiated native status exists; each active axis separately checks
  # its requested bit and permission against AolSafetyState.
  nativeAcknowledged @11 :Bool;
  optionalSetRelease @12 :Bool;
  # Intent retention provenance; default/old senders cannot classify a pause.
  faultReason @13 :FaultReason;
  faultEventMonoTime @14 :UInt64;
  faultSessionId @15 :Text;
  intentProducerSessionId @16 :Text;
  intentIntegrityEpoch @17 :UInt64;

  enum FaultReason {
    unknown @0;
    none @1;
    transportPause @2;
    critical @3;
    availabilityPause @4;
  }

  enum Mode {
    off @0;
    lateralOnly @1;
    longitudinalOnly @2;
    combined @3;
  }

  # Flat Cap'n Proto payloads carried by reserved Event Data slots 124/125.
  # Keeping these nested under the owned axis type gives them fresh generated
  # type IDs without repurposing historic Mapd reserved types 17/18.
  struct SafetyWire {
    kind @0 :UInt8;
    version @1 :UInt16;
    protocolVersion @2 :UInt16;
    compatible @3 :Bool;
    observedMonoTime @4 :UInt64;
    validUntilMonoTime @5 :UInt64;
    safetyModel @6 :UInt16;
    safetyParam @7 :UInt16;
    lateralAllowed @8 :Bool;
    longitudinalAllowed @9 :Bool;
    requestedLateral @10 :Bool;
    requestedLongitudinal @11 :Bool;
    pandaSerial @12 :Text;
    axisSessionId @13 :Text;
    # Exact source Event stamp uses pandad BOOTTIME, for provenance only.
    # Inventory shares the wire's CLOCK_MONOTONIC observed/expiry lease.
    sourcePandaStatesMonoTime @14 :UInt64;
    pandaInventory @15 :List(PandaSlot);

    struct PandaSlot {
      slotIndex @0 :UInt16;
      hardwareSerial @1 :Text;
      safetyModel @2 :UInt16;
      safetyParam @3 :UInt16;
      alternativeExperience @4 :UInt16;
      controlsAllowed @5 :Bool;
      safetyRxChecksInvalid @6 :Bool;
      heartbeatLost @7 :Bool;
      faults @8 :UInt32;
    }
  }

  struct IntentWire {
    kind @0 :UInt8;
    version @1 :UInt16;
    producerSessionId @2 :Text;
    sequence @3 :UInt64;
    carStateLogMonoTime @4 :UInt64;
    observedMonoTime @5 :UInt64;
    validUntilMonoTime @6 :UInt64;
    allowedLatch @7 :Bool;
    pauseLateral @8 :Bool;
    pauseLongitudinal @9 :Bool;
    settingsQualified @10 :Bool;
    # Selection feedback only; allowedLatch retains its driving gates.
    lateralArmed @11 :Bool;
    optionalSetRelease @12 :Bool;
  }

  # A separate modeld-owned payload carried by reserved Event Data @126.
  # Nesting keeps its new type inside an existing fork-owned schema root.
  struct LaneChangeStatusWire {
    kind @0 :UInt8;
    version @1 :UInt16;
    producerSessionId @2 :Text;
    sequence @3 :UInt64;
    modelFrameId @4 :UInt32;
    modelTimestampEofNs @5 :UInt64;
    observedMonoTimeNs @6 :UInt64;
    validUntilMonoTimeNs @7 :UInt64;
    phase @8 :Phase;
    direction @9 :Direction;
    autoConfigured @10 :Bool;
    engaged @11 :Bool;

    enum Phase {
      manualRequired @0;
      waitingForDelay @1;
      laneUnavailable @2;
      blindspotBlocked @3;
    }

    enum Direction {
      none @0;
      left @1;
      right @2;
    }
  }
}

struct MapdExtendedOut @0xa30662f84033036c {
  downloadProgress @0 :MapdDownloadProgress;
  settings @1 :Text;
  path @2 :List(MapdPathPoint);
  position @3 :MapdPosition;
  loopRateAverage @4 :Float32;
  loopRateMin @5 :Float32;

  struct MapdDownloadLocationDetails @0xff889853e7b0987f {
    location @0 :Text;
    totalFiles @1 :UInt32;
    downloadedFiles @2 :UInt32;
  }

  struct MapdDownloadProgress @0xfaa35dcac85073a2 {
    active @0 :Bool;
    cancelled @1 :Bool;
    totalFiles @2 :UInt32;
    downloadedFiles @3 :UInt32;
    locations @4 :List(Text);
    locationDetails @5 :List(MapdDownloadLocationDetails);
  }

  struct MapdPathPoint @0xd6f78acca1bc3939 {
    latitude @0 :Float64;
    longitude @1 :Float64;
    curvature @2 :Float32;
    targetVelocity @3 :Float32;
  }

  struct MapdPosition @0xde9705979aca8339 {
    latitude @0 :Float64;
    longitude @1 :Float64;
  }
}

struct MapdIn @0xc86a3d38d13eb3ef {
  type @0 :MapdInputType;
  float @1 :Float32;
  str @2 :Text;
  bool @3 :Bool;
  jsonPath @4 :Text;

  enum MapdInputType @0x859f26628fc24358 {
    download @0;
    reloadSettings @9;
    saveSettings @10;
    loadDefaultSettings @21;
    loadRecommendedSettings @22;
    loadPersistentSettings @26;
    cancelDownload @27;
    setJsonPathFloat @43;
    setJsonPathText @44;
    setJsonPathBool @45;
    acceptSpeedLimit @34;

    # DEPRECATED settings inputs
    setLogLevel @6;
    setLogSource @29;
    setLogJson @28;
    setTargetLateralAccel @1;
    setSpeedLimitOffset @2;
    setSpeedLimitControl @3;
    setMapCurveSpeedControl @4;
    setVisionCurveSpeedControl @5;
    setVisionCurveTargetLatA @7;
    setVisionCurveMinTargetV @8;
    setEnableSpeed @11;
    setVisionCurveUseEnableSpeed @12;
    setMapCurveUseEnableSpeed @13;
    setSpeedLimitUseEnableSpeed @14;
    setHoldLastSeenSpeedLimit @15;
    setTargetSpeedJerk @16;
    setTargetSpeedAccel @17;
    setTargetSpeedTimeOffset @18;
    setDefaultLaneWidth @19;
    setMapCurveTargetLatA @20;
    setSlowDownForNextSpeedLimit @23;
    setSpeedUpForNextSpeedLimit @24;
    setHoldSpeedLimitWhileChangingSetSpeed @25;
    setExternalSpeedLimitControl @30;
    setExternalSpeedLimit @31;
    setSpeedLimitPriority @32;
    setSpeedLimitChangeRequiresAccept @33;
    setPressGasToAcceptSpeedLimit @35;
    setAdjustSetSpeedToAcceptSpeedLimit @36;
    setAcceptSpeedLimitTimeout @37;
    setPressGasToOverrideSpeedLimit @38;
    setConditionalSpeedLimitControl @39;
    setShadowCarState @40;
    setShadowModelV2 @41;
    setShadowGpsLocation @42;
    setShadowGpsLocationExternal @46;
  }
}

struct MapdOut @0xa4f1eb3323f5f582 {
  # Historical map output, append-compatible with the pinned provider.
  # These nested enums retain their original type IDs and ordinal meanings.
  wayName @0 :Text;
  wayRef @1 :Text;
  roadName @2 :Text;
  speedLimit @3 :Float32;
  nextSpeedLimit @4 :Float32;
  nextSpeedLimitDistance @5 :Float32;
  hazard @6 :Text;
  nextHazard @7 :Text;
  nextHazardDistance @8 :Float32;
  advisorySpeed @9 :Float32;
  nextAdvisorySpeed @10 :Float32;
  nextAdvisorySpeedDistance @11 :Float32;
  oneWay @12 :Bool;
  lanes @13 :UInt8;
  tileLoaded @14 :Bool;
  speedLimitSuggestedSpeed @15 :Float32;
  suggestedSpeed @16 :Float32;
  estimatedRoadWidth @17 :Float32;
  roadContext @18 :RoadContext;
  distanceFromWayCenter @19 :Float32;
  visionCurveSpeed @20 :Float32;
  mapCurveSpeed @21 :Float32;
  waySelectionType @22 :WaySelectionType;
  speedLimitAccepted @23 :Bool;
  highwayClass @24 :HighwayClass;
  wayId @25 :Int64;
  conditionalSpeedLimit @26 :Text;

  # Producer v2 sample evidence; older versions are unqualified.
  sampleVersion @27 :UInt16;
  roadStatus @28 :SampleStatus;
  gpsSource @29 :GpsSource;
  # V2: Python GPS MONOTONIC observation converted to BOOTTIME after a startup/resume fence.
  # V1 raw-time evidence is unqualified.
  gpsMonoTime @30 :UInt64;
  computedMonoTime @31 :UInt64; # Computation boot-time nanoseconds, not send time.
  sourceGeneration @32 :UInt64;
  producerSession @33 :UInt64;  # Random nonzero process session.
  # Data-only preview from the same qualified GPS fix; no controller smoothing.
  previewSpeedLimit @34 :Float32;
  previewDistance @35 :Float32;
  previewBoundaryId @36 :Text;
  previewWayId @37 :Int64;

  enum SampleStatus {
    unknown @0;
    noGps @1;
    noCoverage @2;
    noMatch @3;
    matchedNoLimit @4;
    matchedLimit @5;
  }

  enum GpsSource {
    none @0;
    internal @1;
    external @2;
    car @3;
  }

  enum RoadContext @0xabefa88b9563dbae {
    freeway @0;
    city @1;
    unknown @2;
  }

  enum WaySelectionType @0xfa3e5ce74e25e82a {
    current @0;
    predicted @1;
    possible @2;
    extended @3;
    fail @4;
  }

  enum HighwayClass @0xd18274dcdc63c41d {
    unknown @0;
    motorway @1;
    motorwayLink @2;
    trunk @3;
    trunkLink @4;
    primary @5;
    primaryLink @6;
    secondary @7;
    secondaryLink @8;
    tertiary @9;
    tertiaryLink @10;
    unclassified @11;
    residential @12;
    livingStreet @13;
  }
}

# Automatic FLM adds children only to existing reserved fork carriers.
# All evidence clocks are explicitly MONOTONIC; default/version0 is invalid.
struct LearningControlEvidence @0xf2447170bb68f358 {
  version @0 :UInt16;
  identity @1 :Text;
  generation @2 :UInt64;
  controlMonoTime @3 :UInt64;
  sourceStateMonoTime @4 :UInt64;
  domain @5 :Text;
  stageRevision @6 :Text;
  responseRevision @7 :Text;
  requested @8 :Float64;
  features @9 :List(Float64);
  baselinePrediction @10 :Float64;
  enabled @11 :Bool;
  manual @12 :Bool;
  active @13 :Bool;
  valid @14 :Bool;
  override @15 :Bool;
  fault @16 :Bool;
  saturated @17 :Bool;
  limited @18 :Bool;
  modelWobble @19 :Bool;
  controllerChatter @20 :Bool;
  stageSchemaRevision @21 :Text;
  stageValues @22 :List(StageValue);
  appliedCoordinates @23 :List(Float64);
  sourceEpoch @24 :Text;
  sourceReceiptMonoTime @25 :UInt64;
  controllerMode @26 :Text;
  policy @27 :Text;
  baselineRevision @28 :Text;
  baselineValues @29 :List(Float64);
  controllerRevision @30 :Text;
  replaySnapshot @31 :List(NamedValue);
  replayInputs @32 :List(NamedValue);
  snapshotSequence @33 :UInt64;
  turnAssist @34 :Bool;
  appliedParameterNames @35 :List(Text);
  nativeRequired @36 :Bool;
  nativeObservedMonoTime @37 :UInt64;
  nativeValidUntilMonoTime @38 :UInt64;
  nativeAllowed @39 :Bool;
  nativeIdentity @40 :Text;
  appliedProfileSequence @41 :UInt64;
  appliedProfileObservedMonoTime @42 :UInt64;
  appliedProfileValidUntilMonoTime @43 :UInt64;
  effectTrace @44 :FullEffectTrace;
  effectPrepareMonoTime @45 :UInt64; # Exact MONOTONIC owner tick, not carControl publication.
  vehicleModelAnchor @46 :List(Float64); # Actual owner stable (sR,cF,cR), empty on old senders.
  liveAppliedCoordinates @47 :List(Float64); # Actual same-frame live full30 hooks, never offered target.
  struct FullEffectTrace {
    version @0 :UInt16;
    envelope @1 :AutomaticRuntimeProfile.FullSurfaceEnvelope;
    controlMonoTime @2 :UInt64;
    previousMonoTime @3 :UInt64;
    qualified @4 :Bool;
    before @5 :List(StageValue);
    target @6 :List(StageValue);
    applied @7 :List(StageValue);
    appliedFullProfileSha256 @8 :Text;
  }
  struct NamedValue {
    name @0 :Text;
    union { number @1 :Float64; text @2 :Text; boolean @3 :Bool; }
  }
  struct StageValue { name @0 :Text; value @1 :Float64; }
}
struct LearningAppliedEvidence @0xbab0f51a74ffee6e {
  version @0 :UInt16;
  controlMonoTime @1 :UInt64;
  sourceStateMonoTime @2 :UInt64;
  appliedMonoTime @3 :UInt64;
  domain @4 :Text;
  applied @5 :Float64;
  valid @6 :Bool;
  active @7 :Bool;
  override @8 :Bool;
  fault @9 :Bool;
  limited @10 :Bool;
  nativeAllowed @11 :Bool;
  projection @12 :LearningTorqueProjection;
  # Carrier continuity only; never a command/physical/native lease timestamp.
  carrierFrame @13 :UInt64;
  carrierObservedMonoTime @14 :UInt64;
}
struct AutomaticRuntimeProfile @0xef38d302825641e3 {
  version @0 :UInt16;
  identity @1 :Text;
  sequence @2 :UInt64;
  observedMonoTime @3 :UInt64;
  validUntilMonoTime @4 :UInt64;
  policy @5 :Text;
  parameters @6 :List(Parameter);
  coefficients @7 :List(Float64);
  trainIds @8 :List(Text);
  heldoutIds @9 :List(Text);
  baselineLoss @10 :Float64;
  candidateLoss @11 :Float64;
  cohortImprovements @12 :List(CohortImprovement);
  replay @13 :ReplayValidation;
  fullSurface @14 :FullSurfaceEnvelope;
  struct FullSurfaceEnvelope {
    version @0 :UInt16;
    manifestSha256 @1 :Text;
    fullOriginalAnchor @2 :Text;
    trialAnchor @3 :Text;
    contextKey @4 :Text;
    cpSha256 @5 :Text;
    controllerRevision @6 :Text;
    sourceEpoch @7 :Text;
    resetGeneration @8 :Text;
    selectedBaselineRevision @9 :Text;
    priorFullProfileSha256 @10 :Text;
    fullProfileSha256 @11 :Text;
    priorCoordinates @12 :List(Coordinate);
    coordinates @13 :List(Coordinate);
    trialNames @14 :List(Text);
    persistentSourceEpoch @15 :Text;
    operation @16 :Text;
    historyFullProfileSha256 @17 :Text;
    restoreTransactionSha256 @18 :Text;
    struct Coordinate {
      name @0 :Text;
      value @1 :Float64;
    }
  }
  struct ReplayValidation {
    baselineRevision @0 :Text;
    physicalModelRevision @1 :Text;
    noSaturationRegression @2 :Bool;
    noSlewRegression @3 :Bool;
    worstCohortImprovement @4 :Float64;
    nativeBaselineValues @5 :List(Float64);
  }
  struct Parameter {
    name @0 :Text;
    stageRevision @1 :Text;
    low @2 :Float64;
    high @3 :Float64;
    maxStep @4 :Float64;
    slewPerS @5 :Float64;
    excitationFloor @6 :Float64 = 0.01;
  }
  struct CohortImprovement {
    name @0 :Text;
    lowerBound @1 :Float64;
  }
}

struct AutomaticLearningSourceReceipt @0x9fe2d23e75805149 {
  version @0 :UInt16;
  enabled @1 :Bool;
  manual @2 :Bool;
  resetGeneration @3 :Text;
  sourceEpoch @4 :Text;
  observedMonoTime @5 :UInt64;
  validUntilMonoTime @6 :UInt64;
  cpSha256 @7 :Text;
  calibrationBasis @8 :List(Float64);
  calibrationGeneration @9 :Text;
  persistentSourceEpoch @10 :Text;
}

struct LearningApplication @0x82b6c8ea6a6efabd {
  version @0 :UInt16;
  identity @1 :Text;
  profileSequence @2 :UInt64;
  observedMonoTime @3 :UInt64;
  status @4 :Text;
  actualCoordinates @5 :List(Float64);
  reason @6 :Text;
  baselineRevision @7 :Text;
  physicalModelRevision @8 :Text;
  effectManifestSha256 @9 :Text;
  effectOriginalAnchor @10 :Text;
  effectAppliedProfileSha256 @11 :Text;
}


struct FordLearningEvidence @0xd1dfbadb6a811fee {
  version @0 :UInt16;
  identity @1 :Text;
  generation @2 :UInt64;
  sourceEpoch @3 :Text;
  baselineRevision @4 :Text;
  baselineValues @5 :List(Float64);
  controllerRevision @6 :Text;
  cpSha256 @7 :Text;
  controllerMode @8 :Text;
  policy @9 :Text;
  conversionRevision @10 :Text;
  stageRevision @11 :Text;
  sourceReceiptMonoTime @12 :UInt64;
  sourceValidUntilMonoTime @13 :UInt64;
  enabled @14 :Bool;
  manual @15 :Bool;
  rows @16 :List(FordLearningEvent);
  dropped @17 :UInt64;
  appliedProfileSequence @18 :UInt64;
  appliedProfileObservedMonoTime @19 :UInt64;
  appliedProfileValidUntilMonoTime @20 :UInt64;
}

struct FordLearningEvent @0xb276dede9e6b2cc4 {
  eventMonoTime @0 :UInt64;
  sequence @1 :UInt64;
  kind @2 :Text;
  inputs @3 :List(LearningControlEvidence.NamedValue);
  appliedCoefficient @4 :Float64;
  actualPending @5 :List(Float64);
  actualCommand @6 :List(Float64);
  controlMonoTime @7 :UInt64;
  pendingControlMonoTime @8 :UInt64;
  announcedControlMonoTime @9 :UInt64;
  carStateMonoTime @10 :UInt64;
  nativeAllowed @11 :Bool;
  fault @12 :Bool;
  override @13 :Bool;
  limited @14 :Bool;
  hasWirePath @15 :Bool;
  actualWirePath @16 :Float64;
  checkpoint @17 :List(LearningControlEvidence.NamedValue);
  checkpointSequence @18 :UInt64;
  sourceReceiptMonoTime @19 :UInt64;
  sourceValidUntilMonoTime @20 :UInt64;
  appliedProfileSequence @21 :UInt64;
  appliedProfileObservedMonoTime @22 :UInt64;
  appliedProfileValidUntilMonoTime @23 :UInt64;
  nativeIdentity @24 :Text;
  nativeObservedMonoTime @25 :UInt64;
  nativeValidUntilMonoTime @26 :UInt64;
  nativeValidatedMonoTime @27 :UInt64;
  nativeCommandMonoTime @28 :UInt64;
  announcedCoefficient @29 :Float64;
}


struct CentreApplicationWitness @0xab0b33cac682523e {
  version @0 :UInt16;
  identity @1 :Text;
  sourceEpoch @2 :Text;
  controlMonoTime @3 :UInt64;
  profileSequence @4 :UInt64;
  actualCoordinates @5 :List(Float64);
  baselineRevision @6 :Text;
  physicalModelRevision @7 :Text;
  originalObservedMonoTime @8 :UInt64;
  originalValidUntilMonoTime @9 :UInt64;
  baselineFriction @10 :Float64;
  actualFriction @11 :Float64;
}

struct LearningTorqueProjection @0xf078f562cbce49ad {
  version @0 :UInt16;
  family @1 :Text;
  fingerprint @2 :Text;
  flags @3 :UInt64;
  codecId @4 :Text;
  mappingKind @5 :Text;
  frame @6 :UInt64;
  requestedTorque @7 :Float64;
  codecInputTorque @8 :Float64;
  unlimitedRaw @9 :Int32;
  finalRaw @10 :Int32;
  effectiveMax @11 :Float64;
  lookupX @12 :List(Float64);
  lookupY @13 :List(Float64);
  limiterKind @14 :Text;
  previousTorque @15 :Float64;
  measuredTorque @16 :Float64;
  limits @17 :List(LearningControlEvidence.StageValue);
  shape @18 :List(LearningControlEvidence.NamedValue);
  steerRequested @19 :Bool;
  canAddress @20 :UInt32;
  canBus @21 :UInt16;
  canData @22 :Data;
  reportedTorque @23 :Float64;
  unlimitedRawPresent @24 :Bool;
}

# Live tracking trials are a separate protocol, never ReplayValidation.
struct LiveTrackingBinding @0x9f853f7eb4110c72 {
 identity @0 :Text; cpSha256 @1 :Text; controllerRevision @2 :Text;
 baselineRevision @3 :Text; sourceEpoch @4 :Text; resetGeneration @5 :Text;
 calibrationGeneration @6 :Text; vehicleModelGeneration @7 :Text;
 nativeIdentity @8 :Text; physicalModelRevision @9 :Text; persistentSourceEpoch @10 :Text;
 nativeRequired @11 :Bool;
}
struct LiveTrackingTrial @0xe6f67224bc0ee1a3 {
 version @0 :UInt16; protocol @1 :Text; binding @2 :LiveTrackingBinding;
 trialId @3 :Text; sequence @4 :UInt64; phase @5 :Text; group @6 :Text;
 names @7 :List(Text); baseline @8 :List(Coordinate); target @9 :List(Coordinate);
 baselineSha256 @10 :Text; targetSha256 @11 :Text;
 startedMonoTime @12 :UInt64; observedMonoTime @13 :UInt64; validUntilMonoTime @14 :UInt64;
 responseWitness @15 :LiveTrackingResponseWitness;
 targetSequence @16 :UInt64; deadlineMonoTime @17 :UInt64;
 struct Coordinate { name @0 :Text; value @1 :Float64; }
}
struct LiveTrackingApplication @0xdb85b982067f1bc1 {
 version @0 :UInt16; binding @1 :LiveTrackingBinding; trialId @2 :Text;
 sequence @3 :UInt64; controlMonoTime @4 :UInt64; status @5 :Text;
 applied @6 :List(LiveTrackingTrial.Coordinate); appliedSha256 @7 :Text;
 confirmedTargetSha256 @8 :Text; reason @9 :Text; targetSequence @10 :UInt64;
}

struct LiveTrackingRestore @0xef6257bed9318012 {
 version @0 :UInt16; protocol @1 :Text; binding @2 :LiveTrackingBinding;
 historyScope @3 :Text; historyTrialId @4 :Text; target @5 :List(LiveTrackingTrial.Coordinate);
 targetSha256 @6 :Text; sequence @7 :UInt64; observedMonoTime @8 :UInt64;
 validUntilMonoTime @9 :UInt64; responseWitness @10 :LiveTrackingResponseWitness;
}

struct LiveTrackingResponseCertificate @0xbbb8f17940692312 {
 version @0 :Text; modelRevision @1 :Text; lagNs @2 :UInt64;
 slope @3 :Float64; intercept @4 :Float64; commandLow @5 :Float64;
 commandHigh @6 :Float64; heldoutRmse @7 :Float64;
 trainBlockIds @8 :List(Text); heldoutBlockIds @9 :List(Text);
 sourceInventorySha256 @10 :Text; identificationSha256 @11 :Text; identifiedMonoTime @12 :UInt64;
 provenance @13 :Text; parentModelRevision @14 :Text; requalificationSha256 @15 :Text;
}
struct LiveTrackingResponseWitness @0xdaa1a9f0d8968e31 {
 certificate @0 :LiveTrackingResponseCertificate;
 lastControlMonoTime @1 :UInt64; lastApplyMonoTime @2 :UInt64; lastPoseMonoTime @3 :UInt64;
 windowStartMonoTime @4 :UInt64; independentPoses @5 :UInt16;
 residualRmse @6 :Float64; validUntilMonoTime @7 :UInt64;
}

# ---- Side pods (starpilot/sidepod; design: POD_LINK_DESIGN.md sections 5, 7.2, 7.4) ----
# Time conventions: "...PodNs" is the pod's CLOCK_MONOTONIC exactly as it travelled on the wire; "...Ns" is the
# same instant converted once by podlinkd to the comma's CLOCK_BOOTTIME (the clock of logMonoTime) with the sync
# estimate in force. Raw stamps are always kept so the inspector can refit and re-stamp offline. When no estimate
# exists yet (timesConverted false) every converted field is 0 and only the raw stamps are meaningful.
# Pod identity: `pod` is podlinkd's slot (0 or 1, stable for a pod serial while podlinkd runs), `side` the side the
# comma configured for that serial; serials are in PodLinkState. `cam`: 0 or 1 as on the wire (SENSOR position
# 0 forward, 1 rear).

enum PodSide {
  unassigned @0;
  left @1;
  right @2;
}

enum PodSyncState {
  init @0;
  locked @1;
  holdover @2;
  lost @3;
}

struct PodLinkState @0x84af66a5a77e60f1 {
  version @0 :UInt16;
  # Kernel `freq` of adjtimex on the comma (ppm with 16 fractional bits): the comma disciplines its own clock.
  commaAdjtimexFreq @1 :Int64;
  pods @2 :List(Pod);

  struct Pod {
    slot @0 :UInt8;
    connected @1 :Bool;
    serial @2 :Text;
    side @3 :PodSide;
    listedInPreferences @4 :Bool;
    calibrationPresent @5 :Bool;
    name @6 :Text;
    swVersion @7 :Text;
    protoVersion @8 :UInt8;
    protoMinor @9 :UInt8;
    sessionId @10 :UInt32;
    hwRev @11 :UInt8;
    bootCount @12 :UInt32;
    appSha256Head @13 :Data;
    features @14 :UInt32;                # HELLO FEATURES bits
    usbSpeed @15 :UInt8;                 # 3 = high
    state @16 :State;
    faultBits @17 :UInt32;               # wire fault bits (0 cam0 .. 9 clock adjusted); the pod's own report: valid only when state != unknown
                                         # (state unknown = the pod has not reported since link-up; 0 then means "not yet reported", not "no fault")
                                         # Bit 6 (over-temperature): in state fault, heat caused this fault and the bit stays to its end (podlinkd keeps
                                         # it for a pod that drops it when cool); in another state, the pod is at its limit now.
    appliedConfigSeq @18 :UInt32;
    configStatus @19 :UInt16;            # last CONFIG_STATE status: 0 ok, 2 bad argument, 3 unsupported, 4 busy
    recoveryStep @20 :RecoveryStep;
    linkUpCount @21 :UInt32;             # connections since podlinkd started
    lastRxNs @22 :UInt64;                # comma time of the last message of any kind from this pod; UINT64_MAX = none (the 5.1 map refused it: sync.mapUnconverted)
    health @23 :Health;
    sync @24 :Sync;
    cameras @25 :List(Camera);
    streams @26 :List(Stream);
    loss @27 :Loss;
    # Appended (append-only schema): what the pod actually runs, the last CONFIG_STATE verdict, the comma's recording and
    # whether the two sides speak the same protocol.
    effectiveConfig @28 :EffectiveConfig;
    configBadOffset @29 :UInt16;         # byte offset of the first field the pod rejected in the last CONFIG_SET (0 when status is ok)
    recording @30 :Recording;
    protocolMismatch @31 :Bool;          # the pod's protocol version is not the one podlinkd speaks: it is left in STANDBY, update needed
    daemonProtoVersion @32 :UInt8;       # protocol version podlinkd speaks (compare with protoVersion)
    # The pod's factory record (POD_FACTORY_CAL.md 3.1 / 3.7), as podlinkd read it from the pod's HELLO and checked it (magic, version,
    # size, crc32, and the pod's own serial). Same 2 Hz as the rest of this message. The record is NEVER published unless it verified.
    factoryState @33 :FactoryState;
    factoryRecord @34 :Data;             # the 288-byte record, verbatim: only when factoryState is open or sealed, else empty
    factoryCrc @35 :UInt32;              # the record's own crc32 (0 unless factoryRecord is set)

    # Small grey pictures for the outline learner (PL_FEAT_GREY; no picture is ever in a message).  Nothing is asked while the
    # switch SidePodOutlineLearner is off or the pod does not offer them.
    greyState @36 :UInt8;                # what the pod states: 0 not stated, 1 ready, 2 switched off after failures
    greyRequested @37 :UInt32;           # requests sent since podlinkd started, this slot
    greyDelivered @38 :UInt32;           # picture files written
    greyRefused @39 :UInt32;             # answers that gave no file (the pod's refusal, a failed check, too old, not writable)
    greyNoTime @40 :UInt32;              # pictures dropped because their capture time could not be told

    # What the comma knows about the factory record of this pod; only `open` and `sealed` carry a record.
    enum FactoryState {
      unknown @0;                        # no HELLO of this session seen yet, or a podlinkd that does not know the field
                                         # (`unknown` with `connected` false: the pod has not announced itself in this session)
      unsupported @1;                    # the pod's HELLO has no factory state TLV: an older pod build
      none @2;                           # the pod holds no record
      open @3;                           # a valid record, not sealed
      sealed @4;                         # a valid record, sealed
      corrupt @5;                        # the pod says its store is not empty and holds no valid copy
      rejected @6;                       # a record arrived but failed the comma's check (size, magic, version, crc) or contradicts the state TLV
      wrongSerial @7;                    # the record is intact but belongs to another unit than the serial in this HELLO
    }

    # The pl_config the pod reported in its last CONFIG_STATE (valid false until one arrived this session).
    struct EffectiveConfig {
      valid @0 :Bool;
      configSeq @1 :UInt32;
      mode @2 :UInt8;                    # 0 standby, 1 active
      streams @3 :UInt8;                 # PL_STREAM_* bits
      mlCamMask @4 :UInt8;
      mlEvery @5 :UInt8;
      camFps @6 :UInt8;
      videoCodec @7 :UInt8;              # 1 h264, 2 h265
      videoKbps @8 :List(UInt32);        # per camera
      detConf @9 :Float32;
      detMax @10 :UInt8;
      imuOdrHz @11 :UInt16;
      imuBatchMs @12 :UInt16;
      hostTimeoutMs @13 :UInt16;
      side @14 :UInt8;                   # 1 left, 2 right
    }

    # Recording of this pod's video into the comma's segment directories (docs section 7.3). Counters are cumulative
    # since podlinkd started.
    struct Recording {
      active @0 :Bool;                   # a target segment directory is set
      segment @1 :Int32;                 # its number, -1 none
      directory @2 :Text;                # "<route>--<segment>"
      files @3 :List(Text);              # file open per camera ("" none)
      queueDepth @4 :UInt32;             # access units waiting for the writer thread now
      queuePeak @5 :UInt32;
      dropped @6 :UInt64;                # refused because the queue was full
      diskErrors @7 :UInt64;             # failed opens and writes
      partialWrites @8 :UInt64;          # writes cut short: file truncated back to the last good unit, unit marked not written
      backoffSkipped @9 :UInt64;         # keyframes on which no open was tried because of the disk-error back-off
      backingOff @10 :Bool;              # waiting out a disk error now
      # Units not written because a camera had not started recording yet in the current route (no segment directory, no space
      # grant yet, or before its first keyframe with parameter sets). Not a loss: a recording starts at the first keyframe it can
      # take. `dropped` counts only units lost after the camera started. Units that arrive after the route ended (the drive is over,
      # no segment to write to) are counted here too: they are outside the recording as well.
      notStarted @11 :UInt64;
      granted @12 :Bool;                 # podlogd's space grant is fresh now (video may be written)
    }

    enum State {
      unknown @0;                        # never reported since link-up
      boot @1;
      standby @2;
      starting @3;
      active @4;
      stopping @5;
      fault @6;
      update @7;
    }

    # 4.4 ladder; the step the comma is on now.
    enum RecoveryStep {
      none @0;
      resendConfig @1;                   # 1 s without RT_IN: HELLO + CONFIG_SET again
      restartCommand @2;                 # 3 s: COMMAND restart podd
      usbReset @3;                       # 6 s: libusb_reset_device
      waitingForPod @4;                  # pod's own watchdogs; retrying with back-off, reported down
    }

    # Last HEALTH message (1 Hz; 0.2 Hz in STANDBY). `valid` false until one arrived in this session.
    struct Health {
      valid @0 :Bool;
      rxNs @1 :UInt64;                   # comma time the HEALTH message arrived; UINT64_MAX = none (the 5.1 map refused it)
      uptimeS @2 :UInt32;
      cpuTempC @3 :Float32;
      cpuLoadPct @4 :UInt8;
      npuLoadPct @5 :UInt8;
      memAvailableKb @6 :UInt32;
      cmaFreeKb @7 :UInt32;
      camFps @8 :List(Float32);          # per camera
      ispGaps @9 :List(UInt32);          # per camera
      mlReplaced @10 :List(UInt32);      # index = cam * 2 + model (0 detector, 1 lane)
      videoKbpsNow @11 :List(UInt32);    # per camera
      videoDropped @12 :List(UInt32);    # per camera
      rtDropped @13 :List(UInt32);       # per RT priority class (5)
      rtQueuePeak @14 :UInt32;
      videoQueuePeak @15 :UInt32;
      imuOverruns @16 :UInt32;
      crcErrors @17 :UInt32;             # counted on the pod
      adjtimexFreq @18 :Int32;           # pod clock frequency correction; must be 0
      throttleLevel @19 :UInt8;
    }

    # Estimator of 5.3 (set membership). offsetNs / driftPpb / tRefNs are the DISPLAY LINE of the estimate only (never convert
    # with them), in the comma link clock (CLOCK_MONOTONIC_RAW); acceptedBins = bins held, rejectedBins = 0 and lastAcceptedNs =
    # the newest sample time (link clock) are kept for readers of the old layout. sigmaNs: RMS change of the estimate between rebuilds.
    struct Sync {
      state @0 :PodSyncState;
      offsetNs @1 :Int64;                # a
      driftPpb @2 :Float64;              # b * 1e9
      tRefNs @3 :UInt64;                 # comma time
      boundNs @4 :UInt64;                # bound on |converted - true| for a stamp taken now (see PodFrame.syncBoundNs); UINT64_MAX while the estimate is not valid
      sigmaNs @5 :Float32;               # RMS of the mid-points about the line
      asymmetryNs @6 :Int64;             # per-host constant in force (default 0)
      exchanges @7 :UInt32;              # SYNC exchanges completed this session
      acceptedBins @8 :UInt16;           # bins accepted in the 60 s window
      rejectedBins @9 :UInt16;
      stepCount @10 :UInt32;             # steps declared (return to init)
      lastAcceptedNs @11 :UInt64;        # comma time of the newest accepted bin
      # Estimator bins closed since the previous podLinkState message, raw and not detrended, so an offline tool can
      # redo the whole fit. Only bins that closed with at least one two-sided bin in the fit window are listed.
      bins @12 :List(Bin);
      modelViolations @13 :UInt32;       # 5.3 check c: the pod clock left the model (fault bit 9, or pair slopes beyond the rate limit)
      txRegressions @14 :UInt32;         # 5.3 check b: a t_tx lower than the previous one (pod clock stepped back)
      eMapNs @15 :UInt32;                # 5.1: bound on the link clock -> CLOCK_BOOTTIME map in force now; 0 = no map yet
      # 5.1 map events since podlinkd started (cumulative; pod log only, like the rest of this message):
      mapJumps @16 :UInt32;              # REALTIME - MONO jumps (a suspend or a wall-clock step): new epochs
      mapAmbiguous @17 :UInt32;          # distinct stamps refused because they fell between two epochs
      mapConflicts @18 :UInt32;          # offset readings that contradicted the epoch (a suspend under the 10 us test): both epochs dropped
      mapUnconverted @19 :UInt32;        # kept for the old layout; always 0 now (lastRxNs / health.rxNs are read at arrival, no longer through the map)
      # Appended with the receive-time fix (a message was once published with no receive time when the map refused it):
      mapReadingsDropped @20 :UInt32;    # map readings thrown out for timing (bracket or whole check too wide), cumulative
      mapConvertRefused @21 :UInt32;     # map conversions refused (every call, a retry counts again)
      rxStampMissing @22 :UInt32;        # messages whose arrival CLOCK_BOOTTIME reading failed (rxNs published as none); 0 expected
      mapArrivalConversions @23 :UInt32; # pod-time conversions made from the message's own arrival pair (raw, BOOTTIME, raw) because the map had no fresh reading

      struct Bin {
        tBinNs @0 :UInt64;               # comma time of the start of the bin
        hasDown @1 :Bool;
        downMinNs @2 :Int64;             # lowest d = t2 - t1 of the bin (>= theta)
        downT1Ns @3 :UInt64;             # comma time t1 of that sample
        downCount @4 :UInt32;
        hasUp @5 :Bool;
        upMaxNs @6 :Int64;               # highest u = t_tx - t_rx of the bin (<= theta)
        upRxNs @7 :UInt64;               # comma receive time of that sample
        upCount @8 :UInt32;
        accepted @9 :Bool;               # used by the fit
      }
    }

    # One per SENSOR TLV of HELLO; line time for the row correction of the mid-exposure.
    struct Camera {
      cam @0 :UInt8;
      position @1 :Position;
      running @2 :Bool;
      width @3 :UInt16;
      height @4 :UInt16;
      fps @5 :UInt16;
      lineTimeNs @6 :UInt32;
      sofToRow0Ns @7 :UInt32;
      rowsPerOutputRowQ8 @8 :UInt16;
      name @9 :Text;

      enum Position {
        forward @0;
        rear @1;
      }
    }

    # 5.5: statistics over the last windowS seconds, per stream. Latencies in ns, may be negative if sync is off.
    struct Stream {
      kind @0 :Kind;
      cam @1 :Int8;                      # -1 for pod-wide streams (imu)
      stale @2 :Bool;                    # 4.4: should run, no message for 300 ms
      windowS @3 :Float32;
      count @4 :UInt32;                  # messages in the window
      lost @5 :UInt32;                   # lost in the window, by the marks of 3.5
      totalCount @6 :UInt64;             # since session start
      totalLost @7 :UInt64;
      measuredHz @8 :Float32;
      total @9 :Quantiles;               # glass to comma: tPub - mid-exposure (imu: tPub - sample time of the batch end)
      link @10 :Quantiles;               # tRx - tTx on the pod clock converted (the link stage)
      sofJitterStdNs @11 :Float32;       # successive t_sof differences about the nominal period; 0 for imu
      sofJitterMaxNs @12 :Float32;
      # video: a unit queued behind a small grey picture (same endpoint) can arrive up to about 5 ms later, which moves p99, maximum and
      # jitter of these figures (greyDelivered counts the pictures). Such units are not excluded: they did arrive later.
      rxJitterStdNs @13 :Float32;        # successive t_rx differences about the nominal period
      rxJitterMaxNs @14 :Float32;
      totalValid @15 :Bool;              # false: no sample (or no converted stamps) in the window; `total` is then not data
      linkValid @16 :Bool;               # same for `link`. Readers must show an invalid latency as absent, never as 0 ms

      enum Kind {
        frameMeta @0;
        detections @1;
        lanes @2;
        imu @3;
        video @4;
      }

      struct Quantiles {
        p50Ns @0 :Int64;
        p95Ns @1 :Int64;
        p99Ns @2 :Int64;
        maxNs @3 :Int64;
      }
    }

    # Cumulative loss marks of 3.5 since the pod's session started (cleared by a new session id).
    struct Loss {
      rtSeqGaps @0 :UInt64;              # messages dropped by the sender on the RT endpoint
      bulkSeqGaps @1 :UInt64;
      frameIdGaps @2 :UInt64;            # frames lost before podd (FRAME_META)
      missingDetections @3 :UInt64;      # FRAME_META without DET for a frame the settings asked for
      missingLanes @4 :UInt64;
      auSeqGaps @5 :UInt64;              # access units dropped in the pod's video queue
      batchSeqGaps @6 :UInt64;           # IMU
      tickDiscontinuities @7 :UInt64;
      crcErrors @8 :UInt64;              # counted on the comma
      resyncs @9 :UInt64;                # stream parser resynchronisations
      videoBeforeKeyframe @10 :UInt64;   # units dropped before the first keyframe with parameter sets
      writerDropped @11 :UInt64;         # dropped by the comma's writer queue (video first)
    }
  }
}

# One per captured frame (FRAME_META). Sent before any model or encoder work.
struct PodFrame @0xb6dba5068e02457d {
  version @0 :UInt16;
  pod @1 :UInt8;
  side @2 :PodSide;
  cam @3 :UInt8;
  frameId @4 :UInt32;
  flags @5 :UInt8;                       # wire flags: 0 frames missing before, 1 AE converged, 2 t_sof estimated, 3 exposure frame-accurate
  seq @6 :UInt32;                        # RT endpoint sequence of the message
  sofPodNs @7 :UInt64;
  ispPodNs @8 :UInt64;
  txPodNs @9 :UInt64;                    # header t_tx_ns
  timesConverted @10 :Bool;
  sofNs @11 :UInt64;
  ispNs @12 :UInt64;
  txNs @13 :UInt64;
  midExposureNs @14 :UInt64;             # centre row, 5.2: sof + sofToRow0 + r * lineTime * rowsPerOutputRow - exposure / 2
  rxNs @15 :UInt64;                      # comma, first statement of the transfer-completion callback
  pubNs @16 :UInt64;                     # comma, just before the msgq send
  exposureUs @17 :UInt32;
  gain @18 :Float32;                     # total gain (wire gain_q8 / 256)
  width @19 :UInt16;
  height @20 :UInt16;
  syncState @21 :PodSyncState;
  # Bound on |converted - true| of the OLDEST stamp this message converts, in ns (the bound grows into the past: the
  # estimate was fitted on later data). CONVENTION used by every stamped message: when the times could not be converted
  # (timesConverted == false) syncBoundNs is UINT64_MAX; timesConverted is false whenever syncBoundNs is UINT64_MAX.
  syncBoundNs @22 :UInt64;
  midExposureValid @23 :Bool;            # midExposureNs was computed (the row geometry and exposure were known and the times converted)
  # 5.7: the sum of the CALIBRATED terms of the stamps' own code points, ns (bench measurements, 99.9th percentile:
  # statistics, not proofs). An unmeasured term contributes 0 and sets its bit in timeFlags. A consumer that needs a total
  # it can rely on requires timeFlags == 0 and uses syncBoundNs + stampBoundNs.
  stampBoundNs @24 :UInt64;
  # One bit per term that is NOT calibrated: 0 asymmetryUncalibrated, 1 sofUncalibrated, 2 rowTimingUncalibrated,
  # 3 exposureUncertain, 4 videoFrameIdUnverified, 5 imuInt1Uncalibrated, 6 imuGroupDelayFromDatasheet,
  # 7 clockModelUnverified, 8 clockModelViolated.
  timeFlags @25 :UInt16;
}

# One per processed frame (DET). Records sorted by score, highest first.
struct PodDetections @0x8020f3d1408e640d {
  version @0 :UInt16;
  pod @1 :UInt8;
  side @2 :PodSide;
  cam @3 :UInt8;
  frameId @4 :UInt32;
  modelId @5 :UInt32;                    # first 4 bytes of the model's sha256
  flags @6 :UInt16;                      # wire flags: 0 truncated at det_max, 1 duplicate suppression on
  seq @7 :UInt32;
  sofPodNs @8 :UInt64;
  donePodNs @9 :UInt64;                  # decode finished
  txPodNs @10 :UInt64;
  timesConverted @11 :Bool;
  midExposureValid @12 :Bool;            # false if no PodFrame for this frameId was seen: midExposureNs is then 0
  sofNs @13 :UInt64;
  midExposureNs @14 :UInt64;
  doneNs @15 :UInt64;
  txNs @16 :UInt64;
  rxNs @17 :UInt64;
  pubNs @18 :UInt64;
  syncState @19 :PodSyncState;
  # Bound on the conversion error of the oldest stamp of this message, ns; UINT64_MAX with timesConverted == false (see PodFrame).
  syncBoundNs @20 :UInt64;
  detections @21 :List(Detection);
  # 5.7: the sum of the CALIBRATED terms of the stamps' own code points, ns (bench measurements, 99.9th percentile:
  # statistics, not proofs). An unmeasured term contributes 0 and sets its bit in timeFlags. A consumer that needs a total
  # it can rely on requires timeFlags == 0 and uses syncBoundNs + stampBoundNs.
  stampBoundNs @22 :UInt64;
  # One bit per term that is NOT calibrated: 0 asymmetryUncalibrated, 1 sofUncalibrated, 2 rowTimingUncalibrated,
  # 3 exposureUncertain, 4 videoFrameIdUnverified, 5 imuInt1Uncalibrated, 6 imuGroupDelayFromDatasheet,
  # 7 clockModelUnverified, 8 clockModelViolated.
  timeFlags @23 :UInt16;

  # Coordinates: full-resolution sensor pixels, pixel i covers [i, i+1). Keypoints: 4 footprint corners + centre.
  struct Detection {
    score @0 :Float32;
    cls @1 :Class;
    flags @2 :UInt8;
    anchor @3 :UInt16;
    kpX @4 :List(Float32);               # 5
    kpY @5 :List(Float32);               # 5
    kpVisibility @6 :List(Float32);      # 5, 0-1

    enum Class {
      car @0;
      largeVehicle @1;
      rider @2;
      pedestrian @3;
      parkedTwoWheeler @4;
    }
  }
}

# One per processed frame (LANE). Header as PodDetections.
struct PodLanes @0xcd87d6c8719b1fd5 {
  version @0 :UInt16;
  pod @1 :UInt8;
  side @2 :PodSide;
  cam @3 :UInt8;
  frameId @4 :UInt32;
  modelId @5 :UInt32;
  flags @6 :UInt16;                      # wire flags: 0 truncated at lane_max_pts
  seq @7 :UInt32;
  sofPodNs @8 :UInt64;
  donePodNs @9 :UInt64;
  txPodNs @10 :UInt64;
  timesConverted @11 :Bool;
  midExposureValid @12 :Bool;
  sofNs @13 :UInt64;
  midExposureNs @14 :UInt64;
  doneNs @15 :UInt64;
  txNs @16 :UInt64;
  rxNs @17 :UInt64;
  pubNs @18 :UInt64;
  syncState @19 :PodSyncState;
  # Bound on the conversion error of the oldest stamp of this message, ns; UINT64_MAX with timesConverted == false (see PodFrame).
  syncBoundNs @20 :UInt64;
  lines @21 :List(Line);
  # 5.7: the sum of the CALIBRATED terms of the stamps' own code points, ns (bench measurements, 99.9th percentile:
  # statistics, not proofs). An unmeasured term contributes 0 and sets its bit in timeFlags. A consumer that needs a total
  # it can rely on requires timeFlags == 0 and uses syncBoundNs + stampBoundNs.
  stampBoundNs @22 :UInt64;
  # One bit per term that is NOT calibrated: 0 asymmetryUncalibrated, 1 sofUncalibrated, 2 rowTimingUncalibrated,
  # 3 exposureUncertain, 4 videoFrameIdUnverified, 5 imuInt1Uncalibrated, 6 imuGroupDelayFromDatasheet,
  # 7 clockModelUnverified, 8 clockModelViolated.
  timeFlags @23 :UInt16;

  # Points in the decoder's order along the line, full-resolution sensor pixels. No line types exist.
  struct Line {
    kind @0 :Kind;
    flags @1 :UInt8;
    score @2 :Float32;
    xs @3 :List(Float32);
    ys @4 :List(Float32);

    enum Kind {
      lane @0;
      roadEdge @1;
    }
  }
}

# One per IMU batch. Samples in sensor axes. Sample times: the sensor tick mapped to pod time by the one-sided
# fit of 3.4, group delay subtracted, then converted to comma time.
struct PodImu @0x81037f030f0a633d {
  version @0 :UInt16;
  pod @1 :UInt8;
  side @2 :PodSide;
  sensor @3 :UInt8;
  batchSeq @4 :UInt32;                   # gap = lost batch
  seq @5 :UInt32;
  gyroFs @6 :UInt8;                      # codes in force: 0-4 = 125, 250, 500, 1000, 2000 deg/s
  accelFs @7 :UInt8;                     # 0-3 = 2, 4, 8, 16 g
  tickInt @8 :UInt32;                    # tick of the sample that raised the FIFO watermark
  intPodNs @9 :UInt64;                   # kernel time of that INT1 edge
  tickPeriodPs @10 :UInt32;
  fifoOverruns @11 :UInt16;
  groupDelayUs @12 :UInt16;
  txPodNs @13 :UInt64;
  timesConverted @14 :Bool;
  intNs @15 :UInt64;
  txNs @16 :UInt64;
  rxNs @17 :UInt64;
  pubNs @18 :UInt64;
  syncState @19 :PodSyncState;
  # Bound on the conversion error of the oldest stamp of this message, ns; UINT64_MAX with timesConverted == false (see PodFrame).
  syncBoundNs @20 :UInt64;
  # Parallel lists, n samples each; gyro and accel hold 3 * n values (x, y, z per sample).
  sampleTicks @21 :List(UInt32);
  sampleNs @22 :List(UInt64);
  gyro @23 :List(Float32);               # rad/s
  accel @24 :List(Float32);              # m/s^2
  # 5.7: the sum of the CALIBRATED terms of the stamps' own code points, ns (bench measurements, 99.9th percentile:
  # statistics, not proofs). An unmeasured term contributes 0 and sets its bit in timeFlags. A consumer that needs a total
  # it can rely on requires timeFlags == 0 and uses syncBoundNs + stampBoundNs.
  stampBoundNs @25 :UInt64;
  # One bit per term that is NOT calibrated: 0 asymmetryUncalibrated, 1 sofUncalibrated, 2 rowTimingUncalibrated,
  # 3 exposureUncertain, 4 videoFrameIdUnverified, 5 imuInt1Uncalibrated, 6 imuGroupDelayFromDatasheet,
  # 7 clockModelUnverified, 8 clockModelViolated.
  timeFlags @26 :UInt16;
}

# One per video access unit written (or dropped) by podlinkd; names where it is in the pod_*.hevc files.
struct PodEncodeIdx @0xbf18a11f4f96b5d5 {
  version @0 :UInt16;
  pod @1 :UInt8;
  side @2 :PodSide;
  cam @3 :UInt8;
  frameId @4 :UInt32;
  auSeq @5 :UInt32;                      # per camera; gap = dropped in the pod's video queue
  seq @6 :UInt32;                        # bulk endpoint sequence
  codec @7 :Codec;
  flags @8 :UInt16;                      # wire flags: 0 keyframe, 1 carries parameter sets, 2 units dropped before this one
  written @9 :Bool;                      # false: dropped (before the first keyframe, or by the writer queue); no file position
  segmentNum @10 :Int32;                 # loggerd segment directory number of the file, -1 if not written
  fileOffset @11 :UInt64;
  length @12 :UInt32;
  width @13 :UInt16;
  height @14 :UInt16;
  sofPodNs @15 :UInt64;
  encPodNs @16 :UInt64;
  txPodNs @17 :UInt64;
  timesConverted @18 :Bool;
  midExposureValid @19 :Bool;
  sofNs @20 :UInt64;
  midExposureNs @21 :UInt64;
  encNs @22 :UInt64;
  txNs @23 :UInt64;
  rxNs @24 :UInt64;
  writtenNs @25 :UInt64;                 # comma, write to the file returned
  syncState @26 :PodSyncState;
  # Bound on the conversion error of the oldest stamp of this message, ns; UINT64_MAX with timesConverted == false (see PodFrame).
  syncBoundNs @27 :UInt64;
  pubNs @28 :UInt64;
  # 5.7: the sum of the CALIBRATED terms of the stamps' own code points, ns (bench measurements, 99.9th percentile:
  # statistics, not proofs). An unmeasured term contributes 0 and sets its bit in timeFlags. A consumer that needs a total
  # it can rely on requires timeFlags == 0 and uses syncBoundNs + stampBoundNs.
  stampBoundNs @29 :UInt64;
  # One bit per term that is NOT calibrated: 0 asymmetryUncalibrated, 1 sofUncalibrated, 2 rowTimingUncalibrated,
  # 3 exposureUncertain, 4 videoFrameIdUnverified, 5 imuInt1Uncalibrated, 6 imuGroupDelayFromDatasheet,
  # 7 clockModelUnverified, 8 clockModelViolated.
  timeFlags @30 :UInt16;
  # written == false only: the camera had not started recording yet in this route (no segment directory, no space grant yet,
  # before its first keyframe), or the route had ended (drive over). Such a unit is legitimately outside the recording, not a loss.
  # False for a unit lost while the camera was recording.
  preStart @31 :Bool;

  enum Codec {
    h264 @0;
    h265 @1;
  }
}

# podtrackd output, 20 Hz. Frame: vehicle, x forward, y left, origin at the rear-axle centre on the ground, metres.
# Time: comma CLOCK_BOOTTIME. A zone that is not provably known is `unknown`; nothing may read it as `free`.
struct PodTracks @0xc679046b2570d6f8 {
  version @0 :UInt16;
  validTimeNs @1 :UInt64;                # the time the state refers to
  tracks @2 :List(Track);
  laneStationsM @3 :List(Float32);       # x of the fixed stations shared by every lane boundary
  laneBoundaries @4 :List(LaneBoundary);
  left @5 :Zone;
  right @6 :Zone;
  health @7 :Health;
  # Delay compensation (POD_TRACKER_LATENCY_ONE_STATE.md 2.8). With it on, validTimeNs is the REFERENCE time the tracks and the zones
  # are predicted to (link receive stamp + processing allowance, boot clock) and measTimeNs is the time of the measurements the filters
  # hold (the end of the last stepped window); each track's `comp` is what the prediction added. 0 = this writer does not compensate
  # (validTimeNs is then the measurement time, as before): an old or non-compensating message reads exactly as it did.
  measTimeNs @8 :UInt64;
  # The road edge (kerb, end of the asphalt) beside our car, per side. INFORMATION ONLY: nothing may act on it; no zone state or lane change
  # depends on it. It is the nearest place of the ONE edge the tracker follows: a nearer edge can go unseen, and a far value never proves that
  # there is room. A value can be lane paint or a slab joint and not an edge at all, above all under 0.8 m. sigma does not cover either error.
  # valid false = NOT KNOWN: a reader must never take it as "no edge" or "free" (about half of the near edges are not known). An old or
  # empty message reads as not known. An edge beside us says nothing outside xFrom .. xTo.
  nearEdgeLeft @9 :NearEdge;
  nearEdgeRight @10 :NearEdge;

  struct NearEdge {
    valid @0 :Bool;                      # false: NOT KNOWN; dist, sigma, xFrom, xTo, age and id are then 0
    dist @1 :Float32;                    # m from our car's BODY SIDE to the nearest place of the tracked edge, > 0 and < 6
    sigma @2 :Float32;                   # m, one standard deviation of the distance IF it is that edge
    xFrom @3 :Float32;                   # stretch along our body the edge is known on (vehicle frame x), inside the body
    xTo @4 :Float32;
    age @5 :Float32;                     # s before validTimeNs that a camera last saw the edge there
    id @6 :UInt32;                       # the same id = the same edge as before; a change = another edge, not a jump of the same one
    source @7 :Source;
    reason @8 :Reason;                   # why not known; `none` exactly when valid
    pictures @9 :UInt16;                 # camera pictures of the last 3 s that support the stretch

    enum Source {
      none @0;
      trackedEdge @1;                    # the tracker's road-edge line
      lineMap @2;                        # reserved
    }

    enum Reason {
      noData @0;                         # first value: an unset or old message. The side's cameras deliver nothing usable
      none @1;                           # valid
      noStations @2;                     # fewer than 3 points of the tracked edge beside us (nothing tracked there, which is not "no edge")
      spread @3;                         # the points disagree by 0.8 m or more
      range @4;                          # outside the believable range and neither of the two below (not a number)
      hold @5;                           # not yet steady for 0.5 s
      support @6;                        # the lane model itself showed an edge there in fewer than 8 pictures of the last 3 s
      badValue @7;                       # a value that cannot be true, or a failure of this signal, was withheld
      tooNear @8;                        # 0.2 m or less from the body side, or inside the body (maybe a wrong line): never read as far
      tooFar @9;                         # 6 m or more
    }
  }

  struct Track {
    id @0 :UInt32;
    classProbs @1 :List(Float32);        # in PodDetections.Detection.Class order
    existence @2 :Float32;
    x @3 :Float32;
    y @4 :Float32;
    heading @5 :Float32;                 # rad, 0 = +x, counter-clockwise
    length @6 :Float32;
    width @7 :Float32;
    speed @8 :Float32;                   # m/s along the heading
    covariance @9 :List(Float32);        # row-major 4 x 4 over (x, y, heading, speed)
    nearestX @10 :Float32;               # point of the rectangle nearest to the ego
    nearestY @11 :Float32;
    flags @12 :UInt32;                   # bit 0 coasting (no measurement this cycle), 1 parked, 2 newly confirmed, 3 diagnostic: point and rectangle states disagree, or the rectangle was withheld by the publish-time gate (the track is then published from its point state; the zone reads that one estimate), bit 4 the track lies beyond the trusted range of the camera that covers it (published, not counted by the zone)
    seenByMask @13 :UInt8;               # bit = side * 2 + cam, side 0 left, 1 right, cam as on the wire
    lastMeasurementNs @14 :UInt64;
    comp @15 :List(Float32);             # 3 entries (dx, dy, dpsi): x, y, heading minus what they were at measTimeNs, so x - comp[0] is where the filter holds the car; empty = no compensation
  }

  struct LaneBoundary {
    id @0 :UInt32;
    kind @1 :Kind;
    existence @2 :Float32;
    y @3 :List(Float32);                 # lateral position at each station; NaN where not estimated
    variance @4 :List(Float32);

    enum Kind {
      lane @0;
      roadEdge @1;
    }
  }

  struct Zone {
    state @0 :State;
    probability @1 :Float32;             # of occupied; 0 when unknown
    occupyingIds @2 :List(UInt32);
    reason @3 :UnknownReason;            # why not free; may stand beside occupied.  state: unknown = not functional, occupied = not clear, free = clear
    sinceNs @4 :UInt64;                  # comma time the current state began
    calibrationMeasured @5 :Bool;        # the side's calibration has provenance "measured"; false (also for an old message) = for
                                         # inspection only: the lane-change hook must not act on this zone
    verdictTimeNs @6 :UInt64;            # the time this verdict refers to (boot clock): validTimeNs of the output it was computed from; 0 = not stated
                                         # (an old message, or unknown). A consumer must not read `free` from a verdict older than its own limit.
    rangeCoversZone @7 :Bool;            # the trusted range of the side's cameras reaches the whole part of the zone each covers: the one condition `free` needs
                                         # on range grounds (while it is false the zone never reads `free`, though `occupied` is still published from a track inside
                                         # the range). false (also an old message) = this side cannot yet clear a lane change: the pod icon is green only while true.
    sight @8 :Sight;                     # whether the side's cameras are known to see. `free` may start an automatic lane change only with `alive`.

    enum Sight {
      none @0;                           # first value: not known (also an old message), or a camera is not shown to see
      alive @1;                          # every camera of the side is shown to deliver a living picture
      assumed @2;                        # development trees only: the pods cannot say yet, nothing was checked
    }

    enum State {
      unknown @0;                        # first value: an unset or old message reads as unknown
      free @1;
      occupied @2;
    }

    enum UnknownReason {
      none @0;
      disconnected @1;
      stale @2;
      unsynced @3;
      uncalibrated @4;
      fault @5;
      warmup @6;                         # first 0.5 s after (re)start
      ego @7;                            # no usable ego motion source (no yaw rate / speed)
      hidden @8;                         # occupied: a car last seen outside is predicted in the zone, not detected (<= 2 s)
      occluded @9;   # occupied: the hold of a car seen in the zone expired and its place cannot be seen
      noEvidence @10;                    # occupied: everything works, the zone was not seen empty
      noView @11;                        # unknown: a camera is not shown to see.  occupied: a road user vanished in the zone a moment ago
      unconfirmed @12;                   # occupied: the pictures showed something there that the tracks do not
    }
  }

  struct Health {
    measurementsUsed @0 :UInt32;         # since start
    refusedSyncBound @1 :UInt32;         # syncBoundNs > 5 ms
    refusedAge @2 :UInt32;               # no longer incremented (the window rule replaced the age test, see refusedLate); kept for compatibility
    reorderDelayMs @3 :Float32;          # the latency budget in use, ms: a 0.1 s window closes this long after its end
    cycleMs @4 :Float32;
    podsUsed @5 :UInt8;                  # bit per side: 0 left, 1 right
    refusedUnsynced @6 :UInt32;          # sync state not locked / holdover, or times not converted
    droppedCycles @7 :UInt32;            # whole cycles dropped, oldest first, because the core was behind
    processMsP50 @8 :Float32;            # core processing time per cycle, last 100 cycles
    processMsP99 @9 :Float32;
    leftAgeMs @10 :Float32;              # per-side freshness: now - time of the newest processed measurement; -1 never
    rightAgeMs @11 :Float32;
    backlogCycles @12 :UInt8;            # cycles waiting for the core when this message was made
    refusedLate @13 :UInt32;             # frame parts (detections or lanes) that arrived after their window had closed, since start
    core @14 :UInt8;                     # tracker core in use: 0 python reference, 1 native
    yawSource @15 :UInt8;                # ego yaw rate: 0 none, 1 gyroscope, 2 carState.yawRate
    yawBiasRadS @16 :Float32;            # gyro yaw bias estimated at standstill
    mountIdentity @17 :Bool;             # gyro used with an identity device mount (no valid extrinsicsCalibration)
    gravityMask @18 :UInt8;              # cameras fed with pod-IMU gravity: bit side*2+cam; others run without the IMU prior
    refusedUncalibrated @19 :UInt32;     # frames of a camera without calibration
    coreErrors @20 :UInt32;              # cycles that raised (core factory, measurement building, step): core rebuilt, both sides unknown
    workerErrors @21 :UInt32;            # exceptions that reached the worker loop
    malformedItems @22 :UInt32;          # detections / lines / frames dropped for their shape
    incompleteFrames @23 :UInt32;        # frames whose detection part never arrived
    egoRefused @24 :UInt32;              # carState / gyroscope samples whose converted time was implausible
    staleCameraMask @25 :UInt8;          # calibrated cameras without a fresh frame: bit side*2+cam
    nonMeasuredMask @26 :UInt8;          # bit per side (0 left, 1 right): calibration provenance is not "measured"
    rejectedCalibrationMask @27 :UInt8;  # bit per side: a calibration file was refused because its geometry belongs to the other side
    refusedLateByCamera @28 :List(UInt32);   # 4 entries, index side*2+cam: detection parts refused late, since start
    lateCameraMask @29 :UInt8;           # bit side*2+cam: >= 10 % of that camera's frames of the last 2 s were refused late (a report, not a zone state)
    droppedFrames @30 :UInt32;           # frames inside the cycles dropped for overload (droppedCycles)
    photonToRxMsP50 @31 :List(Float32);  # 4 entries, index side*2+cam: mid-exposure to the daemon's receipt of the frame, ms, last 200 frames; -1 none yet
    photonToRxMsP99 @32 :List(Float32);
    latencyOverMask @33 :UInt8;          # bit side*2+cam: photonToRxMsP99 above the 100 ms photon-to-USB-packet budget (the pod is slower than the budget allows)
    procRxMsP99 @34 :Float32;            # daemon receipt of the newest frame of a cycle to the cycle's output, ms, last 100 cycles
    procOver @35 :Bool;                  # procRxMsP99 above the processing allowance the reference time assumes (T_PROC, 10 ms)
    crossPodN @37 :List(UInt32);         # 5 entries, range bins [0,5) [5,10) [10,15) [15,25) [25,inf) m: updates of an established track by the pod that did not update it last, since the core started
    crossPodMeanM @38 :List(Float32);    # 5 entries: their mean innovation along the line of sight, m, + when the pod with the higher number reads farther out; 0 where none. A persistent non-zero mean is the calibration difference of the two pods
    compClamped @36 :UInt32;             # outputs whose lead (reference time minus measurement time) was outside 0..160 ms and was clamped, since start
    # Live calibration (POD_TRACKER_HANDOVER.md 4.4, H4): the one core is never rebuilt; counters of the daemon (output only)
    calibrationSeq @39 :UInt32;          # calibration changes applied to the core (add, refine, reseat, remove), since start
    calibrationTimeNs @40 :UInt64;       # arrival (boot clock) of the podCalibration message or calibration file read in force
    reseatCount @41 :UInt32;             # re-seats applied (that camera's tracks retired)
    calibRejected @42 :UInt32;           # calibrations the core refused, and malformed podCalibration pods (nothing changed)
    calibJumpUnannounced @43 :UInt32;    # re-seats made only because the step exceeded 1.0 deg / 5 cm without a mount event
    refineCount @44 :UInt32;             # refinements applied (nothing retired, plane filter re-based)
    lastCalibMode @45 :UInt8;            # the last change: 0 none, 1 add, 2 refine, 3 reseat, 4 remove
    refusedCalibration @46 :UInt32;      # per-frame path: frames older than the last calibration change, refused (the replay log does not cross it)
    coverageFailMask @47 :UInt8;         # bit per side: the cameras' declared fields do not cover the zone (that side reads unknown / uncalibrated)
    # Where the ego car's zone comes from (podtrackd; design 8.3). unknown (@0) = what an empty / unset message reads as: it never claims live data;
    # live = the carParams of this drive with a usable wheelbase; persisted = the car stored by the last drive, widened to the padded generic zone until
    # the live message arrives; genericPadded = no car known, or a live message whose wheelbase is unusable: the front edge is padded long.
    enum ZoneSource { unknown @0; live @1; persisted @2; genericPadded @3; }
    zoneSource @48 :ZoneSource;
    persistedCarUnreadable @49 :UInt32;  # start-up reads of the stored car that failed (not counting "nothing stored")
    ownCarIgnoredByCamera @50 :List(UInt32);  # 4 entries, index side*2+cam: boxes ignored as lying on our own car, since start
  }
}


# ---- Side pod calibration (design POD_CALIBRATION_DESIGN.md 4.1, section 8.2; Event @161, 4 Hz) ----
# Published by podcalibd. NOT logged by loggerd (upload isolation): podlog records it. Unknown-value rules for readers:
# an enum number this schema does not know (a newer writer) is read as the last-resort value of its enum: Status -> treat as
# `invalid`, Reason -> show the identifier only, Req -> ignore the row, SideSource / Source -> as `none` / `prior`.
# Every enum's @0 is the safe default of an empty message (uncalibrated, no reason, no source).
struct PodCalibration @0x94fc195041b90f22 {
  version @0 :UInt16;                    # 2
  resetGeneration @1 :Text;              # echo of the generation in Params SidePodCalibrationReset, "" before any
  commaCalibrated @2 :Bool;
  pods @3 :List(Pod);

  struct Pod {
    serial @0 :Text;
    slot @1 :UInt8;
    connected @2 :Bool;
    status @3 :Status;
    progress @4 :UInt8;                  # percent over the status rows; 100 if and only if calibrated
    reasons @5 :List(Reason);
    side @6 :PodSide;
    sideSource @7 :SideSource;
    sideConfirmed @8 :Bool;
    rpy @9 :List(Float32);               # pod body -> vehicle, rad: roll, pitch, yaw
    rpyStd @10 :List(Float32);
    position @11 :List(Float32);         # x, y, z (height) in use, m, vehicle frame
    positionStd @12 :List(Float32);
    positionSource @13 :Source;
    factoryCrc @14 :UInt32;
    factorySource @15 :Text;             # jigId; "design" = stub record
    cameras @16 :List(Camera);
    requirements @17 :List(Requirement);
    waitingFor @18 :List(Req);
    mountEvents @19 :UInt16;             # "moved" events (M1-M3) only
    sinceNs @20 :UInt64;                 # input-clock time at which the current status began
    refinement @21 :UInt8;               # percent over the refinement rows
    tiltMaxDeg @22 :Float32;             # largest A3 tilt change this drive
    handlingMaxDeg @23 :Float32;         # [4.2] largest M3 integral (pod against comma, 2 s) this drive; no handling: under 2.5
    disturbances @24 :UInt16;            # [4.2] S1 openings (a pod that turned by itself at rest), and W1 openings, also while driving: never events
    m1ReadingDeg @25 :Float32;           # [4.3] gravity change read at the last counted link-up (NaN: none / skipped)
    turnsApplied @26 :UInt16;            # [4.3] turns applied by S2 or the direction step (never events)
    restTurnMax @27 :Float32;            # [4.3] largest S2 reading this drive divided by its threshold (no turn: under 0.7)
    laneMount @28 :LaneMount;            # is the pod mounted inside its lane model's range (podcal/lane_range.py)
    # where each camera's angle inside the pod body comes from.  Both false: the drawing (also every message older than the fields).  Two
    # bits and no enum: they fit in the struct's padding, so a pod without measured angles publishes the same bytes as before them
    cameraAnglesMeasured @29 :Bool;      # the measured angles of the pod's calibration file are in use
    cameraAnglesRefused @30 :Bool;       # the file holds measured angles that are not used: the drawing's, with the larger stated error
  }

  enum LaneMount {
    notJudged @0;                        # whenever the pod is not calibrated (and in messages older than the field)
    inRange @1;
    outside @2;
  }

  struct Camera {
    role @0 :UInt8;                      # 0 forward, 1 rear
    physical @1 :UInt8;
    vehicleFromCamera @2 :List(Float32); # 9, row-major
    rpyStd @3 :List(Float32);            # rad
    trustedRangeM @4 :Float32;
    mountBand @5 :UInt8;                 # 0 full, 1 reduced, 2 invalid
    laneWindowDx @6 :Int16;              # sensor px, wanted
    laneWindowDy @7 :Int16;
    detWindowDy @8 :Int16;
    framesUsed @9 :UInt32;
    framesRejected @10 :UInt32;
    outlineState @11 :OutlineState;      # the pod's learned outline of our own car in this camera
    outlineProgress @12 :UInt8;          # 0-100; 100 only when learned
    outlineId @13 :UInt32;               # checksum of the accepted outline; 0 = use none
    # WHAT AN ID MEANS: this line was learned from pictures for this pod, seat and camera; it passes the checks for the angles and errors in the
    # same message; the learner is alive in this boot, and a picture has loaded since it started and within the last 10 minutes of asking.
    # USE IT ONLY to cut lane / road-edge points through LineCut, after validating with the consumer's own camera model and comparing the id.
    # IT DOES NOT MEAN that our whole body is inside the line, NOR that a detection outside the line is not our own car.
  }

  enum OutlineState {
    off @0;
    learning @1;
    learned @2;
    rejected @3;
    gaveUp @4;
  }

  struct Requirement {
    kind @0 :Req;
    have @1 :UInt16;
    need @2 :UInt16;
    group @3 :UInt8;                     # 0 status row, 1 refinement row
  }

  enum Req {
    headingEvents @0;
    rotation @1;
    laneFront @2;
    laneRear @3;
    sideCheck @4;
    commaReady @5;
    lanePairs @6;
    sideDecision @7;
    gravityRoll @8;
    laneBlock @9;                        # [4.2] design 6.4 (b): one lane block since this link-up
  }

  enum Status {
    uncalibrated @0;
    calibrating @1;
    calibrated @2;
    recalibrating @3;
    invalid @4;
  }

  enum SideSource {
    none @0;
    detected @1;
    manual @2;
  }

  enum Source {
    prior @0;
    override @1;
  }

  enum Reason {
    none @0;
    needAcceleration @1;
    needTurns @2;
    needStraightRoad @3;
    needLaneLines @4;
    needLaneWander @5;
    commaNotCalibrated @6;
    noFactoryRecord @7;
    mountChanged @8;                     # the "moved" event (M1-M3 only)
    notMounted @9;
    upsideDown @10;
    tiltedUp @11;
    tiltedDown @12;
    rolled @13;
    turnedForward @14;
    turnedRearward @15;
    sideConflict @16;
    sideMismatch @17;
    sideContradicted @18;
    visionDisagrees @19;
    heightSuspect @20;
    imuDead @21;
    unsynced @22;
    redoRequested @23;                   # the user asked for "redo calibration" (distinct from mountChanged)
    roleMismatch @24;
    sourcesDisagree @25;
  }
}

# The Accord radar's own track list, read over XCP (starpilot/car/honda/array_b_recorder.py). LOG ONLY: a reference for
# vehicles in front. Nothing that drives the car subscribes to it. The event is valid while the radar session is up.
struct AccordRadarLog @0xc3a1f4b09d5e7a12 {
  vEgo @0 :Float32;              # m/s, the ego speed when the tracks were collected
  tracks @1 :List(Track);        # nearest first

  struct Track {
    slot @0 :UInt8;              # 0..39, the radar's own record
    trackId @1 :UInt32;          # ours, new when the slot takes a new object
    dRel @2 :Float32;            # m ahead of the radar (class offset already taken out, see rangeAheadM)
    yRel @3 :Float32;            # m, left positive
    vRel @4 :Float32;            # m/s relative to the ego, positive pulling away
    vLat @5 :Float32;            # m/s, lateral, left positive
    aRel @6 :Float32;            # m/s^2, as the radar reports it
    stage @7 :Text;              # measured | stale | coasting | birth | other
    measured @8 :Bool;           # the radar measured it and the range read is at most 200 ms old
    ghost @9 :Bool;              # flagged by the radar; do not use
    inPath @10 :Bool;
    age @11 :UInt16;             # radar cycles the radar has held it
    flags @12 :UInt16;           # the radar's flag word as sent
    quality @13 :UInt8;
    classConfidence @14 :UInt8;
    rangeAheadM @15 :Float32;    # subtracted from the radar's range for this object's class
    kinAgeMs @16 :Float32;       # age of dRel / vRel / aRel when published
    latAgeMs @17 :Float32;       # age of yRel / vLat, -1 never read (yRel is then not valid)
  }
}
