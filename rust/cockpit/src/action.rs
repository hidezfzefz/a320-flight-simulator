//! Action vocabulary for cockpit interactions.
//!
//! This is the *interaction model* only. No mesh, texture or renderer code lives
//! in this crate. Each variant identifies a user intent; `Cockpit::apply_action`
//! turns it into a change in `CockpitControls` (see `controls.rs`).

/// The two CFM56-5B start selectors. Index 0 is ENG 1, index 1 is ENG 2.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum EngineId {
    One,
    Two,
}

impl EngineId {
    pub const ALL: [Self; 2] = [Self::One, Self::Two];
    pub const COUNT: usize = 2;

    /// Zero-based index into the `[bool; 2]` / `[EngineStartMode; 2]` arrays.
    pub fn index(self) -> usize {
        match self {
            Self::One => 0,
            Self::Two => 1,
        }
    }

    /// Turns an index into an engine id, saturating on out-of-range input.
    pub fn from_index(index: usize) -> Self {
        Self::ALL[index.min(Self::COUNT - 1)]
    }
}

/// Detents of an engine start selector, ordered from OFF towards IGNITION.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum EngineStartMode {
    Off,
    Crank,
    Start,
    Ignition,
}

impl EngineStartMode {
    pub const ALL: [Self; 4] = [Self::Off, Self::Crank, Self::Start, Self::Ignition];
    pub const COUNT: usize = 4;

    pub fn index(self) -> usize {
        match self {
            Self::Off => 0,
            Self::Crank => 1,
            Self::Start => 2,
            Self::Ignition => 3,
        }
    }

    pub fn from_index(index: usize) -> Self {
        Self::ALL[index.min(Self::COUNT - 1)]
    }

    /// Applies a clamped detent delta. Positive moves towards IGNITION.
    pub fn stepped(self, delta: i32) -> Self {
        let current = self.index() as i64;
        let next = (current + delta as i64).clamp(0, (Self::COUNT - 1) as i64);
        Self::from_index(next as usize)
    }
}

/// Fuel pump switches on the overhead panel.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum FuelPump {
    MainLeft,
    MainRight,
    CenterLeft,
    CenterRight,
    Apu,
}

impl FuelPump {
    pub const ALL: [Self; 5] = [
        Self::MainLeft,
        Self::MainRight,
        Self::CenterLeft,
        Self::CenterRight,
        Self::Apu,
    ];
    pub const COUNT: usize = 5;

    pub fn index(self) -> usize {
        match self {
            Self::MainLeft => 0,
            Self::MainRight => 1,
            Self::CenterLeft => 2,
            Self::CenterRight => 3,
            Self::Apu => 4,
        }
    }
}

/// Hydraulic pump switches. Engine-driven pumps are modelled as switchable
/// inputs even though on the real aircraft they follow the engine; this is a
/// deliberately explicit simplification of the control channel.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum HydraulicPump {
    BlueElectric,
    GreenEngineDriven,
    YellowEngineDriven,
    YellowElectric,
}

impl HydraulicPump {
    pub const ALL: [Self; 4] = [
        Self::BlueElectric,
        Self::GreenEngineDriven,
        Self::YellowEngineDriven,
        Self::YellowElectric,
    ];
    pub const COUNT: usize = 4;

    pub fn index(self) -> usize {
        match self {
            Self::BlueElectric => 0,
            Self::GreenEngineDriven => 1,
            Self::YellowEngineDriven => 2,
            Self::YellowElectric => 3,
        }
    }
}

/// Air-conditioning / pneumatic panel switches.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum AirConditioning {
    Pack1,
    Pack2,
    RecirculationFan,
    Bleed1,
    Bleed2,
    ApuBleed,
}

impl AirConditioning {
    pub const ALL: [Self; 6] = [
        Self::Pack1,
        Self::Pack2,
        Self::RecirculationFan,
        Self::Bleed1,
        Self::Bleed2,
        Self::ApuBleed,
    ];
    pub const COUNT: usize = 6;

    pub fn index(self) -> usize {
        match self {
            Self::Pack1 => 0,
            Self::Pack2 => 1,
            Self::RecirculationFan => 2,
            Self::Bleed1 => 3,
            Self::Bleed2 => 4,
            Self::ApuBleed => 5,
        }
    }
}

/// Cockpit light switches. `Off`/`Dim`/`Bright` are switch positions, not a
/// photometric model; the rendering agent decides how to depict them.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum LightId {
    Overhead,
    Instrument,
    Flood,
    Annunciator,
    Logo,
    Navigation,
    Beacon,
    Strobe,
    Wing,
    Landing,
    Taxi,
    Cabin,
}

impl LightId {
    pub const ALL: [Self; 12] = [
        Self::Overhead,
        Self::Instrument,
        Self::Flood,
        Self::Annunciator,
        Self::Logo,
        Self::Navigation,
        Self::Beacon,
        Self::Strobe,
        Self::Wing,
        Self::Landing,
        Self::Taxi,
        Self::Cabin,
    ];
    pub const COUNT: usize = 12;

    pub fn index(self) -> usize {
        match self {
            Self::Overhead => 0,
            Self::Instrument => 1,
            Self::Flood => 2,
            Self::Annunciator => 3,
            Self::Logo => 4,
            Self::Navigation => 5,
            Self::Beacon => 6,
            Self::Strobe => 7,
            Self::Wing => 8,
            Self::Landing => 9,
            Self::Taxi => 10,
            Self::Cabin => 11,
        }
    }
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum LightState {
    #[default]
    Off,
    Dim,
    Bright,
}

impl LightState {
    /// Cycles Off -> Dim -> Bright -> Off.
    pub fn cycled(self) -> Self {
        match self {
            Self::Off => Self::Dim,
            Self::Dim => Self::Bright,
            Self::Bright => Self::Off,
        }
    }
}

/// Two-position gear lever.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum GearLeverPosition {
    Up,
    Down,
}

impl GearLeverPosition {
    pub fn toggle(self) -> Self {
        match self {
            Self::Up => Self::Down,
            Self::Down => Self::Up,
        }
    }
}

/// The five documented flap handle detents. No aerodynamic angles are implied.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum FlapDetent {
    D0,
    D1,
    D2,
    D3,
    Full,
}

impl FlapDetent {
    pub const ALL: [Self; 5] = [Self::D0, Self::D1, Self::D2, Self::D3, Self::Full];
    pub const COUNT: usize = 5;

    pub fn index(self) -> usize {
        match self {
            Self::D0 => 0,
            Self::D1 => 1,
            Self::D2 => 2,
            Self::D3 => 3,
            Self::Full => 4,
        }
    }

    pub fn from_index(index: usize) -> Self {
        Self::ALL[index.min(Self::COUNT - 1)]
    }

    /// Next detent, saturating at FULL.
    pub fn next(self) -> Self {
        Self::from_index(self.index() + 1)
    }

    /// Previous detent, saturating at 0.
    pub fn prev(self) -> Self {
        Self::from_index(self.index().saturating_sub(1))
    }
}

/// FCU rotary knobs with step detents.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum FcuKnob {
    Heading,
    Altitude,
    Speed,
}

/// FCU push-buttons. `apply_action` toggles the corresponding control latch;
/// AP1 and AP2 are mutually exclusive.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum FcuButton {
    Ap1,
    Ap2,
    FlightDirector,
    AutoThrust,
    Loc,
    Approach,
    Expedite,
    Nav,
    Heading,
    AltitudeHold,
    VerticalSpeed,
    SpeedMach,
}

/// MCDU key identifiers used by the interaction model. `Lsk(n)` uses a
/// one-based line-select-key number (1..=6); out-of-range values are clamped.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum McduKey {
    Lsk(usize),
    Clear,
    Delete,
    Enter,
    NextPage,
    PrevPage,
    Menu,
    FlightPlan,
    Legs,
    Perf,
    InitRef,
    Progress,
    FuelPred,
    NavRad,
    SecondaryFlightPlan,
    Dcdus,
    Atsu,
    Space,
    PlusMinus,
    Slash,
    /// Alphanumeric key entry (affects the scratchpad only).
    Char(char),
}

/// Selectable camera viewpoints. The renderer reads `active_camera` from
/// `CockpitControls`; this crate never touches the render backend.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum CameraId {
    Wide,
    Captain,
    FirstOfficer,
    Overhead,
    Pedestal,
    Pfd,
    Nd,
    Ecam,
    Exterior,
}

/// A single, explicit cockpit user intent. All payloads are plain data so this
/// enum is `Copy` and can be embedded directly in renderer panel-layout data.
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum CockpitAction {
    // ---- Overhead: electrical -------------------------------------------
    BatteryMaster(bool),
    ExternalPower(bool),
    ApuMaster(bool),
    ApuStart(bool),

    // ---- Overhead: engine start selectors --------------------------------
    /// Positive `delta` steps towards IGNITION, negative towards OFF.
    EngineStartSelector(EngineId, i32),

    // ---- Overhead: fuel / hydraulics / air conditioning ------------------
    FuelPump(FuelPump, bool),
    HydraulicPump(HydraulicPump, bool),
    AirConditioning(AirConditioning, bool),
    Light(LightId, LightState),

    // ---- Pedestal: gear, flaps, speedbrakes, parking brake --------------
    GearLever(GearLeverPosition),
    FlapHandle(FlapDetent),
    SpeedbrakeArm(bool),
    /// Extension fraction in `[0, 1]`; values outside are clamped.
    SpeedbrakeExtension(f64),
    ParkingBrake(bool),

    // ---- Direct flight-control inputs (sidestick / pedals / throttles) --
    /// Roll and pitch in `[-1, 1]`; out-of-range / non-finite values clamp.
    Sidestick {
        roll: f64,
        pitch: f64,
    },
    /// Rudder pedal in `[-1, 1]`.
    RudderPedal(f64),
    /// Pitch-trim wheel command in `[-1, 1]` (positive = nose-up trim).
    /// This is a real cockpit control, not an app-level physics write.
    PitchTrim(f64),
    /// Brake pedal pressures in `[0, 1]`.
    BrakePedals {
        left: f64,
        right: f64,
    },
    /// Throttle lever position in `[0, 1]`.
    ThrottleLever(EngineId, f64),

    // ---- FCU -------------------------------------------------------------
    /// Positive `delta` increases the selected value; ranges are clamped.
    FcuKnob(FcuKnob, i32),
    FcuButton(FcuButton),

    // ---- MCDU ------------------------------------------------------------
    McduKey(McduKey),

    // ---- Presentation ----------------------------------------------------
    Camera(CameraId),
}
