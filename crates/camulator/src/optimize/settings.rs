//! What the user chooses about optimizing, and which values it cannot have.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::geom::{positive, sane, zero_or_more, Error, Result};

/// What the user chooses about optimizing. Lengths mm, feeds mm/min.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(from = "SettingsRead")]
pub struct OptimizeSettings {
    /// Air shorter than this, in mm of feed travel, is left as it is.
    pub min_air_run: f64,
    /// How far before the next cut a G0 ends and the feed starts again.
    pub lead_in: f64,
    /// Where relinks go up and travel, in program coordinates: the zero as it
    /// was at the start, whatever G92 does. None is the recommended height.
    pub retract_z: Option<f64>,
    /// Gap where the rapid down ends and the plunge feed starts.
    pub plunge_gap: f64,
    pub plunge_feed: f64,
    /// None leaves every feed as it is.
    #[serde(default)]
    pub slow_down: Option<SlowDown>,
}

/// As in a job file, which may still have the `clearance` of old.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SettingsRead {
    min_air_run: f64,
    lead_in: f64,
    #[serde(default)]
    retract_z: Option<f64>,
    /// Above the stock. Not used any more.
    #[serde(default, rename = "clearance")]
    _clearance: Option<f64>,
    plunge_gap: f64,
    plunge_feed: f64,
    #[serde(default)]
    slow_down: Option<SlowDown>,
}

impl From<SettingsRead> for OptimizeSettings {
    fn from(read: SettingsRead) -> Self {
        let SettingsRead { min_air_run, lead_in, retract_z, plunge_gap, .. } = read;
        let SettingsRead { plunge_feed, slow_down, .. } = read;
        OptimizeSettings {
            min_air_run,
            lead_in,
            retract_z,
            plunge_gap,
            plunge_feed,
            slow_down,
        }
    }
}

/// Feed moves with a higher load get a lower F.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SlowDown {
    /// Tool number to mm3/min. A tool without one is not slowed for its load.
    pub max_load: BTreeMap<u32, f64>,
    /// No F is lowered below this.
    pub min_feed: f64,
}

/// Every setting that has a value it cannot have, by its path in the job JSON.
pub(crate) fn setting_problems(settings: &OptimizeSettings) -> Vec<(String, Error)> {
    let mut problems = Vec::new();
    let mut add = |field: String, result: Result<()>| {
        if let Err(error) = result {
            problems.push((format!("optimize.{field}"), error));
        }
    };
    let values = [
        ("minimum air run", "min_air_run", settings.min_air_run),
        ("lead-in", "lead_in", settings.lead_in),
        ("plunge gap", "plunge_gap", settings.plunge_gap),
        ("plunge feed", "plunge_feed", settings.plunge_feed),
    ];
    for (name, field, value) in values {
        add(field.into(), zero_or_more(&format!("the {name}"), value));
    }
    if let Some(z) = settings.retract_z.filter(|&z| !sane(z)) {
        add("retract_z".into(), Err(Error::new(format!("the retract height cannot be {z}"))));
    }
    if settings.plunge_feed == 0.0 {
        let error = Error::new("the plunge feed must be more than zero");
        add("plunge_feed".into(), Err(error));
    }
    if let Some(slow_down) = &settings.slow_down {
        for (tool, &limit) in &slow_down.max_load {
            let valid = positive(&format!("the load limit of T{tool}"), limit);
            add(format!("slow_down.max_load.{tool}"), valid);
        }
        add("slow_down.min_feed".into(), positive("the lowest feed", slow_down.min_feed));
    }
    problems
}
