//! Machines and tools that come with the program. They are offered beside the
//! user's own, and never written to the data directory.

use camulator::machine::Machine;
use camulator::tool::ToolLibrary;
use serde_json::{json, Value};

const TOOLS: &str = include_str!("../../../tools/ai-unverified.json");
const MACHINES: &[&str] = &[
    include_str!("../../../machines/makera-z1-pro.json"),
    include_str!("../../../machines/ai-unverified/generic-grbl.json"),
    include_str!("../../../machines/ai-unverified/generic-linuxcnc.json"),
    include_str!("../../../machines/ai-unverified/genmitsu-3018.json"),
    include_str!("../../../machines/ai-unverified/genmitsu-proverxl-4030.json"),
    include_str!("../../../machines/ai-unverified/haas-mini-mill.json"),
    include_str!("../../../machines/ai-unverified/haas-vf-2.json"),
    include_str!("../../../machines/ai-unverified/longmill-mk2.json"),
    include_str!("../../../machines/ai-unverified/makera-carvera-air.json"),
    include_str!("../../../machines/ai-unverified/makera-carvera.json"),
    include_str!("../../../machines/ai-unverified/onefinity-buildbotics.json"),
    include_str!("../../../machines/ai-unverified/shapeoko-belt.json"),
    include_str!("../../../machines/ai-unverified/tormach-1100m.json"),
    include_str!("../../../machines/ai-unverified/tormach-440-770m.json"),
    include_str!("../../../machines/ai-unverified/tormach-770mx-1100mx.json"),
    include_str!("../../../machines/ai-unverified/x-carve.json"),
];

pub(crate) fn presets() -> serde_json::Result<Value> {
    let machines: Vec<Machine> =
        MACHINES.iter().map(|text| serde_json::from_str(text)).collect::<serde_json::Result<_>>()?;
    let library: ToolLibrary = serde_json::from_str(TOOLS)?;
    Ok(json!({ "machines": machines, "tools": library.tools }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_preset_is_valid_and_says_if_nobody_checked_it() {
        const MARK: &str = " (AI, unverified)";
        serde_json::from_str::<ToolLibrary>(TOOLS).unwrap().validate().unwrap();
        let presets = presets().unwrap();
        for tool in presets["tools"].as_array().unwrap() {
            assert!(tool["name"].as_str().unwrap().ends_with(MARK), "{tool}");
        }
        let folder = concat!(env!("CARGO_MANIFEST_DIR"), "/../../machines/ai-unverified");
        assert_eq!(std::fs::read_dir(folder).unwrap().count() + 1, MACHINES.len());
        for (i, value) in presets["machines"].as_array().unwrap().iter().enumerate() {
            let machine: Machine = serde_json::from_value(value.clone()).unwrap();
            machine.validate().unwrap();
            // The first is the Z1, whose numbers have a source.
            assert_eq!(machine.name.ends_with(MARK), i > 0, "{}", machine.name);
            assert_eq!(machine.notes.starts_with("AI, unverified: "), i > 0, "{}", machine.name);
        }
    }
}
