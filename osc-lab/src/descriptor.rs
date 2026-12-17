//! The servo's descriptor: the built-in one is the descriptor osc-servo-abi
//! exports from its control table (`ControlTable::FIELDS`), overlaid by any
//! operator descriptor in the config dir. Types, selection and the value
//! codec live in `osc_client::descriptor`.

use std::path::{Path, PathBuf};

use anyhow::{Context, Result, bail};
use osc_client::descriptor::{Descriptor, Field, Registry, Selection};
use osc_servo_abi::version::unpack_version;

/// The descriptor of the table layout this tool was built against, the
/// newest one osc-servo-abi ships.
pub fn builtin() -> Descriptor {
    Descriptor::parse(osc_servo_abi::descriptors::CURRENT).expect("the ABI's own descriptor parses")
}

/// The built-in overlaid by every external descriptor; an external file
/// sharing the built-in's model and major.minor replaces it.
pub fn load() -> Result<Registry> {
    let mut reg = Registry::new();
    reg.push(builtin());
    for path in external_paths()? {
        let text = std::fs::read_to_string(&path)
            .with_context(|| format!("reading descriptor {}", path.display()))?;
        reg.push(
            Descriptor::parse(&text)
                .with_context(|| format!("parsing descriptor {}", path.display()))?,
        );
    }
    Ok(reg)
}

/// Pick the descriptor for a servo-reported (model, packed fw). Returns the
/// selection plus any advisory note to print at the call site. A servo of
/// another table layout gets the client's update message whatever
/// descriptor names it: the captures take their registers from
/// osc-servo-abi's table, not from a descriptor.
pub fn select(reg: &Registry, model: u16, fw: u16) -> Result<(&Descriptor, Option<String>)> {
    if !osc_client::layout_matches(fw) {
        return Err(osc_client::Error::Layout { fw }.into());
    }
    let (major, minor, _) = unpack_version(fw);
    match reg.select(model, fw) {
        Selection::Exact(d) => return Ok((d, None)),
        Selection::OlderMinor(d) => {
            let note = format!(
                "note: descriptor {} is fw {}.{}, servo reports fw {major}.{minor}; fields added since are unnamed",
                d.model, d.firmware_major, d.firmware_minor
            );
            return Ok((d, Some(note)));
        }
        Selection::Incompatible { newest: (a, b) } => bail!(
            "no descriptor for model {model:#06x} fw {major}.{minor}; newest known {a}.{b}\ndrop a matching *.json in {}",
            external_dir().display(),
        ),
        _ => {}
    }
    let known: Vec<&Descriptor> = reg.iter().collect();
    // model 0 is unassigned (unprovisioned or dev firmware). With exactly
    // one descriptor known there is no ambiguity to resolve.
    if model == 0
        && let [only] = known.as_slice()
    {
        let note = format!(
            "note: servo model unassigned; assuming {} (the only known descriptor)",
            only.model
        );
        return Ok((only, Some(note)));
    }
    let mut known: Vec<String> = known
        .iter()
        .map(|d| {
            format!(
                "{} {}.{} ({:#06x})",
                d.model, d.firmware_major, d.firmware_minor, d.model_number
            )
        })
        .collect();
    known.sort();
    bail!(
        "no descriptor for model {model:#06x}; known: {}\ndrop a matching *.json in {}",
        known.join(", "),
        external_dir().display(),
    );
}

/// External descriptor directory: `$OSC_CONFIG_DIR/descriptors` else
/// `$HOME/.config/osc/descriptors`, the one `osc-bus` reads.
fn external_dir() -> PathBuf {
    if let Some(dir) = std::env::var_os("OSC_CONFIG_DIR") {
        return Path::new(&dir).join("descriptors");
    }
    let home = std::env::var_os("HOME").unwrap_or_default();
    Path::new(&home).join(".config/osc/descriptors")
}

/// Every `*.json` under the external dir, sorted for deterministic overlay.
/// A missing dir is not an error (operators need not have one).
fn external_paths() -> Result<Vec<PathBuf>> {
    let dir = external_dir();
    let entries = match std::fs::read_dir(&dir) {
        Ok(e) => e,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(Vec::new()),
        Err(e) => return Err(e).with_context(|| format!("reading {}", dir.display())),
    };
    let mut paths: Vec<PathBuf> = Vec::new();
    for entry in entries {
        let path = entry?.path();
        if path.extension().is_some_and(|e| e == "json") {
            paths.push(path);
        }
    }
    paths.sort();
    Ok(paths)
}

/// Find a field by exact name; on a miss, suggest near matches so a typo
/// is one correction away.
pub fn field<'a>(d: &'a Descriptor, name: &str) -> Result<&'a Field> {
    if let Some(f) = d.field(name) {
        return Ok(f);
    }
    let near: Vec<&str> = d
        .fields
        .iter()
        .filter(|f| f.name.contains(name) || name.contains(f.name.as_str()))
        .map(|f| f.name.as_str())
        .collect();
    if near.is_empty() {
        bail!("no field named {name:?}");
    }
    bail!("no field named {name:?}; did you mean: {}", near.join(", "));
}

#[cfg(test)]
mod tests {
    use super::*;
    use osc_servo_abi::table::ControlTable;

    /// The built-in names the servo model and its fw, and carries every
    /// field the capture reads by name.
    #[test]
    fn the_builtin_is_the_pinned_control_table() {
        let d = builtin();
        assert_eq!(d.model_number, 0x0101);
        assert_eq!(d.fields.len(), ControlTable::FIELDS.len());
        for name in ["openloop_zero_brake", "tel_count"] {
            assert!(field(&d, name).is_ok(), "{name}");
        }
        let id = d.field("id").unwrap();
        assert_eq!((id.min, id.max), (Some(1), Some(249)));
        let mut reg = Registry::new();
        reg.push(d.clone());
        let fw = osc_servo_core::FIRMWARE_VERSION;
        assert!(select(&reg, 0x0101, fw).unwrap().1.is_none());
        assert!(select(&reg, 0x0202, fw).is_err());
    }

    /// A servo of another minor is refused with the client's update
    /// message, an operator descriptor of its own minor or not.
    #[test]
    fn a_servo_of_another_minor_gets_the_update_message() {
        let fw = osc_servo_abi::version::pack_version(0, 1, 2);
        let mut older = builtin();
        older.firmware_minor = 1;
        for reg in [vec![builtin()], vec![builtin(), older]] {
            let mut r = Registry::new();
            for d in reg {
                r.push(d);
            }
            let e = select(&r, 0x0101, fw).unwrap_err();
            assert_eq!(
                e.downcast_ref::<osc_client::Error>(),
                Some(&osc_client::Error::Layout { fw })
            );
            assert!(
                e.to_string().contains("update the servo's firmware first"),
                "{e}"
            );
        }
    }

    #[test]
    fn a_missed_field_name_suggests_near_ones() {
        let d = builtin();
        let e = field(&d, "zero_brake").unwrap_err().to_string();
        assert!(e.contains("openloop_zero_brake"), "{e}");
    }
}
