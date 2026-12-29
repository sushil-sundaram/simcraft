//! DC current flow in one net of a KiCad board: resistance between two pads, IR drop, current
//! density hot spots, Joule power, and IPC-2221 temperature rise of the tracks that carry it.
//!
//! The copper network and its solution are in `copper`; the whole-board check is in `power`.

use super::copper::{BoardNets, NetCopper};
use super::*;
use serde_json::{Value, json};

const MAX_PIXELS: usize = 6_000_000;
/// Tracks shorter than this [mm] are neck-downs: IPC-2221's long-track rise overstates their heating.
pub const SHORT_MM: f64 = 2.0;

/// IPC-2221 temperature rise [°C] of a conductor carrying `amps` (cross-section in mm², outer layer
/// or inner layer).
pub fn ipc2221_rise(amps: f64, area_mm2: f64, outer: bool) -> f64 {
    let k = if outer { 0.048 } else { 0.024 };
    let a_mil2 = area_mm2 / (0.0254 * 0.0254);
    (amps.abs() / (k * a_mil2.powf(0.725))).powf(1.0 / 0.44)
}

/// IPC-2221 track width [mm] for a temperature rise `dt` at `amps` with copper thickness `t` mm.
pub fn ipc2221_width(amps: f64, t: f64, dt: f64, outer: bool) -> f64 {
    let k = if outer { 0.048 } else { 0.024 };
    let a_mil2 = (amps.abs() / (k * dt.powf(0.44))).powf(1.0 / 0.725);
    a_mil2 * 0.0254 * 0.0254 / t
}

pub(super) fn net_name(s: &Sx, table: &BTreeMap<String, String>) -> Option<String> {
    if let Some(n) = s.str_of("net_name") {
        return Some(n.to_string());
    }
    let n = s.get("net")?;
    if let Some(name) = n.atom(2) {
        return Some(name.to_string());
    }
    let a = n.atom(1)?;
    Some(table.get(a).cloned().unwrap_or_else(|| a.to_string()))
}

/// Solve the DC flow of `current` amps from pad `from` to pad `to` ("U1.3" = reference U1, pad 3).
pub fn dc_drop(path: &str, net: Option<&str>, from: &str, to: &str, current: f64, temperature_c: f64) -> Result<Value> {
    let meta = std::fs::metadata(path).map_err(|e| anyhow!("reading {path}: {e}"))?;
    if meta.len() > MAX_PCB_BYTES {
        bail!("KiCad board '{path}' is too large ({} MB; limit {} MB)", meta.len() / (1024 * 1024), MAX_PCB_BYTES / (1024 * 1024));
    }
    let text = std::fs::read_to_string(path).map_err(|e| anyhow!("reading {path}: {e}"))?;
    dc_drop_text(&text, path, net, from, to, current, temperature_c)
}

pub fn dc_drop_text(text: &str, path: &str, net: Option<&str>, from: &str, to: &str, current: f64, temperature_c: f64) -> Result<Value> {
    dc_drop_heat(text, path, net, from, to, current, temperature_c, None)
}

/// Joule heat of one net's DC current as point sources: (board x, y, z [mm], watts) per copper
/// pixel — x, y in the board frame (as `import_kicad` places it), z = the layer height above the
/// board's bottom face. Also returns the `pcb_dc` summary.
pub fn joule_heat(path: &str, net: Option<&str>, from: &str, to: &str, current: f64, temperature_c: f64) -> Result<(Vec<([f64; 3], f64)>, Value)> {
    let text = std::fs::read_to_string(path).map_err(|e| anyhow!("reading {path}: {e}"))?;
    let mut heat = Vec::new();
    let v = dc_drop_heat(&text, path, net, from, to, current, temperature_c, Some(&mut heat))?;
    Ok((heat, v))
}

#[allow(clippy::too_many_arguments)]
fn dc_drop_heat(text: &str, path: &str, net: Option<&str>, from: &str, to: &str, current: f64, temperature_c: f64, heat: Option<&mut Vec<([f64; 3], f64)>>) -> Result<Value> {
    if !current.is_finite() || !(current > 0.0) || !temperature_c.is_finite() {
        bail!("current must be finite and > 0 A, and temperature must be finite");
    }
    let nets = BoardNets::from_text(text, path)?;
    let (board, pads) = (&nets.board, &nets.pads);
    let find_pad = |spec: &str| -> Result<usize> {
        let (r, n) = spec.rsplit_once('.').ok_or_else(|| anyhow!("pad '{spec}': use REFERENCE.PAD, e.g. U1.3"))?;
        pads.iter().position(|p| p.reference.eq_ignore_ascii_case(r) && p.number == n).ok_or_else(|| anyhow!("pad '{spec}' not found on the board"))
    };
    let (ia, ib) = (find_pad(from)?, find_pad(to)?);
    let net = match net {
        Some(n) => n.to_string(),
        None => pads[ia].net.clone().filter(|n| !n.is_empty()).ok_or_else(|| anyhow!("pad {from} has no net: give 'net'"))?,
    };
    for (i, spec) in [(ia, from), (ib, to)] {
        if let Some(n) = &pads[i].net
            && !n.is_empty() && n != &net {
                bail!("pad {spec} is on net '{n}', not '{net}'");
            }
    }
    let cu = NetCopper::build(&nets, &net, &[ia, ib], temperature_c, MAX_PIXELS)?;
    // the current enters at `from`; `to` is the 0 V reference
    let flow = cu.solve(&nets, &[ib], &[(ia, current)])?;
    let Some(volts) = flow.pad_volts[0] else {
        if cu.pad_nodes(&nets, ia).is_empty() || cu.pad_nodes(&nets, ib).is_empty() {
            bail!("pads {from} and {to} have no copper of net '{net}' on their layers");
        }
        bail!("pads {from} and {to} are not connected by copper of net '{net}' (check unfilled zones or missing tracks)");
    };
    if !(volts > 0.0) {
        bail!("no current flows between {from} and {to}");
    }
    let r_ohm = volts / current;
    if let Some(out) = heat {
        *out = cu.heat(&nets, &flow);
    }
    let (layers, nl, res, wmin) = (&board.layers, board.layers.len(), cu.res, cu.narrowest);
    let to_board = |p: P2| nets.to_board(p);
    let jmax = cu.peak_density(&flow);
    let outer = |l: usize| l == 0 || l + 1 == nl;
    let mut segs: Vec<Value> = Vec::new();
    for (l, a, b, w) in &cu.tracks {
        let l = *l;
        let layer = &layers[l].0;
        let len = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt();
        if len < (*w).max(2.0 * res) {
            continue; // stubs shorter than their width carry no meaningful "track current"
        }
        let amps = cu.through(&flow, l, *a, *b, *w);
        let t = layers[l].1;
        segs.push(json!({
            "layer": layer, "width_mm": w, "length_mm": crate::results::float(len),
            "from_mm": to_board(*a).map(crate::results::float), "to_mm": to_board(*b).map(crate::results::float),
            "current_a": crate::results::float(amps),
            "current_density_a_per_mm2": crate::results::float(amps / (w * t)),
            "ipc2221_temperature_rise_c": crate::results::float(ipc2221_rise(amps, w * t, outer(l))),
            "ipc2221_width_for_10c_mm": crate::results::float(ipc2221_width(amps, t, 10.0, outer(l))),
        }));
    }
    segs.sort_by(|p, q| q["current_a"].as_f64().unwrap_or(0.0).total_cmp(&p["current_a"].as_f64().unwrap_or(0.0)));
    segs.truncate(10);
    // via currents: max over the layer pairs of each barrel
    let mut via_list: Vec<(f64, P2)> = cu.barrel_currents(&flow).into_iter().zip(&cu.barrels).map(|(i, b)| (i, b.at)).collect();
    via_list.sort_by(|p, q| q.0.total_cmp(&p.0));
    // IPC-2221 is for long tracks: a neck-down of a few mm is cooled by the copper around it
    let worst_rise = segs.iter().filter(|s| s["length_mm"].as_f64().unwrap_or(0.0) >= SHORT_MM).filter_map(|s| s["ipc2221_temperature_rise_c"].as_f64()).fold(0.0, f64::max);
    let mut warnings = board.warnings.clone();
    if res > wmin / 2.5 {
        warnings.push(format!("raster {res:.3} mm is coarse for the narrowest copper ({wmin:.3} mm): results for thin tracks are approximate"));
    }
    if worst_rise > 20.0 {
        warnings.push(format!("a track would heat by ~{worst_rise:.0} °C (IPC-2221): widen it or add parallel copper"));
    }
    Ok(json!({
        "net": net,
        "from": from,
        "to": to,
        "current_a": current,
        "copper_temperature_c": temperature_c,
        "resistance_mohm": crate::results::float(r_ohm * 1e3),
        "voltage_drop_mv": crate::results::float(current * r_ohm * 1e3),
        "power_w": crate::results::float(current * current * r_ohm),
        "max_current_density_a_per_mm2": crate::results::float(jmax.0),
        "max_current_density_at_mm": to_board(jmax.2).map(crate::results::float),
        "max_current_density_layer": layers[jmax.1].0,
        "tracks_by_current": segs,
        "vias_and_holes": cu.barrels.len(),
        "max_via_current_a": crate::results::float(via_list.first().map(|v| v.0).unwrap_or(0.0)),
        "max_via_at_mm": via_list.first().map(|v| to_board(v.1).map(crate::results::float)),
        "raster_mm": crate::results::float(res),
        "unknowns": flow.unknowns,
        "solver_iterations": flow.iterations,
        "warnings": warnings,
        "note": "DC sheet-resistance model of the net's copper (tracks, zones, pads, via barrels); track current = sheet current integrated across the track at its middle; IPC-2221 temperature rise per track for the current it carries alone (long tracks; segments shorter than 2 mm are neck-downs cooled by the copper around them).",
    }))
}

/// Nets of a board with their pads ("REF.PAD"), for choosing `pcb_dc` terminals. Nets with fewer
/// than two pads are left out; sorted by name.
pub fn net_pads(path: &str) -> Result<Vec<(String, Vec<String>)>> {
    let meta = std::fs::metadata(path).map_err(|e| anyhow!("reading {path}: {e}"))?;
    if meta.len() > MAX_PCB_BYTES {
        bail!("KiCad board '{path}' is too large ({} MB; limit {} MB)", meta.len() / (1024 * 1024), MAX_PCB_BYTES / (1024 * 1024));
    }
    let text = std::fs::read_to_string(path).map_err(|e| anyhow!("reading {path}: {e}"))?;
    net_pads_text(&text)
}

pub fn net_pads_text(text: &str) -> Result<Vec<(String, Vec<String>)>> {
    let root = parse(text)?;
    let table: BTreeMap<String, String> = root.all("net").filter_map(|n| Some((n.atom(1)?.to_string(), n.atom(2).unwrap_or("").to_string()))).collect();
    let mut nets: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for fp in root.all("footprint").chain(root.all("module")) {
        let reference = fp.all("property").find(|p| p.atom(1) == Some("Reference")).and_then(|p| p.atom(2)).or_else(|| fp.all("fp_text").find(|t| t.atom(1) == Some("reference")).and_then(|t| t.atom(2))).unwrap_or("?").to_string();
        for pad in fp.all("pad") {
            if !pad.layers().iter().any(|l| l.ends_with(".Cu")) {
                continue;
            }
            if let Some(n) = net_name(pad, &table).filter(|n| !n.is_empty()) {
                nets.entry(n).or_default().push(format!("{reference}.{}", pad.atom(1).unwrap_or("")));
            }
        }
    }
    let mut out: Vec<(String, Vec<String>)> = nets.into_iter().filter(|(_, p)| p.len() >= 2).collect();
    for (_, p) in out.iter_mut() {
        p.sort_by_key(|a| natural(a));
        p.dedup();
    }
    Ok(out)
}

/// Sort key that orders "U2.10" after "U2.9".
fn natural(s: &str) -> Vec<(String, u64)> {
    let mut out = Vec::new();
    let mut text = String::new();
    let mut num = String::new();
    for ch in s.chars() {
        if ch.is_ascii_digit() {
            num.push(ch);
        } else {
            if !num.is_empty() {
                out.push((std::mem::take(&mut text), num.parse().unwrap_or(0)));
                num.clear();
            }
            text.push(ch);
        }
    }
    out.push((text, num.parse().unwrap_or(0)));
    out
}
