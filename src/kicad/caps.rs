//! What a capacitor on the board really is: its value, and the loss, inductance and shrinking under voltage that its
//! kind and size bring, estimated from its footprint.

use super::Footprint;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// Ceramic chip.
    Chip,
    Tantalum,
    Electrolytic,
    /// Ceramic or film with wires.
    Leaded,
}

/// A capacitor as it works: what is left of it under its voltage [µF], series resistance [mΩ] and inductance [nH].
#[derive(Debug, Clone)]
pub struct Real {
    /// What is printed on it; None: not to be read from the board.
    pub nominal: Option<f64>,
    pub uf: f64,
    pub mohm: f64,
    pub nh: f64,
    pub why: String,
}

/// Inductance [nH] and volume [mm³] of ceramic chips by size (inch and metric name). 0603 to 1210 as measured by Kyocera AVX
/// (J. Cain, "Parasitic inductance of multilayer ceramic capacitors"); the smaller ones continue the row.
const SIZES: [(&str, &str, f64, f64); 9] = [
    ("0201", "0603", 0.4, 0.054),
    ("0402", "1005", 0.6, 0.25),
    ("0603", "1608", 0.87, 1.02),
    ("0805", "2012", 1.05, 3.1),
    ("1206", "3216", 1.2, 8.2),
    ("1210", "3225", 1.0, 20.0),
    ("1812", "4532", 1.4, 29.0),
    ("2220", "5750", 1.6, 57.0),
    ("0612", "1632", 0.6, 4.0),
];

/// Microfarads of "100nF", "4u7", "0,1uF 50V", "10uF/16V", "0.1"; None when there is no such number in it.
pub fn microfarads(value: &str) -> Option<f64> {
    let text = value.replace(['µ', 'μ'], "u");
    let mut bare = None;
    for t in text.split([' ', '/', '_', ';', '(']) {
        let t = t.trim_matches(|c: char| !c.is_ascii_alphanumeric()).replace(',', ".");
        if !t.starts_with(|c: char| c.is_ascii_digit()) {
            continue;
        }
        let end = t.find(|c: char| !c.is_ascii_digit() && c != '.').unwrap_or(t.len());
        let (a, b) = t.split_at(end);
        let Some(unit) = b.chars().next() else {
            // old habit: a fraction without a unit is in microfarads
            bare = bare.or(a.parse::<f64>().ok().filter(|v| a.contains('.') && *v > 0.0));
            continue;
        };
        let scale = match unit {
            'p' | 'P' => 1e-6,
            'n' | 'N' => 1e-3,
            'u' | 'U' => 1.0,
            'm' if b.starts_with("mF") => 1e3,
            _ => continue,
        };
        let rest = b[1..].trim_end_matches(['F', 'f']);
        let number = if rest.is_empty() { a.to_string() } else if rest.chars().all(|c| c.is_ascii_digit()) && !a.contains('.') { format!("{a}.{rest}") } else { continue };
        if let Some(v) = number.parse::<f64>().ok().filter(|v| *v > 0.0) {
            return Some(v * scale);
        }
    }
    bare
}

/// `volts` across it, if known; `pitch`: distance of its pads [mm]; `wires`: it goes through holes.
pub fn real(part: Option<&Footprint>, volts: Option<f64>, pitch: f64, wires: bool) -> Real {
    let (value, name, text) = part.map_or(Default::default(), |f| (f.value.clone(), f.footprint.rsplit(':').next().unwrap_or("").to_uppercase(), f.description.clone()));
    let nominal = microfarads(&value).or_else(|| microfarads(&text));
    let c = nominal.unwrap_or(0.1);
    let kind = if ["ELEC", "CP_RADIAL", "CP_AXIAL"].iter().any(|w| name.contains(w)) {
        Kind::Electrolytic
    } else if ["TANT", "EIA-", "POL"].iter().any(|w| name.contains(w)) || name.starts_with("CP_") {
        Kind::Tantalum
    } else if wires {
        Kind::Leaded
    } else {
        Kind::Chip
    };
    let codes: Vec<&str> = name.split(|c: char| !c.is_ascii_digit()).filter(|t| t.len() == 4).collect();
    // an inch name counts before a metric one, as "0603" is both
    let size = SIZES.iter().find(|s| codes.contains(&s.0) && !(codes.len() == 1 && name.contains(&format!("{}METRIC", s.0)))).or_else(|| SIZES.iter().find(|s| codes.contains(&s.1)));
    let by_pads = size.is_none();
    let size = size.unwrap_or(&SIZES[[0.7, 1.2, 1.75, 2.4, 4.0].iter().position(|p| pitch < *p).unwrap_or(6)]);
    let (uf, mohm, nh, mut why) = match kind {
        Kind::Chip => {
            // X5R and X7R lose more the more energy sits in their volume
            let left = 1.0 / (1.0 + c * volts.unwrap_or(0.0) / size.3 / 28.0);
            let shrunk = if left < 0.95 { format!(", {:.0} % of it left at {} V", left * 100.0, volts.unwrap_or(0.0)) } else { String::new() };
            (c * left, 25.0 * (0.1 / c).powf(0.4), size.2, format!("ceramic {}{}{shrunk}", size.0, if by_pads { " by its pads" } else { "" }))
        }
        Kind::Tantalum => (c, 1000.0 * (10.0 / c).sqrt(), 2.0, "tantalum".to_string()),
        Kind::Electrolytic => (c, 500.0 * (100.0 / c).powf(0.7), if wires { pitch.clamp(3.0, 25.0) } else { 4.0 }, "electrolytic".to_string()),
        Kind::Leaded => (c, 25.0 * (0.1 / c).powf(0.4), pitch.clamp(2.0, 25.0), "ceramic or film with wires".to_string()),
    };
    if nominal.is_none() {
        why = format!("value not on the board, taken as 100 nF; {why}");
    }
    Real { nominal, uf, mohm: mohm.clamp(2.0, 5000.0), nh, why }
}

/// "100 nF", "4.7 µF".
pub fn name(uf: f64) -> String {
    let (v, u) = if uf >= 0.9995 { (uf, "µF") } else if uf >= 0.9995e-3 { (uf * 1e3, "nF") } else { (uf * 1e6, "pF") };
    format!("{} {u}", if v >= 99.95 { format!("{v:.0}") } else if v >= 9.995 { format!("{:.1}", v).trim_end_matches(".0").to_string() } else { format!("{v:.2}").trim_end_matches('0').trim_end_matches('.').to_string() })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn capacitor_values() {
        for (t, v) in [("100nF", 0.1), ("0.1uF 100V", 0.1), ("0,1uF", 0.1), ("4u7", 4.7), ("100µF", 100.0), ("22uF/25V", 22.0), ("10p", 1e-5), ("1n5", 1.5e-3), ("CAP CER 2.2UF 10V X5R", 2.2), ("C_100nF_0402", 0.1), ("0.1", 0.1), ("X7R 1uF", 1.0), ("4.7nF", 4.7e-3)] {
            assert!(microfarads(t).is_some_and(|x| (x / v - 1.0).abs() < 1e-9), "{t}: {:?}", microfarads(t));
        }
        for t in ["", "C", "DNP", "0", "100", "10V", "CL05B104KO5NNNC"] {
            assert_eq!(microfarads(t), None, "{t}");
        }
        assert_eq!([0.1, 4.7, 10.0, 100.0, 2.2e-5].map(name).join(" "), "100 nF 4.7 µF 10 µF 100 µF 22 pF");
    }

    #[test]
    fn sizes_and_shrinking() {
        let f = |footprint: &str, value: &str| Footprint { reference: "C1".into(), value: value.into(), number: String::new(), description: String::new(), datasheet: String::new(), fitted: true, footprint: footprint.into(), bottom: false, lo: [0.0; 2], hi: [0.0; 2] };
        let at = |n: &str, v: &str, volts| real(Some(&f(n, v)), Some(volts), 1.0, false);
        assert_eq!(at("Capacitor_SMD:C_0603_1608Metric", "100nF", 3.3).nh, 0.87);
        assert_eq!(at("x:1005_C", "0.1uF", 3.3).nh, 0.6);
        assert_eq!(at("C_0603Metric", "100nF", 3.3).nh, 0.4);
        // 10 µF at 5 V: 1 to 2 µF left in 0402, 2 to 4 in 0603, 4 to 7 in 0805, 7 to 9 in 1206
        for (n, lo, hi) in [("C_0402_1005Metric", 1.0, 2.0), ("C_0603_1608Metric", 2.0, 4.0), ("C_0805_2012Metric", 4.0, 7.0), ("C_1206_3216Metric", 7.0, 9.0)] {
            let c = at(n, "10uF", 5.0);
            assert!(c.uf > lo && c.uf < hi, "{n}: {c:?}");
        }
        assert!(at("SM1206POL", "10uF", 3.3).mohm > 500.0);
    }
}
