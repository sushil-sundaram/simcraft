//! What a signal probably is, from its net's name and the parts on it: the impedance it wants, how fast its edges are and
//! how far it swings. All of it is an estimate that says where it comes from.

use super::copper::BoardNets;
use super::power::{is_chip, is_ground, volts_in_name};
use std::collections::{BTreeMap, HashMap};

#[derive(Debug, Clone)]
pub struct Kind {
    pub what: &'static str,
    /// Impedance [Ω]: between the two tracks of a pair.
    pub target: Option<f64>,
    /// Time of an edge [ns].
    pub rise: f64,
    /// Swing of one track [V]; None: that of the chips' supply.
    pub volts: Option<f64>,
    /// A standard asks for this impedance.
    pub sure: bool,
}

const fn kind(what: &'static str, target: Option<f64>, rise: f64, volts: Option<f64>) -> Kind {
    Kind { what, target, rise, volts, sure: false }
}
const fn standard(what: &'static str, target: f64, rise: f64, volts: f64) -> Kind {
    Kind { what, target: Some(target), rise, volts: Some(volts), sure: true }
}

/// Edge of ordinary logic [ns].
pub const LOGIC: f64 = 1.0;
const SLOW: f64 = 100.0;

/// By words in the names of a pair, the first that fits.
const PAIRS: [(&[&str], Kind); 11] = [
    (&["HDMI", "TMDS"], standard("HDMI", 100.0, 0.1, 0.5)),
    (&["PCIE", "PCI", "PET", "PER", "REFCLK"], kind("PCI Express", Some(85.0), 0.05, Some(0.5))),
    (&["EDP", "DISPLAYPORT", "DPTX"], kind("DisplayPort", Some(100.0), 0.05, Some(0.4))),
    (&["SSTX", "SSRX", "SSTXP", "SSRXP", "SS"], standard("USB 3", 90.0, 0.05, 0.5)),
    (&["DQS", "DDR", "CK"], kind("memory clock", Some(100.0), 0.15, Some(1.2))),
    (&["ETH", "MDI", "TRD", "TRX", "TPTX", "TPRX", "PHY", "BI"], standard("Ethernet", 100.0, 2.0, 1.0)),
    (&["CSI", "DSI", "MIPI", "DPHY", "CAM", "DISP"], kind("MIPI", Some(100.0), 0.15, Some(0.2))),
    (&["CAN", "CANH", "CANL"], kind("CAN bus", Some(120.0), 30.0, Some(2.0))),
    (&["RS485", "RS", "DMX"], kind("RS-485", Some(120.0), 10.0, Some(2.0))),
    (&["USB", "D", "DP", "DM", "DN", "HUB", "HD", "UD"], standard("USB 2", 90.0, 0.5, 0.4)),
    (&["LVDS", "SATA", "SGMII", "GTX", "MGT", "GTH", "GTY", "SERDES", "TX", "RX"], kind("fast pair", Some(100.0), 0.1, Some(0.4))),
];

const SINGLES: [(&[&str], Kind); 6] = [
    (&["ANT", "ANTENNA", "RF", "RFIO", "RFOUT", "RFIN"], kind("antenna or radio", Some(50.0), 0.15, Some(1.0))),
    (&["RST", "NRST", "RESET", "NRESET", "RSTN", "EN", "ENABLE", "LED", "BTN", "BUTTON", "KEY", "BOOT", "BOOT0", "PG", "PGOOD", "ADC", "AIN", "NTC", "TEMP", "VREF", "REF", "FB", "SENSE", "ISENSE", "VSENSE", "COMP", "SS", "DET", "CC1", "CC2", "ALERT", "FAULT", "FLT", "CHG", "STAT", "ID", "WP", "HOLD", "RESETN", "ISET", "ILIM", "SW", "MODE", "SEL"], kind("slow or steady signal", None, SLOW, None)),
    (&["SDA", "SCL", "I2C", "SMB"], kind("I²C", None, 20.0, None)),
    (&["XTAL", "XIN", "XOUT", "XI", "XO", "XTAL1", "XTAL2", "OSC", "OSCIN", "OSCOUT", "XC1", "XC2", "XL1", "XL2"], kind("crystal", None, 10.0, None)),
    (&["DDR", "DDR3", "DDR4", "LPDDR", "LPDDR4", "SDRAM", "DQ", "DQM"], kind("memory", Some(50.0), 0.2, None)),
    (&["RGMII", "GMII", "RMII", "MII", "SDIO", "SDMMC", "SDCARD", "QSPI", "OSPI", "ULPI", "EMMC", "FLEXSPI"], kind("fast bus", Some(50.0), LOGIC, None)),
];

/// Words of a net's name without their numbers: "/USB_C.D1_N" → USB, C, D, N.
pub(super) fn words(net: &str) -> Vec<String> {
    let up = net.to_uppercase();
    let mut out: Vec<String> = Vec::new();
    for w in up.split(|c: char| !c.is_ascii_alphanumeric()).filter(|w| !w.is_empty()) {
        out.push(w.to_string());
        let bare = w.trim_end_matches(|c: char| c.is_ascii_digit());
        if bare != w && !bare.is_empty() {
            out.push(bare.to_string());
        }
    }
    out
}

/// "Net-(U3-PA5)", "unconnected-…": named after a pin, which says little.
fn by_pin(net: &str) -> bool {
    net.starts_with("Net-(") || net.starts_with("unconnected-")
}

pub fn pair(a: &str) -> Kind {
    let w = words(a);
    let last = a.rsplit('/').next().unwrap_or(a).to_uppercase();
    // "DP" is a video link when lanes or its side channel follow, and else one half of a USB pair
    if w.iter().any(|x| x == "DP") && w.iter().any(|x| ["TX", "AUX", "LANE", "ML"].contains(&x.as_str())) {
        return kind("DisplayPort", Some(100.0), 0.05, Some(0.4));
    }
    // of USB's pairs, those with a direction are the fast ones: USBC_TX1_P, USBSS_RX_N, USB3_TXP
    if w.iter().any(|x| x.starts_with("USB")) && w.iter().any(|x| ["TX", "RX", "TXP", "TXN", "RXP", "RXN", "TXDP", "RXDP", "USBSS"].contains(&x.as_str())) {
        return standard("USB 3", 90.0, 0.05, 0.5);
    }
    PAIRS
        .iter()
        .find(|k| k.0.iter().any(|n| w.iter().any(|w| w == n)) || k.1.what == "USB 2" && (last.contains("USB") || last.ends_with("D+") || last.ends_with("D-") || last.ends_with("DP") || last.ends_with("DM")))
        .map_or(kind("pair by its names", Some(100.0), 0.5, Some(0.4)), |k| k.1.clone())
}

pub fn single(net: &str) -> Kind {
    let plain = kind("ordinary logic", None, LOGIC, None);
    // of a name after a pin, only the pin counts
    let name = if by_pin(net) { net.trim_end_matches(')').split_once('-').and_then(|n| n.1.split_once('-')).map_or("", |n| n.1) } else { net };
    let w = words(name);
    SINGLES.iter().find(|k| k.0.iter().any(|n| w.iter().any(|w| w == n))).map_or(plain, |k| k.1.clone())
}

/// Impedances that the project's net classes ask for: a class called "85Ohm-diff" or "50R" says so itself.
pub struct Classes {
    /// Net or pattern, the class's name and its impedance [Ω].
    of: HashMap<String, (String, f64)>,
    like: Vec<(String, String, f64)>,
}
impl Classes {
    /// From the project file beside the board; none if there is no such file.
    pub fn beside(board: &str) -> Classes {
        let text = std::fs::metadata(std::path::Path::new(board).with_extension("kicad_pro")).ok().filter(|m| m.len() < 64 << 20).and_then(|_| std::fs::read_to_string(std::path::Path::new(board).with_extension("kicad_pro")).ok());
        text.and_then(|t| serde_json::from_str(&t).ok()).map_or(Classes { of: HashMap::new(), like: vec![] }, |v| Self::read(&v))
    }
    fn read(project: &serde_json::Value) -> Classes {
        let set = &project["net_settings"];
        let mut out = Classes { of: HashMap::new(), like: vec![] };
        for (net, class) in set["netclass_assignments"].as_object().into_iter().flatten() {
            // one name, or in newer files a list with the first class first
            let names: Vec<&str> = class.as_array().map_or_else(|| class.as_str().into_iter().collect(), |l| l.iter().filter_map(|c| c.as_str()).collect());
            if let Some((c, z)) = names.iter().find_map(|c| Some((*c, ohms(c)?))) {
                out.of.insert(net.clone(), (c.to_string(), z));
            }
        }
        for class in set["classes"].as_array().into_iter().flatten() {
            let Some((c, z)) = class["name"].as_str().and_then(|c| Some((c, ohms(c)?))) else { continue };
            for net in class["nets"].as_array().into_iter().flatten().filter_map(|n| n.as_str()) {
                out.of.insert(net.to_string(), (c.to_string(), z));
            }
        }
        for p in set["netclass_patterns"].as_array().into_iter().flatten() {
            if let (Some(c), Some(like)) = (p["netclass"].as_str(), p["pattern"].as_str())
                && let Some(z) = ohms(c)
            {
                out.like.push((like.to_string(), c.to_string(), z));
            }
        }
        out
    }
    /// Class and impedance of a net; what a class asks of a pair does not count for a single track, and the other way.
    pub fn target(&self, net: &str, pair: bool) -> Option<(String, f64)> {
        let (class, z) = self.of.get(net).cloned().or_else(|| self.like.iter().find(|p| fits(&p.0, net)).map(|p| (p.1.clone(), p.2)))?;
        let up = class.to_uppercase();
        let single = ["SINGLE", "SE"].iter().any(|w| up.split(|c: char| !c.is_ascii_alphabetic()).any(|x| x == *w));
        let of_pair = !single && (up.contains("DIFF") || up.contains("PAIR") || z > 77.0);
        (of_pair == pair).then_some((class, z))
    }
}

/// The impedance in a class's name: "85Ohm-diff", "50 Ω", "USB_90R", "Z100".
fn ohms(class: &str) -> Option<f64> {
    let up: Vec<char> = class.to_uppercase().chars().collect();
    let mut i = 0;
    while i < up.len() {
        let n = up[i..].iter().take_while(|c| c.is_ascii_digit()).count();
        if n == 0 {
            i += 1;
            continue;
        }
        let after: String = up[i + n..].iter().skip_while(|c| [' ', '_', '-'].contains(c)).collect();
        let ends = after.chars().nth(1).is_none_or(|c| !c.is_ascii_alphanumeric());
        let before = i.checked_sub(1).map(|k| up[k]);
        let first = i < 2 || !up[i - 2].is_ascii_alphanumeric();
        // Ω is U+03A9 or U+2126
        if after.starts_with("OHM") || after.starts_with(['Ω', '\u{2126}']) || after.starts_with('R') && ends || before == Some('Z') && first {
            return up[i..i + n].iter().collect::<String>().parse().ok().filter(|z| (20.0..=200.0).contains(z));
        }
        i += n;
    }
    None
}

/// KiCad's patterns: * and ?.
fn fits(pattern: &str, net: &str) -> bool {
    let (p, n): (Vec<char>, Vec<char>) = (pattern.chars().collect(), net.chars().collect());
    let (mut i, mut k, mut star) = (0, 0, None);
    while k < n.len() {
        if i < p.len() && p[i] == '*' {
            star = Some((i, k));
            i += 1;
        } else if i < p.len() && (p[i] == '?' || p[i] == n[k]) {
            (i, k) = (i + 1, k + 1);
        } else if let Some((s, at)) = star {
            star = Some((s, at + 1));
            (i, k) = (s + 1, at + 1);
        } else {
            return false;
        }
    }
    p[i..].iter().all(|c| *c == '*')
}

/// The names that the other half of a pair could have.
pub fn partners(net: &str) -> Vec<String> {
    let body = net.trim_end_matches(')');
    let tail = &net[body.len()..];
    let mut out = Vec::new();
    // the letter stands last, or before a number: D_P, D+, USB_DP1, CANH
    for (at, c) in [body.char_indices().next_back(), body.trim_end_matches(|c: char| c.is_ascii_digit() || c == '_').char_indices().next_back()].into_iter().flatten() {
        let others: &[char] = match c {
            '+' => &['-'],
            'P' => &['N', 'M'],
            'p' => &['n', 'm'],
            'H' => &['L'],
            _ => continue,
        };
        out.extend(others.iter().map(|o| format!("{}{o}{}{tail}", &body[..at], &body[at + c.len_utf8()..])));
    }
    out.dedup();
    out
}

/// The supply voltage of the chips on each net: how far its signals swing, and the chip that says so.
pub fn swings(b: &BoardNets) -> HashMap<String, (f64, String)> {
    let mut supply: BTreeMap<&str, Vec<f64>> = BTreeMap::new();
    for p in b.pads.iter().filter(|p| is_chip(&p.reference)) {
        if let Some(v) = p.net.as_deref().filter(|n| !is_ground(n)).and_then(volts_in_name).filter(|v| (0.8..=5.5).contains(v)) {
            supply.entry(&p.reference).or_default().push(v);
        }
    }
    // the voltage that most of a chip's supply pins have
    let usual: BTreeMap<&str, f64> = supply
        .into_iter()
        .map(|(r, v)| {
            let count = |x: f64| v.iter().filter(|q| **q == x).count();
            (r, v.iter().copied().max_by(|p, q| count(*p).cmp(&count(*q)).then(p.total_cmp(q))).unwrap_or(3.3))
        })
        .collect();
    let mut out: HashMap<String, (f64, String)> = HashMap::new();
    for p in &b.pads {
        if let (Some(n), Some(v)) = (p.net.as_ref(), usual.get(p.reference.as_str())) {
            let e = out.entry(n.clone()).or_insert((*v, p.reference.clone()));
            if *v > e.0 {
                *e = (*v, p.reference.clone());
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_tell_the_kind() {
        for (n, what) in [("/USB_C.D_P", "USB 2"), ("/U7D+", "USB 2"), ("/CM5/HDMI_PI.CK_P", "HDMI"), ("/CM5/PCIE_PI.TX_P", "PCI Express"), ("/CM5/ETH_PI.TRD1_P", "Ethernet"), ("CANH", "CAN bus"), ("/DP/DP3.TX0_C+", "DisplayPort"), ("/USB3.D+", "USB 2"), ("/AUX_P", "pair by its names")] {
            assert_eq!(pair(n).what, what, "{n}");
        }
        for (n, what) in [("/SDA", "I²C"), ("Net-(U1-EN)", "slow or steady signal"), ("Net-(U1-PA5)", "ordinary logic"), ("/RF_OUT", "antenna or radio"), ("/SPI_SCK", "ordinary logic"), ("/eth/RGMII_TXD0", "fast bus"), ("/LED3", "slow or steady signal")] {
            assert_eq!(single(n).what, what, "{n}");
        }
        assert!(partners("/USB_DP").contains(&"/USB_DM".to_string()));
        assert!(partners("D+").contains(&"D-".to_string()));
        assert!(partners("TX_P1").contains(&"TX_N1".to_string()));
        assert!(partners("Net-(J1-D+)").contains(&"Net-(J1-D-)".to_string()));
        assert!(partners("CANH").contains(&"CANL".to_string()));
        assert!(partners("/SDA").is_empty());
    }

    #[test]
    fn classes_name_an_impedance() {
        for (c, z) in [("85Ohm-diff_PCIE", Some(85.0)), ("50 Ω", Some(50.0)), ("USB_90R", Some(90.0)), ("Z100", Some(100.0)), ("Default", None), ("3V3", None), ("USB3_RX", None), ("5R", None), ("Power 12V", None)] {
            assert_eq!(ohms(c), z, "{c}");
        }
        let c = Classes::read(&serde_json::json!({"net_settings": {
            "classes": [{"name": "Default"}, {"name": "50Ohm", "nets": ["/OLD"]}],
            "netclass_assignments": {"/A+": ["90Ohm-diff"], "/B": "50Ohm"},
            "netclass_patterns": [{"netclass": "100R_DIFF", "pattern": "*ETH?_*"}, {"netclass": "Power", "pattern": "*"}]}}));
        assert_eq!(c.target("/A+", true), Some(("90Ohm-diff".into(), 90.0)));
        assert_eq!(c.target("/A+", false), None);
        assert_eq!(c.target("/B", false).map(|t| t.1), Some(50.0));
        assert_eq!(c.target("/OLD", false).map(|t| t.1), Some(50.0));
        assert_eq!(c.target("/x/ETH1_P", true).map(|t| t.1), Some(100.0));
        assert_eq!(c.target("/other", true), None);
    }
}
