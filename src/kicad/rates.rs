//! How often a signal switches and which cables hang on a board: estimates from names, parts and connectors, each with where
//! it comes from.

use super::copper::BoardNets;
use super::kinds::{Kind, words};
use super::power::{is_chip, is_connector, is_ground, letters, other_net, switches, volts_in_name};
use super::*;
use std::collections::{HashMap, HashSet};

/// How often a signal switches.
#[derive(Debug, Clone, PartialEq)]
pub struct Rate {
    /// Frequency of a clock [MHz], or bits of data [Mbit/s].
    pub mega: f64,
    pub clock: bool,
    /// Edge and swing, where the rate comes with its own [ns], [V].
    pub rise: Option<f64>,
    pub volts: Option<f64>,
    /// Read from the board, not guessed from a name.
    pub sure: bool,
    pub why: String,
}

/// Megahertz in a part's value: "14.7456MHZ", "SMD-5032_2P 8 MHz 20PF", "32.768KHz".
fn megahertz(value: &str) -> Option<f64> {
    let up = value.to_uppercase();
    let at = up.find("HZ")?;
    let head = &up[..at];
    let (unit, head) = match head.chars().last()? {
        'M' => (1.0, &head[..head.len() - 1]),
        'K' => (1e-3, &head[..head.len() - 1]),
        'G' => (1e3, &head[..head.len() - 1]),
        _ => (1e-6, head),
    };
    let head = head.trim_end();
    let from = head.rfind(|c: char| !c.is_ascii_digit() && c != '.').map_or(0, |i| i + head[i..].chars().next().map_or(1, char::len_utf8));
    head[from..].parse::<f64>().ok().map(|v| v * unit).filter(|v| *v > 0.0)
}

const CLOCKS: [&str; 9] = ["CLK", "CK", "SCK", "CLOCK", "REFCLK", "MCO", "CLKP", "CLKN", "CKP"];

/// The rate that a net's name and kind suggest; None: it hardly switches, or is meant to radiate.
fn by_name(net: &str, kind: &Kind) -> Option<Rate> {
    let w = words(net.trim_start_matches("Net-("));
    let any = |list: &[&str]| w.iter().any(|x| list.contains(&x.as_str()));
    let clock = any(&CLOCKS) || w.iter().any(|x| x.ends_with("CLK") || x.starts_with("CLK") || x.ends_with("SCK"));
    let (fast, slow) = match kind.what {
        "antenna or radio" | "slow or steady signal" => return None,
        // sound and high voltage
        "ordinary logic" if any(&["HT", "PIEZO", "AUDIO", "MIC", "SPK", "SPEAKER", "HEADPHONE", "LINEIN", "LINEOUT"]) => return None,
        "HDMI" => (148.5, 1485.0),
        "PCI Express" => (100.0, 5000.0),
        "DisplayPort" => (100.0, 2700.0),
        "USB 3" => (100.0, 5000.0),
        "memory clock" => return Some(Rate { mega: 400.0, clock: true, rise: None, volts: None, sure: false, why: "usual for a memory clock".into() }),
        "Ethernet" => (125.0, 125.0),
        "MIPI" => (400.0, 800.0),
        "CAN bus" => (0.5, 0.5),
        "RS-485" => (1.0, 1.0),
        "USB 2" => (480.0, 480.0),
        "fast pair" => (100.0, 1000.0),
        "pair by its names" => (100.0, 100.0),
        "I²C" => (0.4, 0.4),
        "crystal" => (16.0, 16.0),
        "memory" => (400.0, 800.0),
        // picks a chip and holds still while the data runs
        "fast bus" if any(&["CS", "CSN", "NCS", "CE", "NCE", "SS", "NSS"]) => (1.0, 1.0),
        "fast bus" if any(&["RGMII", "GMII"]) => (125.0, 250.0),
        "fast bus" => (50.0, 50.0),
        _ if any(&["MCLK"]) => (12.288, 10.0),
        _ if any(&["BCLK", "LRCK", "LRCLK", "WS"]) => (3.072, 3.072),
        _ if any(&["MOSI", "MISO", "SDI", "SDO", "COPI", "CIPO", "DIN", "DOUT", "SPI"]) => (10.0, 10.0),
        _ if any(&["TX", "RX", "TXD", "RXD", "UART", "RTS", "CTS"]) => (0.115, 0.115),
        _ => (10.0, 1.0),
    };
    let clock = kind.what != "USB 2" && kind.what != "Ethernet" && (clock || kind.what == "crystal");
    let why = match kind.what {
        "ordinary logic" if clock => "a clock by its name".to_string(),
        "ordinary logic" => "taken for a signal that changes now and then".to_string(),
        what => format!("usual for {what}"),
    };
    Some(Rate { mega: if clock { fast } else { slow }, clock, rise: None, volts: None, sure: false, why })
}

/// Chips whose USB port runs at 12 Mbit/s.
const FULL_SPEED: [&str; 39] = [
    "FT220X", "FT221X", "FT230X", "FT231X", "FT232R", "FT234X", "FT240X", "FT245R", "CH340", "CH330", "CH9102", "CP210", "PL2303", "MCP2221", "MCP2200", "RP2040", "RP2350", "ESP32-S2", "ESP32-S3", "ESP32-C3", "ESP32-C6", "NRF52", "NRF53", "ATSAMD", "SAMD21", "SAMD51",
    "STM32F0", "STM32F1", "STM32F3", "STM32F4", "STM32G0", "STM32G4", "STM32L", "STM32WB", "ATMEGA", "CH32V203", "CH32X035", "MAX3421", "PIC18",
];

/// Rates of the nets of a board. `supply`: tells grounds and supplies.
pub fn rates(b: &BoardNets, nets: &[(String, Kind)], supply: impl Fn(&str) -> bool) -> HashMap<String, Rate> {
    // ---- crystals and oscillators say it themselves
    let mut timed: HashMap<&str, Rate> = HashMap::new();
    for f in b.board.footprints.iter().filter(|f| f.fitted && ["Y", "X", "XTAL", "OSC", "Q", "U"].contains(&letters(&f.reference).as_str())) {
        let text = format!("{} {}", f.footprint, f.description).to_uppercase();
        if !["Y", "XTAL", "OSC"].contains(&letters(&f.reference).as_str()) && !["CRYSTAL", "OSC"].iter().any(|k| text.contains(k)) {
            continue;
        }
        let Some(mega) = megahertz(&f.value).or_else(|| megahertz(&f.number)) else { continue };
        let on: Vec<&str> = b.pads.iter().filter(|p| p.reference == f.reference).filter_map(|p| p.net.as_deref()).filter(|n| !n.is_empty() && !is_ground(n)).collect();
        // where the pins say what they are, only the output has the clock, and not what steers it
        let out: Vec<&str> = b.pads.iter().filter(|p| p.reference == f.reference && ["output", "tri_state"].iter().any(|k| p.kind.starts_with(k))).filter_map(|p| p.net.as_deref()).collect();
        // with a supply of its own it is an oscillator, and its edges are those of logic; a bare crystal swings gently
        let own = on.iter().any(|n| supply(n));
        for n in on.into_iter().filter(|n| !supply(n) && (out.is_empty() || out.contains(n))) {
            let (rise, volts, what) = if own { (None, None, "oscillator") } else { (Some(250.0 / mega), Some(1.0), "crystal") };
            timed.insert(n, Rate { mega, clock: true, rise, volts, sure: true, why: format!("{what} {} ({})", f.reference, f.value) });
        }
    }
    // through a series resistor it is the same clock
    let mut behind: Vec<(&str, Rate)> = Vec::new();
    for (n, r) in timed.iter().filter(|r| r.1.rise.is_none()) {
        for part in b.parts_on(n).into_iter().filter(|p| letters(p) == "R") {
            if let Some(far) = other_net(b, part, n).filter(|f| !timed.contains_key(f) && !supply(f)) {
                behind.push((far, r.clone()));
            }
        }
    }
    timed.extend(behind);
    // ---- the switching side of a regulator: a coil hangs on it
    let plain: HashMap<&str, &str> = b.board.footprints.iter().filter(|f| f.fitted && is_chip(&f.reference)).filter(|f| { let v = format!("{} {}", f.value, f.number).to_uppercase(); FULL_SPEED.iter().any(|w| v.contains(w)) }).map(|f| (f.reference.as_str(), f.value.as_str())).collect();
    let coils: HashSet<&str> = b.pads.iter().filter(|p| letters(&p.reference) == "L").filter_map(|p| p.net.as_deref()).collect();
    nets.iter()
        .filter_map(|(n, kind)| {
            if let Some(r) = timed.get(n.as_str()) {
                return Some((n.clone(), r.clone()));
            }
            if switches(n) && coils.contains(n.as_str()) {
                let chips: Vec<&str> = b.parts_on(n);
                let volts = b.pads.iter().filter(|p| chips.contains(&p.reference.as_str()) && letters(&p.reference) != "L").filter_map(|p| volts_in_name(p.net.as_deref()?)).filter(|v| *v <= 60.0).fold(None, |m: Option<f64>, v| Some(m.map_or(v, |m| m.max(v))));
                let why = if volts.is_some() { "switching regulator, at its highest supply" } else { "switching regulator" };
                return Some((n.clone(), Rate { mega: 0.5, clock: true, rise: Some(5.0), volts: Some(volts.unwrap_or(5.0)), sure: false, why: why.into() }));
            }
            // nothing switches the way in of a supply, or a shield behind its capacitor: no chip, nor another plug, is on it or
            // behind a resistor
            let parts = b.parts_on(n);
            let plugs = |parts: &[&str]| parts.iter().filter(|p| is_connector(p) && !["SW", "TP"].contains(&letters(p).as_str())).count();
            let far = parts.iter().filter(|p| letters(p) == "R").filter_map(|p| other_net(b, p, n)).filter(|m| !supply(m)).map(|m| b.parts_on(m));
            // also a module by any name
            let acts = |p: &&str| is_chip(p) || !is_connector(p) && !["R", "RN", "RV", "C", "L", "FB", "FL", "F", "D", "S", "SW", "H", "NT", "JP", "SJ"].contains(&letters(p).as_str());
            let mut driven = parts.iter().any(acts) || plugs(&parts) > 1;
            far.for_each(|q| driven |= q.iter().any(acts) || plugs(&q) > 0);
            if kind.what == "ordinary logic" && !driven {
                return None;
            }
            if kind.what == "USB 2" {
                let behind = parts.iter().filter(|p| letters(p) == "R").filter_map(|p| other_net(b, p, n)).flat_map(|m| b.parts_on(m));
                if let Some((chip, value)) = parts.iter().copied().chain(behind).find_map(|p| plain.get_key_value(p)) {
                    return Some((n.clone(), Rate { mega: 12.0, clock: false, rise: Some(10.0), volts: Some(3.3), sure: false, why: format!("USB of {chip} ({value})") }));
                }
            }
            Some((n.clone(), by_name(n, kind)?))
        })
        .collect()
}

/// A connector and the cable that is taken to hang on it.
#[derive(Debug, Clone)]
pub struct Cable {
    pub part: String,
    pub what: &'static str,
    pub attached: bool,
    /// Length [m].
    pub length: f64,
    /// All of its wires lie in a shield that is joined to the board's ground.
    pub shielded: bool,
    /// Impedance of a ferrite core around it [Ω].
    pub ferrite: f64,
    pub wires: usize,
    /// Its middle, in board coordinates [mm].
    pub at: P2,
    pub lo: P2,
    pub hi: P2,
    /// Given by the user: attached, length, shield, ferrite.
    pub given: [bool; 4],
}

type Usual = (&'static [&'static str], &'static str, bool, f64, bool);
/// By words in the connector's value, footprint and description: what it is, whether a cable is on it, length, shield. The
/// first that fits.
const PLUGS: [Usual; 19] = [
    (&["TAG-CONNECT", "SWD", "JTAG", "CORTEX", "ICSP", "UPDI", "DEBUG"], "debug port", false, 0.2, false),
    (&["M.2", "MINI_PCIE", "MINIPCIE", "DIMM", "SFP", "BUSPC", "BUS_PC", "PCIEXPRESS", "PCIE", "PMOD", "MEZZ", "HERMAPHRODITIC", "BOARD-TO-BOARD", "SD_CARD", "MICROSD", "MICRO_SD", "SDCARD", "SIM_CARD", "PACKAGE_DIP", "PLCC"], "slot or socket", false, 0.2, false),
    (&["BATTERY"], "battery holder", false, 0.1, false),
    (&["USB"], "USB cable", true, 1.5, true),
    (&["HDMI", "DISPLAYPORT"], "video cable", true, 1.5, true),
    (&["RJ45", "RJ-45", "8P8C", "MAGJACK", "ETHERNET"], "network cable", true, 3.0, false),
    (&["DSUB", "D-SUB", "DB9", "DB15", "DB25"], "D-Sub cable", true, 1.5, true),
    (&["SMA", "U.FL", "IPEX", "MMCX", "ANTENNA"], "antenna", false, 0.2, true),
    (&["BNC", "COAX", "RCA"], "coaxial cable", true, 1.5, true),
    (&["BARREL", "DC-10", "DC_JACK", "DCJACK", "JACK_ALIM", "POWER_JACK"], "power cable", true, 1.5, false),
    (&["JACK", "XLR", "AUDIO"], "audio cable", true, 1.5, true),
    (&["TERMINALBLOCK", "TERMINAL_BLOCK", "TERMINAL BLOCK", "PHOENIX", "ALTECH", "SCREW", "WAGO", "MINI-FIT", "MICRO-FIT", "XT30", "XT60", "FASTON"], "wires", true, 1.0, false),
    (&["FFC", "FPC", "FH12"], "flat cable", true, 0.15, false),
    (&["JST", "PICOBLADE", "PICO-LOCK", "MOLEX", "HIROSE", "BOX_HEADER", "BOXHEADER", "IDC"], "wires", true, 0.3, false),
    (&["PINHEADER", "PIN_HEADER", "HEADER", "PINSOCKET", "PIN_SOCKET", "SOCKET"], "pin header", false, 0.2, false),
    (&["MAGNETIC", "POGO"], "contacts", false, 0.2, false),
    (&["HOLE", "MOUNTING", "PAD", "TESTPOINT", "JUMPER"], "no connector", false, 0.2, false),
    (&["CONN_01X01", "CONN_1", "1X01"], "single pin", false, 0.2, false),
    (&["CARD", "EDGE"], "slot or socket", false, 0.2, false),
];

/// Connectors of the board. `kinds`: what each net is.
pub fn cables(b: &BoardNets, kinds: &HashMap<String, &'static str>) -> Vec<Cable> {
    let mut out = Vec::new();
    for f in b.board.footprints.iter().filter(|f| f.fitted && ["J", "P", "CN", "CON", "CONN", "X", "USB", "BT", "BUS", "H"].contains(&letters(&f.reference).as_str())) {
        let all = format!("{} {} {} {}", f.value, f.number, f.footprint, f.description).to_uppercase();
        let first = format!("{} {} {}", f.value, f.number, f.footprint).to_uppercase();
        if ["CRYSTAL", "OSCILLATOR", "OSC-", "MHZ", "KHZ"].iter().any(|k| first.contains(k)) {
            continue;
        }
        let pads: Vec<&super::copper::Pad> = b.pads.iter().filter(|p| p.reference == f.reference && p.net.as_deref().is_some_and(|n| !n.is_empty() && !n.starts_with("unconnected-"))).collect();
        if pads.is_empty() || out.iter().any(|c: &Cable| c.part == f.reference) {
            continue;
        }
        let find = |text: &str| PLUGS.iter().find(|p| p.0.iter().any(|w| text.contains(w)));
        let holds = |what: &str| pads.iter().filter(|p| kinds.get(p.net.as_deref().unwrap_or("")).is_some_and(|k| *k == what)).count() >= 4;
        // the name first, then its signals, and the long description last, which also names what the part is not
        let (what, attached, length, shielded) = match find(&first) {
            Some(p) => (p.1, p.2, p.3, p.4),
            None if holds("HDMI") => ("video cable", true, 1.5, true),
            None if holds("Ethernet") => ("network cable", true, 3.0, false),
            None => find(&all).map_or(
                // so many contacts are for another board
                if pads.len() > 40 { ("slot or socket", false, 0.2, false) } else { ("unknown connector", true, 1.0, false) },
                |p| (p.1, p.2, p.3, p.4),
            ),
        };
        let mut wires: Vec<&str> = pads.iter().map(|p| p.number.as_str()).collect();
        wires.sort_unstable();
        wires.dedup();
        let n = pads.len() as f64;
        let at = [0, 1].map(|k| pads.iter().map(|p| b.to_board(p.centre)[k]).sum::<f64>() / n);
        out.push(Cable { part: f.reference.clone(), what, attached, length, shielded, ferrite: 0.0, wires: wires.len(), at, lo: f.lo, hi: f.hi, given: [false; 4] });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::super::kinds;
    use super::*;

    #[test]
    fn values_tell_the_frequency() {
        for (v, f) in [("14.7456MHZ", Some(14.7456)), ("SMD-5032_2P 8 MHz 20PF 20PPM", Some(8.0)), ("32.768KHz", Some(0.032768)), ("Oscillator_156.25MHz_AK3", Some(156.25)), ("ABM8", None), ("MHz", None), ("Ω25MHz", Some(25.0))] {
            assert_eq!(megahertz(v).map(|x| (x * 1e6).round() / 1e6), f, "{v}");
        }
    }

    #[test]
    fn names_tell_the_rate() {
        for (n, mega, clock) in [("/SPI_SCK", 10.0, true), ("/SPI_MOSI", 10.0, false), ("/GPIO4", 1.0, false), ("/UART_TX", 0.115, false), ("/SCL", 0.4, false), ("/I2S_MCLK", 12.288, true), ("/SDCLK", 10.0, true), ("/RGMII_TXCLK", 125.0, true)] {
            let r = by_name(n, &kinds::single(n)).unwrap();
            assert_eq!((r.mega, r.clock), (mega, clock), "{n}");
        }
        for n in ["/RF_OUT", "/LED1", "/NRST", "/PIEZO_IN", "/MIC_P"] {
            assert_eq!(by_name(n, &kinds::single(n)), None, "{n}");
        }
        for (n, mega, clock) in [("/HDMI.CK_P", 148.5, true), ("/HDMI.D0_P", 1485.0, false), ("/USB_D+", 480.0, false), ("/PCIE.CLK_P", 100.0, true)] {
            let r = by_name(n, &kinds::pair(n)).unwrap();
            assert_eq!((r.mega, r.clock), (mega, clock), "{n}");
        }
    }
}
