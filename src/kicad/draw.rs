//! What the parts of a board draw, estimated from what the board file says about them: resistors and LEDs from the
//! circuit, known chips from their datasheets, the rest by kind or size. An estimate always says where it comes from.

use super::copper::BoardNets;
use super::power::{is_chip, is_connector, is_ground, letters, named};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum How {
    /// From the resistors in the circuit.
    Circuit,
    /// The part's supply current at heavy use, read in its datasheet.
    Datasheet,
    /// A usual value for the kind or size of the part.
    Guess,
    /// Nothing on the board tells it.
    Unknown,
}
/// How the reason of an estimate starts that rests on the number of pins alone.
pub(super) const UNFAMILIAR: &str = "not a part SimCraft knows";

impl How {
    pub fn name(self) -> &'static str {
        match self {
            How::Circuit => "circuit",
            How::Datasheet => "datasheet",
            How::Guess => "guess",
            How::Unknown => "unknown",
        }
    }
}

#[derive(Debug, Clone)]
pub struct Estimate {
    pub amps: f64,
    pub how: How,
    pub why: String,
}

/// Supply current [mA] at heavy use, read in the maker's datasheet. The first name that fits wins.
const READ: [(&str, f64, &str); 19] = [
    ("ESP32-S3", 355.0, "ESP32-S3 sending Wi-Fi, peak"),
    ("ESP32-C3", 345.0, "ESP32-C3 sending Wi-Fi, peak"),
    ("ESP32-WROOM", 240.0, "ESP32 sending Wi-Fi"),
    ("ESP32-WROVER", 240.0, "ESP32 sending Wi-Fi"),
    ("ESP32-D0WD", 240.0, "ESP32 sending Wi-Fi"),
    ("STM32F103", 50.0, "STM32F103 at 72 MHz with all peripherals, most"),
    ("ATMEGA164", 12.0, "at 8 MHz and 5 V, most"),
    ("ATMEGA324", 12.0, "at 8 MHz and 5 V, most"),
    ("ATMEGA1284", 12.0, "at 8 MHz and 5 V, most"),
    ("NRF52840", 16.4, "sending at 8 dBm"),
    ("NRF52811", 8.0, "sending at 4 dBm"),
    ("CH340", 20.0, "CH340 at 5 V, most"),
    ("CP2102N", 13.7, "CP2102N at 3 Mbaud"),
    ("SN65HVD23", 17.0, "SN65HVD23x, most, without the bus load"),
    ("MCP2551", 75.0, "MCP2551 driving the bus, most"),
    ("W25Q", 25.0, "W25Q writing, most"),
    ("W5500", 132.0, "W5500 at 100 Mbit/s"),
    ("SIM800", 2000.0, "SIM800 sending, peak of the burst"),
    ("NEO-M8", 67.0, "NEO-M8, most"),
];

/// Usual values [mA] by the start of the part's name.
const NAMED: [(&str, f64, &str); 57] = [
    ("ESP32", 350.0, "a Wi-Fi chip while sending"),
    ("ESP8266", 350.0, "a Wi-Fi chip while sending"),
    ("ESP-12", 350.0, "a Wi-Fi module while sending"),
    ("CYW43", 350.0, "a Wi-Fi chip while sending"),
    ("STM32H7", 300.0, "a fast microcontroller"),
    ("STM32F7", 200.0, "a fast microcontroller"),
    ("STM32MP", 500.0, "a processor"),
    ("STM32F4", 100.0, "a fast microcontroller"),
    ("STM32", 50.0, "a microcontroller"),
    ("GD32", 50.0, "a microcontroller"),
    ("RP2040", 100.0, "a fast microcontroller"),
    ("RP2350", 100.0, "a fast microcontroller"),
    ("IMXRT", 200.0, "a fast microcontroller"),
    ("MIMXRT", 200.0, "a fast microcontroller"),
    ("NRF5", 20.0, "a Bluetooth chip while sending"),
    ("SAMD", 20.0, "a small microcontroller"),
    ("ATSAMD", 20.0, "a small microcontroller"),
    ("ATMEGA", 20.0, "a small microcontroller"),
    ("ATTINY", 10.0, "a small microcontroller"),
    ("PIC", 20.0, "a small microcontroller"),
    ("MSP430", 5.0, "a small microcontroller"),
    ("CH32V", 20.0, "a small microcontroller"),
    ("XC7", 1000.0, "an FPGA"),
    ("XC6", 500.0, "an FPGA"),
    ("XC4", 200.0, "an old FPGA"),
    ("ICE40", 50.0, "a small FPGA"),
    ("LFE5", 500.0, "an FPGA"),
    ("10M", 200.0, "an FPGA"),
    ("EP4C", 300.0, "an FPGA"),
    ("FT232", 20.0, "a USB serial chip"),
    ("FT2232", 100.0, "a USB serial chip"),
    ("FT4232", 100.0, "a USB serial chip"),
    ("CP210", 25.0, "a USB serial chip"),
    ("USB25", 150.0, "a USB hub"),
    ("USB725", 800.0, "a USB 3 hub"),
    ("XR22417", 150.0, "a USB hub"),
    ("FE1.1", 100.0, "a USB hub"),
    ("ENC28J60", 200.0, "an Ethernet chip"),
    ("LAN87", 100.0, "an Ethernet chip"),
    ("KSZ", 150.0, "an Ethernet chip"),
    ("DP838", 150.0, "an Ethernet chip"),
    ("TJA10", 75.0, "a CAN transceiver driving the bus"),
    ("MCP25", 75.0, "a CAN transceiver driving the bus"),
    ("TCAN", 75.0, "a CAN transceiver driving the bus"),
    ("MAX485", 40.0, "an RS-485 driver with a loaded bus"),
    ("MAX348", 40.0, "an RS-485 driver with a loaded bus"),
    ("MAX232", 10.0, "an RS-232 driver"),
    ("MAX3232", 10.0, "an RS-232 driver"),
    ("SX127", 120.0, "a LoRa radio while sending"),
    ("SX126", 120.0, "a LoRa radio while sending"),
    ("RFM95", 120.0, "a LoRa radio while sending"),
    ("NRF24", 15.0, "a small radio"),
    ("WS2812", 60.0, "a colour LED, all white"),
    ("SK6812", 60.0, "a colour LED, all white"),
    ("24C", 5.0, "a small memory"),
    ("24LC", 5.0, "a small memory"),
    ("SIM4X", 500.0, "a memory module"),
];

/// Usual values [mA] by words in the part's name or description, capitals.
const WORDS: [(&[&str], f64, &str); 11] = [
    (&["ESD", "TVS", "USBLC", "TPD", "PRTR"], 0.0, "a protection part: next to nothing"),
    (&["ETHERNET"], 150.0, "an Ethernet chip"),
    (&["USB HUB", "HUB CONTROLLER"], 150.0, "a USB hub"),
    (&["FPGA"], 500.0, "an FPGA"),
    (&["MICROCONTROLLER", "MCU"], 50.0, "a microcontroller"),
    (&["SDRAM", "DDR"], 200.0, "a memory"),
    (&["FLASH"], 25.0, "a flash memory while writing"),
    (&["EEPROM"], 5.0, "a small memory"),
    (&["OPERATIONAL AMPLIFIER", "OP AMP", "OPAMP", "COMPARATOR", "LM358", "LM324", "TL07", "TL08", "MCP600"], 5.0, "a small amplifier"),
    (&["TEMPERATURE SENSOR", "HUMIDITY", "ACCELEROMETER", "GYROSCOPE", "MPU-", "BME", "BMP", "INA2", "SENSOR", "REAL TIME CLOCK", "RTC"], 5.0, "a sensor or clock"),
    (&["LEVEL SHIFT", "TRANSLATOR", "I/O EXPANDER", "GPIO EXPANDER", "NTS0", "TXU", "TXS", "TXB"], 10.0, "logic"),
];

/// Parts that pass on a current that the board file does not tell.
const PASSES: [(&[&str], &str); 3] = [
    (&["DRV8", "A4988", "A4950", "TMC2", "TMC5", "L298", "L293", "TB6612", "MOTOR DRIVER", "GATE DRIVER", "HALF-BRIDGE", "H-BRIDGE"], "a motor driver: the motor decides"),
    (&["LOAD SWITCH", "POWER SWITCH", "POWER DISTRIBUTION", "AP226", "TPS22", "TPS20", "SY628", "POWER MULTIPLEXER"], "a power switch: what is behind it decides"),
    (&["REGULATOR", "LDO", "STEP-DOWN", "STEP DOWN", "BUCK", "BOOST", "CHARGER", "DC-DC", "DC/DC", "AMS1117", "TPS56", "TPS54", "SIC43", "MP15", "MP23", "NCP718", "LT13"], "a regulator or charger whose output is not among the rails"),
];

/// Drop over a lit LED [V]: red to green; blue and white take about 3.
const LED: f64 = 2.0;

/// `name` starts a word of `text`, both in capitals.
fn begins(text: &str, name: &str) -> bool {
    text.match_indices(name).any(|(i, _)| !text[..i].ends_with(|c: char| c.is_ascii_alphanumeric()))
}

/// Ohms of "330", "4k7", "10k 1%", "0R1", "2.2M".
pub(super) fn ohms(value: &str) -> Option<f64> {
    // the size of the part may come first: "R0402_240R_1%"
    let sized = |t: &&str| t.strip_prefix('R').is_some_and(|n| ["0201", "0402", "0603", "0805", "1206", "1210", "2010", "2512"].contains(&n));
    let t = value.trim_start_matches("R_").split([' ', '/', ',', '_']).find(|t| !sized(t))?.trim_end_matches(['Ω', 'Ω']);
    let t = t.strip_suffix("ohm").or(t.strip_suffix("Ohm")).unwrap_or(t);
    let Some(i) = t.find(|c: char| c.is_alphabetic()) else { return t.parse().ok() };
    let unit = match &t[i..i + t[i..].chars().next()?.len_utf8()] {
        "R" | "r" => 1.0,
        "k" | "K" => 1e3,
        "M" => 1e6,
        "m" => 1e-3,
        _ => return None,
    };
    let (a, b) = (&t[..i], &t[i + 1..]);
    if !b.chars().all(|c| c.is_ascii_digit()) || a.contains('.') && !b.is_empty() || a.is_empty() && b.is_empty() {
        return None;
    }
    format!("{}{}{b}", if a.is_empty() { "0" } else { a }, if b.is_empty() { "" } else { "." }).parse::<f64>().ok().map(|v| v * unit)
}

/// What the board file says about its parts, ready to look up.
pub(super) struct Parts<'a> {
    b: &'a BoardNets,
    /// Name and part number, and these with the description and the footprint; capitals.
    name: BTreeMap<&'a str, (String, String)>,
    value: BTreeMap<&'a str, &'a str>,
    /// Pads of each part and parts on each net.
    pads: BTreeMap<&'a str, Vec<usize>>,
    on: BTreeMap<&'a str, BTreeSet<&'a str>>,
    /// The supply rails with their voltages.
    rails: BTreeMap<String, Option<f64>>,
}

impl<'a> Parts<'a> {
    pub fn new(b: &'a BoardNets, rails: BTreeMap<String, Option<f64>>) -> Self {
        let mut p = Parts { b, name: BTreeMap::new(), value: BTreeMap::new(), pads: BTreeMap::new(), on: BTreeMap::new(), rails };
        for f in b.board.footprints.iter().filter(|f| f.fitted) {
            let name = format!("{} {}", f.value, f.number).to_uppercase();
            let all = format!("{name} {} {}", f.description, f.footprint).to_uppercase();
            p.name.insert(&f.reference, (name, all));
            p.value.insert(&f.reference, &f.value);
        }
        for (i, q) in b.pads.iter().enumerate() {
            p.pads.entry(&q.reference).or_default().push(i);
            if let Some(n) = q.net.as_deref() {
                p.on.entry(n).or_default().insert(&q.reference);
            }
        }
        p
    }

    fn nets(&self, part: &str) -> BTreeSet<&'a str> {
        let b: &'a BoardNets = self.b;
        self.pads.get(part).into_iter().flatten().filter_map(|i| b.pads[*i].net.as_deref()).filter(|n| !n.is_empty()).collect()
    }
    fn is_led(&self, part: &str) -> bool {
        ["D", "LED", "LD"].contains(&letters(part).as_str()) && self.name.get(part).is_some_and(|n| begins(&n.1, "LED") || n.1.contains("_LED"))
    }
    fn resistance(&self, part: &str) -> Option<f64> {
        (letters(part) == "R").then(|| ohms(self.value.get(part)?)).flatten().filter(|r| *r > 0.0)
    }

    /// Resistors and LEDs that take current from a rail: to ground, or as a lit LED.
    pub fn small(&self, net: &str) -> Vec<(String, Estimate)> {
        let Some(volts) = self.rails.get(net).copied().flatten() else { return vec![] };
        let ends = |n: &str| is_ground(n) || !self.rails.contains_key(n);
        let mut out = Vec::new();
        for part in self.on.get(net).into_iter().flatten() {
            let (led, own) = (self.is_led(part), self.resistance(part));
            if !led && own.is_none() {
                continue;
            }
            let (mut amps, mut why) = (0.0, String::new());
            for n in self.nets(part).into_iter().filter(|n| *n != net && !self.rails.contains_key(*n)) {
                if let (true, Some(r)) = (is_ground(n), own) {
                    amps += volts / r;
                    why = format!("{} to ground", self.value[part]);
                    continue;
                }
                // the other half of LED and resistor
                let mates = &self.on[n];
                if is_ground(n) || mates.len() > 3 {
                    continue;
                }
                for mate in mates.iter().filter(|m| *m != part && self.is_led(m) != led) {
                    let Some(r) = own.or_else(|| self.resistance(mate)) else { continue };
                    if volts > LED && self.nets(mate).iter().any(|f| *f != n && *f != net && ends(f)) {
                        amps += (volts - LED) / r;
                        why = format!("LED lit, with {}", self.value[if led { mate } else { part }]);
                    }
                }
            }
            if amps >= 1e-4 {
                out.push((part.to_string(), Estimate { amps, how: How::Circuit, why }));
            }
        }
        out
    }

    /// Part of a chip's current that comes from this rail: by its supply pins.
    fn share(&self, part: &str, net: &str) -> f64 {
        let pads: Vec<_> = self.pads.get(part).into_iter().flatten().map(|i| &self.b.pads[*i]).filter(|p| p.net.as_ref().is_some_and(|n| !is_ground(n) && (self.rails.contains_key(n) || named(n) || p.kind.starts_with("power_in")))).collect();
        let supply = |p: &&super::copper::Pad| p.kind.starts_with("power_in");
        let known = pads.iter().any(supply);
        let count = |f: &dyn Fn(&str) -> bool| pads.iter().filter(|p| (!known || supply(p)) && p.net.as_deref().is_some_and(f)).count() as f64;
        let all = count(&|_| true);
        if all > 0.0 { count(&|n| n == net) / all } else { 0.0 }
    }

    /// What a part draws from a rail.
    pub fn of(&self, part: &str, net: &str) -> Estimate {
        let made = |amps: f64, how, why: &str| Estimate { amps, how, why: why.to_string() };
        if let Some(e) = self.small(net).into_iter().find(|e| e.0 == part) {
            return e.1;
        }
        let none = (String::new(), String::new());
        let (name, all) = self.name.get(part).unwrap_or(&none);
        if is_connector(part) {
            let five = self.rails.get(net).copied().flatten().is_some_and(|v| (4.5..=5.5).contains(&v));
            return if five && all.contains("USB") { made(0.5, How::Guess, "a USB 2 port gives up to 0.5 A") } else { made(0.0, How::Unknown, "what you plug in decides") };
        }
        if !self.value.contains_key(part) {
            return made(0.0, How::Guess, "not fitted");
        }
        if letters(part) == "Y" {
            return made(0.02, How::Guess, "an oscillator");
        }
        if ["L", "FB", "F"].contains(&letters(part).as_str()) {
            // a filter in front of the supply pins of some chips
            let far = self.nets(part).into_iter().filter(|n| *n != net && !is_ground(n) && !self.rails.contains_key(*n));
            let behind: Vec<(&str, Estimate)> = far.flat_map(|n| self.on[n].iter().filter(|c| is_chip(c)).map(move |c| (*c, self.of(c, n)))).filter(|e| e.1.amps > 0.0).collect();
            if !behind.is_empty() {
                let names: Vec<&str> = behind.iter().map(|e| e.0).collect();
                return made(behind.iter().map(|e| e.1.amps).sum(), How::Guess, &format!("supplies {}", names.join(", ")));
            }
        }
        if !is_chip(part) {
            return made(0.0, How::Unknown, "passes current on: what is behind it decides");
        }
        if letters(part) == "Q" {
            return made(0.0, How::Unknown, "a transistor: what it switches decides");
        }
        let share = self.share(part, net);
        if share == 0.0 {
            return made(0.0, How::Guess, "only signals on this rail, no supply pin");
        }
        let split = |ma: f64, how, why: &str| {
            let more = if share < 0.999 { format!("; {:.0} % of it from this rail, by supply pins", share * 100.0) } else { String::new() };
            made(ma * 1e-3 * share, how, &format!("{why}{more}"))
        };
        if let Some((_, ma, why)) = READ.iter().find(|k| begins(name, k.0)) {
            return split(*ma, How::Datasheet, why);
        }
        if name.contains("74LS245") {
            return split(95.0, How::Datasheet, "74LS245, most");
        }
        if let Some((_, why)) = PASSES.iter().find(|k| k.0.iter().any(|w| begins(all, w))) {
            return made(0.0, How::Unknown, why);
        }
        if let Some((_, ma, why)) = NAMED.iter().find(|k| begins(name, k.0)) {
            return split(*ma, How::Guess, why);
        }
        if let Some(rest) = name.split("74").nth(1).filter(|r| r.starts_with(|c: char| c.is_ascii_alphabetic())) {
            return if ["LS", "S", "F", "ALS", "AS"].contains(&rest.chars().take_while(|c| c.is_ascii_alphabetic()).collect::<String>().as_str()) { split(50.0, How::Guess, "bipolar logic") } else { split(10.0, How::Guess, "logic") };
        }
        if let Some((_, ma, why)) = WORDS.iter().find(|k| k.0.iter().any(|w| begins(all, w))) {
            return split(*ma, How::Guess, why);
        }
        let pins = self.pads[part].iter().map(|i| &self.b.pads[*i].number).collect::<BTreeSet<_>>().len();
        let ma = [(8, 5.0), (24, 20.0), (64, 50.0), (150, 150.0)].iter().find(|k| pins <= k.0).map_or(500.0, |k| k.1);
        split(ma, How::Guess, &format!("{UNFAMILIAR}: only from its {pins} pins"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn resistor_values() {
        for (t, r) in [("330", 330.0), ("330R", 330.0), ("4k7", 4700.0), ("4.7k", 4700.0), ("10k 1%", 1e4), ("0R1", 0.1), ("R10", 0.1), ("2.2M", 2.2e6), ("1K/0402", 1e3), ("R_73k2_0402", 73200.0), ("R_0R001_0805", 0.001), ("22Ω", 22.0)] {
            assert!(ohms(t).is_some_and(|v| (v / r - 1.0).abs() < 1e-9), "{t}: {:?}", ohms(t));
        }
        for t in ["", "DNP", "NTC", "R", "k", "4k7k"] {
            assert_eq!(ohms(t), None, "{t}");
        }
    }
}
