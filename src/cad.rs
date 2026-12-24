//! CAD parts whose own dimensions a study can vary.
//!
//! A [`CadLink`] ties imported STEP bodies to what built them: a build script with a parameter file, or a
//! FreeCAD document. Each design is built in a throw-away copy of the source folder, so the project is
//! never written to. A rebuild can renumber faces; [`match_faces`] finds each one again.

use crate::fem;
use crate::geometry::Shape;
use crate::model::Model;
use crate::step::{StepData, StepSurfaceKind};
use anyhow::{Context, Result, anyhow, bail};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::time::{Duration, Instant};

/// Study targets of a linked part start with this.
pub const PREFIX: &str = "cad.";
pub const DEFAULT_TIMEOUT_S: f64 = 120.0;
const MAX_COPY_BYTES: u64 = 500 * 1024 * 1024;
const MAX_COPY_FILES: usize = 20_000;
/// Folders never needed to build a part.
const SKIP: [&str; 6] = [".git", "__pycache__", "node_modules", "target", ".venv", ".claude"];
const HELPER: &str = include_str!("cad_freecad.py");

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct CadOutput {
    /// STEP file the model's bodies were read from.
    pub step: String,
    /// Where a build writes it, relative to the source folder.
    pub file: String,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct CadLink {
    /// Build script, or FreeCAD document (.FCStd).
    pub source: String,
    /// JSON or YAML file with the numbers a build script reads.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub params: Option<String>,
    /// Folder copied for each design.
    pub folder: String,
    /// Program and arguments that run the source; empty: FreeCAD.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub command: Vec<String>,
    /// Object of a FreeCAD document.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub object: Option<String>,
    pub outputs: Vec<CadOutput>,
    pub timeout_s: f64,
    /// Every parameter with the value the model has now.
    pub values: BTreeMap<String, f64>,
    /// SHA-256 of the source and the parameter file when they were linked.
    pub fingerprint: String,
}

/// A finished build: the copy of the folder is deleted with it.
pub struct Built {
    tmp: tempfile::TempDir,
    folder: PathBuf,
    pub values: BTreeMap<String, f64>,
}

impl Built {
    pub fn file(&self, o: &CadOutput) -> PathBuf {
        self.folder.join(&o.file)
    }
}

fn is_document(source: &str) -> bool {
    Path::new(source).extension().is_some_and(|e| e.eq_ignore_ascii_case("fcstd"))
}

/// How to start FreeCAD without a window.
pub fn freecad() -> Result<Vec<String>> {
    let words = |s: &[&str]| s.iter().map(|w| w.to_string()).collect::<Vec<_>>();
    if let Ok(c) = std::env::var("FREECADCMD")
        && !c.trim().is_empty()
    {
        return Ok(if Path::new(&c).exists() { vec![c] } else { c.split_whitespace().map(String::from).collect() });
    }
    let dirs: Vec<PathBuf> = std::env::var_os("PATH").map(|p| std::env::split_paths(&p).collect()).unwrap_or_default();
    let find = |n: &str| dirs.iter().map(|d| d.join(n)).find(|p| p.is_file());
    for n in ["freecadcmd", "FreeCADCmd", "freecad.cmd", "FreeCADCmd.exe"] {
        if let Some(p) = find(n) {
            return Ok(vec![p.to_string_lossy().into()]);
        }
    }
    let mac = "/Applications/FreeCAD.app/Contents/Resources/bin/freecadcmd";
    if Path::new(mac).is_file() {
        return Ok(vec![mac.into()]);
    }
    if find("flatpak").is_some() && Command::new("flatpak").args(["info", "org.freecad.FreeCAD"]).stdin(Stdio::null()).output().is_ok_and(|o| o.status.success()) {
        return Ok(words(&["flatpak", "run", "--die-with-parent", "--command=FreeCADCmd", "org.freecad.FreeCAD"]));
    }
    bail!("FreeCAD was not found. Install it, or set FREECADCMD to the program that runs it without a window (FreeCADCmd)")
}

// ---------- parameter files ----------

fn is_yaml(p: &Path) -> bool {
    p.extension().is_some_and(|e| e.eq_ignore_ascii_case("yaml") || e.eq_ignore_ascii_case("yml"))
}

fn read_params(p: &Path) -> Result<Value> {
    let s = std::fs::read_to_string(p).with_context(|| format!("cannot read {}", p.display()))?;
    if is_yaml(p) { serde_yaml_ng::from_str(&s).with_context(|| format!("{} is not valid YAML", p.display())) } else { serde_json::from_str(&s).with_context(|| format!("{} is not valid JSON", p.display())) }
}

/// Every number in a parameter file: ("leg.thickness", JSON pointer, value).
fn numbers(v: &Value) -> Vec<(String, String, f64)> {
    fn walk(v: &Value, name: &str, ptr: &str, out: &mut Vec<(String, String, f64)>) {
        let join = |k: &str| if name.is_empty() { k.to_string() } else { format!("{name}.{k}") };
        match v {
            Value::Number(n) => out.extend(n.as_f64().map(|x| (name.to_string(), ptr.to_string(), x))),
            Value::Object(o) => o.iter().for_each(|(k, v)| walk(v, &join(k), &format!("{ptr}/{}", k.replace('~', "~0").replace('/', "~1")), out)),
            Value::Array(a) => a.iter().enumerate().for_each(|(i, v)| walk(v, &join(&i.to_string()), &format!("{ptr}/{i}"), out)),
            _ => {}
        }
    }
    let mut out = vec![];
    walk(v, "", "", &mut out);
    out
}

fn write_params(p: &Path, values: &BTreeMap<String, f64>) -> Result<()> {
    let mut doc = read_params(p)?;
    let at: BTreeMap<String, (String, f64)> = numbers(&doc).into_iter().map(|(n, ptr, x)| (n, (ptr, x))).collect();
    for (k, &v) in values {
        let (ptr, old) = at.get(k).ok_or_else(|| anyhow!("parameter '{k}' is not in {} any more", p.display()))?;
        if *old == v {
            continue;
        }
        let slot = doc.pointer_mut(ptr).ok_or_else(|| anyhow!("cannot set parameter '{k}'"))?;
        // a whole number stays one: scripts use it to count
        *slot = if !slot.is_f64() && v.fract() == 0.0 && v.abs() < 9e15 { json!(v as i64) } else { json!(v) };
    }
    let text = if is_yaml(p) { serde_yaml_ng::to_string(&doc)? } else { serde_json::to_string_pretty(&doc)? + "\n" };
    std::fs::write(p, text).with_context(|| format!("cannot write {}", p.display()))
}

// ---------- running ----------

fn copy_tree(from: &Path, to: &Path, left: &mut (u64, usize)) -> Result<()> {
    std::fs::create_dir_all(to)?;
    for e in std::fs::read_dir(from).with_context(|| format!("cannot read {}", from.display()))? {
        let e = e?;
        let name = e.file_name();
        let kind = e.file_type()?;
        if kind.is_dir() {
            if !SKIP.iter().any(|s| name == *s) {
                copy_tree(&e.path(), &to.join(&name), left)?;
            }
        } else if let Ok(m) = std::fs::metadata(e.path())
            && m.is_file()
        {
            if m.len() > left.0 || left.1 == 0 {
                bail!("the folder to copy for each design is too large (over {} MB or {MAX_COPY_FILES} files): set 'folder' to the part's own folder", MAX_COPY_BYTES / 1024 / 1024);
            }
            *left = (left.0 - m.len(), left.1 - 1);
            std::fs::copy(e.path(), to.join(&name)).with_context(|| format!("cannot copy {}", e.path().display()))?;
        }
    }
    Ok(())
}

/// Last lines of a program's log that say something.
fn tail(log: &str) -> String {
    let lines: Vec<&str> = log.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('*') && !l.starts_with("FreeCAD") && !l.starts_with("(C)") && !l.starts_with("OCCT") && !l.contains('\u{1b}')).collect();
    let s = lines[lines.len().saturating_sub(6)..].join(" | ");
    if s.is_empty() { "it printed nothing".into() } else { s }
}

/// Run a program to its end and return its log. Killed when cancelled or too slow.
fn run_program(words: &[String], dir: &Path, log: &Path, timeout_s: f64, cancel: &AtomicBool) -> Result<String> {
    let f = std::fs::File::create(log)?;
    let mut c = Command::new(&words[0]);
    c.args(&words[1..]).current_dir(dir).stdin(Stdio::null()).stdout(f.try_clone()?).stderr(f);
    #[cfg(unix)]
    std::os::unix::process::CommandExt::process_group(&mut c, 0);
    let mut child = c.spawn().with_context(|| format!("cannot start '{}'", words[0]))?;
    let t0 = Instant::now();
    let status = loop {
        if let Some(s) = child.try_wait()? {
            break s;
        }
        let slow = t0.elapsed().as_secs_f64() > timeout_s;
        let stop = fem::check_cancel(cancel);
        if slow || stop.is_err() {
            // the program may have started others: they share its process group
            #[cfg(unix)]
            let _ = Command::new("kill").args(["-KILL", "--", &format!("-{}", child.id())]).stdin(Stdio::null()).stdout(Stdio::null()).stderr(Stdio::null()).status();
            let _ = child.kill();
            let _ = child.wait();
            stop?;
            bail!("the build was stopped after {timeout_s} s (timeout_s)");
        }
        std::thread::sleep(Duration::from_millis(15));
    };
    let text = String::from_utf8_lossy(&std::fs::read(log).unwrap_or_default()).to_string();
    // FreeCAD exits with 0 when a script fails
    if let Some(l) = text.lines().find(|l| l.contains("Exception while processing file")) {
        let why = l.rsplit_once(" [").map_or(l, |x| x.1).trim_end_matches(']').trim();
        bail!("the build script failed: {}", if why.is_empty() { "an error without a message, e.g. a failed assert" } else { why });
    }
    if !status.success() {
        bail!("the build ended with {status}: {}", tail(&text));
    }
    Ok(text)
}

fn freecad_words(script: &Path, visible: &Path) -> Result<Vec<String>> {
    let mut w = freecad()?;
    if let Some(i) = w.iter().position(|x| x == "run").filter(|_| w[0].ends_with("flatpak")) {
        // a flatpak has its own /tmp
        w.insert(i + 1, format!("--filesystem={}", visible.display()));
    }
    w.push(script.to_string_lossy().into());
    Ok(w)
}

fn ask_document(tmp: &Path, job: &Value, timeout_s: f64, cancel: &AtomicBool) -> Result<Value> {
    let script = tmp.join("simcraft_cad.py");
    std::fs::write(&script, HELPER)?;
    std::fs::write(tmp.join("job.json"), job.to_string())?;
    let log = run_program(&freecad_words(&script, tmp)?, tmp, &tmp.join("log.txt"), timeout_s, cancel)?;
    let reply: Value = std::fs::read(tmp.join("reply.json")).ok().and_then(|b| serde_json::from_slice(&b).ok()).ok_or_else(|| anyhow!("FreeCAD gave no answer: {}", tail(&log)))?;
    match reply["error"].as_str() {
        Some(e) => bail!("{e}"),
        None => Ok(reply),
    }
}

fn param_map(v: &Value) -> BTreeMap<String, f64> {
    v.as_object().into_iter().flatten().filter_map(|(k, v)| Some((k.clone(), v.as_f64()?))).collect()
}

fn temp_dir() -> Result<(tempfile::TempDir, PathBuf)> {
    let t = tempfile::Builder::new().prefix("simcraft-cad-").tempdir()?;
    let p = std::fs::canonicalize(t.path())?;
    Ok((t, p))
}

fn hash(link: &CadLink) -> Result<String> {
    let mut h = Sha256::new();
    for p in [Some(&link.source), link.params.as_ref()].into_iter().flatten() {
        h.update(std::fs::read(p).with_context(|| format!("cannot read {p}"))?);
        h.update([0]);
    }
    Ok(h.finalize().iter().map(|b| format!("{b:02x}")).collect())
}

impl CadLink {
    /// Building runs a program the model names, not just FreeCAD on a document.
    pub fn runs_script(&self) -> bool {
        !is_document(&self.source) || !self.command.is_empty()
    }

    fn relative(&self, p: &str) -> Result<PathBuf> {
        Path::new(p).strip_prefix(&self.folder).map(Path::to_path_buf).map_err(|_| anyhow!("{p} is not inside the folder {}", self.folder))
    }

    /// The source is still what was linked.
    pub fn check_unchanged(&self) -> Result<()> {
        if hash(self)? != self.fingerprint {
            bail!("{} or its parameters changed since the part was linked: import the new STEP file and use link_cad again", self.source);
        }
        Ok(())
    }

    /// Build the part with these values in a copy of the folder.
    pub fn build(&self, values: &BTreeMap<String, f64>, cancel: &AtomicBool) -> Result<Built> {
        fem::check_cancel(cancel)?;
        let (tmp, root) = temp_dir()?;
        // keep the folder's name: scripts may use it
        let folder = root.join("work").join(Path::new(&self.folder).file_name().unwrap_or("part".as_ref()));
        copy_tree(Path::new(&self.folder), &folder, &mut (MAX_COPY_BYTES, MAX_COPY_FILES))?;
        let stamp = |p: &str| std::fs::metadata(p).and_then(|m| m.modified()).ok();
        let before: Vec<_> = self.outputs.iter().map(|o| stamp(&o.step)).collect();
        for o in &self.outputs {
            let p = folder.join(&o.file);
            if let Some(d) = p.parent() {
                std::fs::create_dir_all(d)?;
            }
            // an old shape must never pass for this design
            let _ = std::fs::remove_file(&p);
        }
        let source = folder.join(self.relative(&self.source)?);
        let mut now = values.clone();
        if is_document(&self.source) && self.command.is_empty() {
            let r = ask_document(&root, &json!({"file": source, "values": values, "object": self.object, "step": folder.join(&self.outputs[0].file), "save": root.join("saved.FCStd")}), self.timeout_s, cancel)?;
            now = param_map(&r["params"]);
        } else {
            let params = self.params.as_ref().map(|p| Ok::<_, anyhow::Error>(folder.join(self.relative(p)?))).transpose()?;
            if let Some(p) = &params {
                write_params(p, values)?;
            }
            let words = if self.command.is_empty() {
                freecad_words(&source, &root)?
            } else {
                let fill = |w: &String| w.replace("{source}", &source.to_string_lossy()).replace("{folder}", &folder.to_string_lossy()).replace("{params}", &params.as_ref().map(|p| p.to_string_lossy().to_string()).unwrap_or_default());
                self.command.iter().map(fill).collect()
            };
            let log = run_program(&words, source.parent().unwrap_or(&folder), &root.join("log.txt"), self.timeout_s, cancel)?;
            for (o, t) in self.outputs.iter().zip(before) {
                if !std::fs::metadata(folder.join(&o.file)).is_ok_and(|m| m.len() > 0) {
                    if stamp(&o.step) != t {
                        bail!("the build script wrote to {} itself. It must find its files from its own place (Path(__file__).resolve().parent), so that a design can be built in a copy", o.step);
                    }
                    bail!("the build did not write {}: {}", o.file, tail(&log));
                }
            }
        }
        Ok(Built { tmp, folder, values: now })
    }

    /// Write a finished design where the user can use it: the STEP files, and the parameter file or
    /// FreeCAD document with its values. Returns (file name, source it stands for).
    pub fn export(&self, built: &Built, dir: &Path) -> Result<Vec<PathBuf>> {
        std::fs::create_dir_all(dir).with_context(|| format!("cannot create {}", dir.display()))?;
        let mut files: Vec<(PathBuf, PathBuf)> = self.outputs.iter().map(|o| (built.file(o), dir.join(Path::new(&o.file).file_name().unwrap_or_default()))).collect();
        let named = |p: &str| dir.join(Path::new(p).file_name().unwrap_or_default());
        if is_document(&self.source) && self.command.is_empty() {
            files.push((built.tmp.path().join("saved.FCStd"), named(&self.source)));
        } else if let Some(p) = &self.params {
            files.push((built.folder.join(self.relative(p)?), named(p)));
        }
        let originals: BTreeSet<PathBuf> = self.outputs.iter().map(|o| &o.step).chain([&self.source]).chain(&self.params).filter_map(|p| std::fs::canonicalize(p).ok()).collect();
        let mut names = BTreeSet::new();
        for (_, to) in &files {
            if std::fs::canonicalize(to).is_ok_and(|p| originals.contains(&p)) {
                bail!("the design would overwrite {}: choose another folder", to.display());
            }
            if !names.insert(to.clone()) {
                bail!("two files of this part are called {}: they cannot go into one folder", to.display());
            }
        }
        for (from, to) in &files {
            std::fs::copy(from, to).with_context(|| format!("cannot write {}", to.display()))?;
        }
        Ok(files.into_iter().map(|f| f.1).collect())
    }
}

// ---------- linking ----------

pub struct LinkRequest {
    pub source: PathBuf,
    pub params: Option<PathBuf>,
    pub folder: Option<PathBuf>,
    pub command: Vec<String>,
    pub object: Option<String>,
    pub timeout_s: f64,
    /// STEP file to write for a FreeCAD document when the model has no STEP part yet.
    pub step: Option<PathBuf>,
}

fn full(p: &Path) -> Result<PathBuf> {
    std::fs::canonicalize(p).with_context(|| format!("cannot find {}", p.display()))
}

/// Tie the STEP bodies of a model to what built them, and check that it still builds them.
/// The second value is a STEP file that was written and has no body yet.
pub fn link(model: &Model, req: LinkRequest, cancel: &AtomicBool) -> Result<(CadLink, Option<PathBuf>)> {
    if !(req.timeout_s > 0.0) || !req.timeout_s.is_finite() {
        bail!("timeout_s must be positive");
    }
    if let Some(b) = model.bodies.iter().find(|b| b.name.eq_ignore_ascii_case("cad")) {
        bail!("rename body '{}': 'cad.' stands for the linked part's own parameters", b.name);
    }
    let source = full(&req.source)?;
    let document = is_document(&source.to_string_lossy()) && req.command.is_empty();
    if document && req.params.is_some() {
        bail!("a FreeCAD document holds its own parameters: leave 'params' out");
    }
    if !document && req.object.is_some() {
        bail!("'object' is for FreeCAD documents: a script decides itself what it exports");
    }
    let params = req.params.as_deref().map(full).transpose()?;
    if !document && params.is_none() {
        bail!("give 'params', the JSON or YAML file with the numbers the script reads");
    }
    let steps: BTreeSet<String> = model.bodies.iter().filter_map(|b| if let Shape::Step { path, .. } = &b.shape { Some(path.clone()) } else { None }).collect();
    // the smallest folder that holds the script, its parameters and the STEP file
    let folder = match &req.folder {
        Some(f) => full(f)?,
        None => {
            let mut f = source.parent().unwrap_or(Path::new("/")).to_path_buf();
            if !document {
                let mut others: Vec<PathBuf> = params.iter().cloned().collect();
                if let [one] = &steps.iter().collect::<Vec<_>>()[..] {
                    others.push(full(Path::new(one))?);
                }
                while !others.iter().all(|p| p.starts_with(&f)) && f.pop() {}
            }
            f
        }
    };
    if folder.parent().is_none() || std::env::var_os("HOME").is_some_and(|h| full(Path::new(&h)).is_ok_and(|h| h == folder)) {
        bail!("set 'folder' to the folder that holds the script, its parameters and the STEP file; it is copied for each design");
    }
    for p in [Some(&source), params.as_ref()].into_iter().flatten() {
        if !p.starts_with(&folder) {
            bail!("{} is not inside the folder {}", p.display(), folder.display());
        }
    }
    let mut new_step = None;
    let outputs: Vec<CadOutput> = if document {
        let step = match steps.len() {
            0 => {
                let p = req.step.clone().unwrap_or_else(|| source.with_extension("step"));
                if p.exists() && req.step.is_none() {
                    bail!("import {} first, or name another file in 'step'", p.display());
                }
                new_step = Some(p.clone());
                p.to_string_lossy().to_string()
            }
            1 => steps.iter().next().cloned().unwrap_or_default(),
            _ => bail!("the model has parts from {} STEP files; a FreeCAD document builds one", steps.len()),
        };
        vec![CadOutput { file: Path::new(&step).file_name().unwrap_or_default().to_string_lossy().into(), step }]
    } else {
        steps.iter().filter_map(|s| full(Path::new(s)).ok()?.strip_prefix(&folder).ok().map(|r| CadOutput { step: s.clone(), file: r.to_string_lossy().into() })).collect()
    };
    if outputs.is_empty() {
        bail!("import the STEP file the script writes first (import_step); no body of the model comes from inside {}", folder.display());
    }
    let mut l = CadLink {
        source: source.to_string_lossy().into(),
        params: params.as_ref().map(|p| p.to_string_lossy().into()),
        folder: folder.to_string_lossy().into(),
        command: req.command,
        object: req.object,
        outputs,
        timeout_s: req.timeout_s,
        values: BTreeMap::new(),
        fingerprint: String::new(),
    };
    l.fingerprint = hash(&l)?;
    if let Some(p) = &params {
        l.values = numbers(&read_params(p)?).into_iter().map(|(n, _, x)| (n, x)).collect();
        if l.values.is_empty() {
            bail!("{} holds no numbers", p.display());
        }
    }
    let built = l.build(&l.values, cancel).with_context(|| format!("{} does not build as it is", l.source))?;
    if document {
        l.values = built.values.clone();
        if l.values.is_empty() {
            bail!("no parameters found in {}: give spreadsheet cells an alias, name sketch constraints, or use a VarSet", l.source);
        }
    }
    if let Some(p) = &new_step {
        std::fs::copy(built.file(&l.outputs[0]), p).with_context(|| format!("cannot write {}", p.display()))?;
    } else {
        for b in &model.bodies {
            let Some((new, old)) = rebuilt(b, &l, &built, cancel)? else { continue };
            if old.sheet {
                bail!("body '{}' is a sheet (open surface); only solid parts can be linked", b.name);
            }
            let names = match_faces(&old, &new);
            let same = (new.volume_mm3 - old.volume_mm3).abs() <= 1e-3 * old.volume_mm3.abs().max(1e-9)
                && new.faces.len() == old.faces.len()
                && names.iter().all(|m| m.is_ok())
                && (0..3).all(|k| (new.bounds().0[k] - old.bounds().0[k]).abs().max((new.bounds().1[k] - old.bounds().1[k]).abs()) < 1e-2);
            if !same {
                bail!(
                    "the STEP file of body '{}' is not what {} builds now ({:.1} mm³ and {} faces, not {:.1} mm³ and {}): build it again and import the new file",
                    b.name, l.source, new.volume_mm3, new.faces.len(), old.volume_mm3, old.faces.len()
                );
            }
        }
    }
    Ok((l, new_step))
}

/// The new and the present shape of a body the link builds.
fn rebuilt(b: &crate::geometry::Body, link: &CadLink, built: &Built, cancel: &AtomicBool) -> Result<Option<(StepData, Arc<StepData>)>> {
    let Shape::Step { path, part_index, scale, offset, data, .. } = &b.shape else { return Ok(None) };
    let Some(o) = link.outputs.iter().find(|o| o.step == *path) else { return Ok(None) };
    let old = data.clone().ok_or_else(|| anyhow!("body '{}' has no shape", b.name))?;
    let mut parts = crate::step::load_step_bodies(&built.file(o).to_string_lossy(), *scale, *offset, Some(cancel)).map_err(|e| if e.is::<fem::Cancelled>() { e } else { e.context(format!("the rebuilt {}", o.file)) })?;
    let n = parts.len();
    // by place in the file; by name when parts were added or removed
    let i = Some(*part_index).filter(|&i| parts.get(i).is_some_and(|p| p.part_name == old.part_name)).or_else(|| parts.iter().position(|p| p.part_name == old.part_name)).or((n == 1).then_some(0));
    let i = i.ok_or_else(|| anyhow!("the rebuilt {} has no part '{}'", o.file, old.part_name))?;
    let new = parts.swap_remove(i);
    if new.sheet != old.sheet || !(new.volume_mm3 > 0.0) {
        bail!("the rebuilt '{}' is not a closed solid", b.name);
    }
    Ok(Some((new, old)))
}

/// Every text in the model that names something of `body`.
fn used_faces(v: &Value, prefix: &str, out: &mut BTreeSet<String>) {
    match v {
        Value::String(s) => {
            if let Some(f) = s.strip_prefix(prefix) {
                out.insert(f.to_string());
            }
        }
        Value::Array(a) => a.iter().for_each(|v| used_faces(v, prefix, out)),
        Value::Object(o) => o.values().for_each(|v| used_faces(v, prefix, out)),
        _ => {}
    }
}

fn rename_faces(v: &mut Value, prefix: &str, names: &BTreeMap<String, String>) {
    match v {
        Value::String(s) => {
            if let Some(n) = s.strip_prefix(prefix).and_then(|f| names.get(f)) {
                *s = format!("{prefix}{n}");
            }
        }
        Value::Array(a) => a.iter_mut().for_each(|v| rename_faces(v, prefix, names)),
        Value::Object(o) => o.values_mut().for_each(|v| rename_faces(v, prefix, names)),
        _ => {}
    }
}

/// Put a finished build into a model whose link already has the new values.
/// With `keep` (a design written to a folder) the bodies refer to the new files and loads take the
/// file's own face names; otherwise the new faces take the names the loads know.
pub fn install(model: &mut Model, built: &Built, keep: Option<&Path>, cancel: &AtomicBool) -> Result<()> {
    let link = model.cad.clone().ok_or_else(|| anyhow!("no CAD part is linked"))?;
    let mut raw = json!({"loads": model.loads, "contacts": model.contacts, "mesh": model.mesh});
    let mut renamed: Vec<(String, BTreeMap<String, String>)> = vec![];
    for i in 0..model.bodies.len() {
        let Some((mut new, old)) = rebuilt(&model.bodies[i], &link, built, cancel)? else { continue };
        let prefix = format!("{}.", model.bodies[i].name);
        let mut used = BTreeSet::new();
        used_faces(&raw, &prefix, &mut used);
        let found = match_faces(&old, &new);
        let mut to_new = BTreeMap::new();
        let mut taken: BTreeMap<usize, &str> = BTreeMap::new();
        for (f, m) in old.faces.iter().zip(&found) {
            let needed = used.contains(&f.name);
            match m {
                Ok(j) if !taken.contains_key(j) => {
                    taken.insert(*j, &f.name);
                    to_new.insert(f.name.clone(), new.faces[*j].name.clone());
                }
                Ok(j) if needed || used.contains(taken[j]) => bail!("faces {prefix}{} and {prefix}{} became one face in the rebuilt part", taken[j], f.name),
                Err(e) if needed => bail!("{prefix}{} carries a load, support or mesh setting, but {e}", f.name),
                _ => {}
            }
        }
        if keep.is_some() {
            renamed.push((prefix, to_new));
        } else {
            let taken: BTreeMap<usize, String> = taken.into_iter().map(|(j, n)| (j, n.to_string())).collect();
            for (j, f) in new.faces.iter_mut().enumerate() {
                f.name = taken.get(&j).cloned().unwrap_or_else(|| format!("new{}", f.name));
            }
        }
        let index = new.part_index;
        let Shape::Step { path, part_index, data, .. } = &mut model.bodies[i].shape else { continue };
        if let (Some(dir), Some(o)) = (keep, link.outputs.iter().find(|o| o.step == *path)) {
            *path = dir.join(Path::new(&o.file).file_name().unwrap_or_default()).to_string_lossy().into();
            *part_index = index;
        }
        *data = Some(Arc::new(new));
    }
    if let Some(dir) = keep {
        for (prefix, names) in &renamed {
            rename_faces(&mut raw, prefix, names);
        }
        model.loads = serde_json::from_value(raw["loads"].take())?;
        model.contacts = serde_json::from_value(raw["contacts"].take())?;
        model.mesh = serde_json::from_value(raw["mesh"].take())?;
        if let Some(l) = &mut model.cad {
            for o in &mut l.outputs {
                o.step = dir.join(Path::new(&o.file).file_name().unwrap_or_default()).to_string_lossy().into();
            }
        }
    }
    Ok(())
}

// ---------- finding faces again ----------

struct Sign {
    kind: StepSurfaceKind,
    /// Mean outward direction; None where it cancels out (a whole hole).
    dir: Option<[f64; 3]>,
    /// Centre, as a fraction of the part's box.
    at: [f64; 3],
    /// Share of the part's surface.
    area: f64,
}

fn signs(d: &StepData) -> Vec<Sign> {
    let (lo, hi) = d.bounds();
    let mut sums = vec![([0.0f64; 3], [0.0f64; 3], 0.0f64); d.faces.len()];
    for (t, &s) in d.mesh.tris.iter().zip(&d.mesh.segment) {
        let Some(e) = sums.get_mut(s as usize) else { continue };
        let (u, v) = (crate::geometry::sub(t[1], t[0]), crate::geometry::sub(t[2], t[0]));
        let n = crate::geometry::cross(u, v);
        let a = 0.5 * crate::geometry::norm(n);
        for k in 0..3 {
            e.0[k] += 0.5 * n[k];
            e.1[k] += a * (t[0][k] + t[1][k] + t[2][k]) / 3.0;
        }
        e.2 += a;
    }
    let total: f64 = sums.iter().map(|s| s.2).sum::<f64>().max(1e-30);
    d.faces
        .iter()
        .zip(sums)
        .map(|(f, (n, c, a))| {
            let len = crate::geometry::norm(n);
            let a = a.max(1e-30);
            Sign { kind: f.kind, dir: (len > 0.3 * a).then(|| n.map(|x| x / len)), at: std::array::from_fn(|k| (c[k] / a - lo[k]) / (hi[k] - lo[k]).max(1e-9)), area: a / total }
        })
        .collect()
}

/// For each old face its number in the rebuilt part, or why it is not certain.
///
/// Builders number faces in the order they make them, so the same number is right whenever it fits
/// about as well as the best candidate. Otherwise the best one must stand out from the next.
pub fn match_faces(old: &StepData, new: &StepData) -> Vec<Result<usize, String>> {
    let (a, b) = (signs(old), signs(new));
    let cost = |x: &Sign, y: &Sign| -> f64 {
        if x.kind != y.kind {
            return f64::INFINITY;
        }
        let turn = match (x.dir, y.dir) {
            (Some(p), Some(q)) => {
                let c = crate::geometry::dot(p, q);
                if c < 0.7 {
                    return f64::INFINITY;
                }
                1.0 - c
            }
            (None, None) => 0.0,
            _ => 0.2,
        };
        crate::geometry::norm(crate::geometry::sub(x.at, y.at)) + turn + (0.1 * (x.area / y.area).ln().abs()).min(0.3)
    };
    a.iter()
        .enumerate()
        .map(|(i, x)| {
            let c: Vec<f64> = b.iter().map(|y| cost(x, y)).collect();
            let (mut best, mut next) = (usize::MAX, f64::INFINITY);
            for (j, &v) in c.iter().enumerate() {
                if v < c.get(best).copied().unwrap_or(f64::INFINITY) {
                    next = c.get(best).copied().unwrap_or(f64::INFINITY);
                    best = j;
                } else {
                    next = next.min(v);
                }
            }
            if best == usize::MAX || c[best] > 0.6 {
                return Err("the rebuilt part has no face like it".into());
            }
            if a.len() == b.len() && c[i] <= c[best] + 0.15 {
                return Ok(i);
            }
            if next < 2.0 * c[best] + 0.02 {
                return Err(format!("in the rebuilt part it could be {} or another face like it", new.faces[best].name));
            }
            Ok(best)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parameter_files_keep_their_form() {
        let d = tempfile::tempdir().unwrap();
        for (name, text) in [("p.json", r#"{"t": 4.0, "ribs": 3, "leg": {"a": [1, 2.5]}, "name": "x", "on": true}"#), ("p.yaml", "t: 4.0\nribs: 3\nleg: {a: [1, 2.5]}\nname: x\non: true\n")] {
            let p = d.path().join(name);
            std::fs::write(&p, text).unwrap();
            let mut v: BTreeMap<String, f64> = numbers(&read_params(&p).unwrap()).into_iter().map(|n| (n.0, n.2)).collect();
            assert_eq!(v.keys().cloned().collect::<Vec<_>>(), ["leg.a.0", "leg.a.1", "ribs", "t"]);
            v.insert("ribs".into(), 5.0);
            v.insert("t".into(), 5.0);
            v.insert("leg.a.1".into(), 3.25);
            write_params(&p, &v).unwrap();
            let now = read_params(&p).unwrap();
            assert!(now["ribs"].is_i64() || now["ribs"].is_u64(), "{now}");
            assert!(now["t"].is_f64() && now["name"] == "x" && now["on"] == true && now["leg"]["a"][1] == 3.25, "{now}");
            v.insert("gone".into(), 1.0);
            assert!(write_params(&p, &v).unwrap_err().to_string().contains("gone"));
        }
    }
}
