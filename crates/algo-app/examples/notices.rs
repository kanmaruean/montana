//! Write the licence notices that go with a download of the app into a folder: one text for the
//! libraries, fonts and scripts inside the program, and the Rust project's own page for the
//! standard library. The bundle scripts run it.
//!
//! `cargo run -p algo-app --example notices -- FOLDER [TARGET]`
//!
//! The list is what cargo builds into the app for the target, so it changes with `Cargo.lock` and
//! nothing has to be kept by hand. Whatever it can't be sure about is an error, not a gap: a
//! library without a licence text, or a licence that isn't in `LICENCES`.

use std::collections::{BTreeMap, BTreeSet};
use std::error::Error;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use serde_json::Value;

type Result<T> = std::result::Result<T, Box<dyn Error>>;

const NOTICES: &str = "THIRD-PARTY-NOTICES.txt";
const RUST_NOTICES: &str = "RUST-LIBRARY-NOTICES.html";

/// The licences that are fine to ship with a copy of their text (MPL-2.0 also asks to say where the
/// source is), and words, in lower case, that only the full text has. Where a library leaves the
/// choice, the first one here is taken.
const LICENCES: [(&str, &str); 9] = [
    (
        "MIT",
        "the above copyright notice and this permission notice",
    ),
    (
        "BSD-2-Clause",
        "redistributions in binary form must reproduce",
    ),
    (
        "BSD-3-Clause",
        "redistributions in binary form must reproduce",
    ),
    ("Zlib", "altered source versions must be plainly marked"),
    (
        "Unlicense",
        "free and unencumbered software released into the public domain",
    ),
    ("CC0-1.0", "affirmer"),
    ("Unicode-3.0", "unicode license v3"),
    (
        "Apache-2.0",
        "terms and conditions for use, reproduction, and distribution",
    ),
    (
        "MPL-2.0",
        "covered software is provided under this license on an",
    ),
];

const APACHE: &str = include_str!("../notices/Apache-2.0.txt");

/// Texts for libraries whose packages have none. `notices/README.md` says where they are from.
const SUPPLIED: [(&[&str], &[&str]); 6] = [
    (&["Inflector"], &[include_str!("../notices/Inflector.txt")]),
    (
        &["convert_case"],
        &[include_str!("../notices/convert_case.txt")],
    ),
    (
        &["dlopen2", "dlopen2_derive"],
        &[include_str!("../notices/dlopen2.txt")],
    ),
    (&["lz4_flex"], &[include_str!("../notices/lz4_flex.txt")]),
    (
        &["block2", "objc2", "objc2-encode", "objc2-foundation"],
        &[
            include_str!("../notices/objc2.txt"),
            include_str!("../notices/objc2-before-2022.txt"),
        ],
    ),
    (
        &["webview2-com", "webview2-com-macros", "webview2-com-sys"],
        &[include_str!("../notices/webview2-com.txt")],
    ),
];

/// What is in the program without being a library of its own: the library that brings it, or none
/// for files of this repository, then its name, licence, address and text.
const INSIDE: [(Option<&str>, &str, &str, &str, &str); 7] = [
    (
        None,
        "Liberation Sans",
        "OFL-1.1",
        "https://github.com/liberationfonts/liberation-fonts",
        include_str!("../../algo-core/fonts/LiberationSans-LICENSE.txt"),
    ),
    (
        None,
        "Noto Sans Thai Looped",
        "OFL-1.1",
        "https://github.com/notofonts/thai",
        include_str!("../../algo-core/fonts/NotoSansThaiLooped-LICENSE.txt"),
    ),
    (
        None,
        "xterm.js",
        "MIT",
        "https://github.com/xtermjs/xterm.js",
        include_str!("../../algo-cli/src/preview/ui/vendor/LICENSE-xterm"),
    ),
    (
        None,
        "xterm.js fit addon",
        "MIT",
        "https://github.com/xtermjs/xterm.js",
        include_str!("../../algo-cli/src/preview/ui/vendor/LICENSE-addon-fit"),
    ),
    (
        None,
        "Visual Studio Code (parts of it, in xterm.js)",
        "MIT",
        "https://github.com/microsoft/vscode",
        include_str!("../notices/vscode.txt"),
    ),
    (
        Some("webview2-com-sys"),
        "Microsoft Edge WebView2 loader",
        "BSD-3-Clause",
        "https://www.nuget.org/packages/Microsoft.Web.WebView2",
        include_str!("../notices/webview2-loader.txt"),
    ),
    (
        Some("lzma-sys"),
        "liblzma",
        "public domain",
        "https://tukaani.org/xz/",
        "This software includes code from XZ Utils <https://tukaani.org/xz/>.\n",
    ),
];

/// Folders that aren't built into a program, and `lzma-sys`'s copy of XZ Utils: the licences in
/// there are for its tools and scripts, and what is built, liblzma, is in `INSIDE`.
const NOT_BUILT: [&str; 6] = ["benches", "docs", "examples", "scripts", "tests", "xz-5.2"];

fn main() -> Result<()> {
    let mut args = std::env::args_os().skip(1);
    let folder = PathBuf::from(args.next().ok_or("usage: notices FOLDER [TARGET]")?);
    let target = match args.next() {
        Some(target) => target.into_string().map_err(|_| "TARGET is not text")?,
        None => host()?,
    };
    let page = PathBuf::from(run("rustc", &["--print", "sysroot"])?.trim())
        .join("share/doc/rust/COPYRIGHT-library.html");
    fs::create_dir_all(&folder)?;
    fs::write(folder.join(NOTICES), notices(&target)?)?;
    fs::copy(&page, folder.join(RUST_NOTICES)).map_err(|e| {
        format!(
            "{}: {e}. It has the notices of Rust's standard library, and Rust from rustup.rs has it",
            page.display()
        )
    })?;
    Ok(())
}

fn host() -> Result<String> {
    let about = run("rustc", &["-vV"])?;
    let host = about.lines().find_map(|line| line.strip_prefix("host: "));
    Ok(host.ok_or("rustc -vV names no host")?.to_owned())
}

fn run(program: &str, args: &[&str]) -> Result<String> {
    let out = Command::new(program).args(args).output()?;
    if !out.status.success() {
        let said = String::from_utf8_lossy(&out.stderr);
        return Err(format!("{program} {}: {said}", args.join(" ")).into());
    }
    Ok(String::from_utf8(out.stdout)?)
}

/// One library, font or script in the program, with its texts.
struct Part {
    name: String,
    licence: String,
    link: String,
    /// Where its source code is, for licences that ask to say so.
    source: Option<String>,
    texts: Vec<String>,
}

/// All notices for the app built for `target`.
fn notices(target: &str) -> Result<String> {
    let packages = packages(target)?;
    let mut parts = Vec::new();
    for (brought_by, name, licence, link, text) in INSIDE {
        if brought_by.is_none_or(|library| packages.iter().any(|p| p["name"] == library)) {
            parts.push(Part {
                name: name.to_owned(),
                licence: licence.to_owned(),
                link: link.to_owned(),
                source: None,
                texts: vec![tidy(text)],
            });
        }
    }
    for package in &packages {
        parts.push(library(package)?);
    }
    parts.sort_by_key(|part| part.name.to_lowercase());

    let mut out = format!(
        "Third-party notices for Montana {} ({target})\n\n\
         Montana's own licence is in the LICENSE file. The program also holds the work of others:\n\
         the libraries, fonts and scripts listed here, each with the licence it is used under. The\n\
         texts of the licences follow the list. The Rust standard library, which is in the program\n\
         too, has its notices in {RUST_NOTICES}.\n\n",
        env!("CARGO_PKG_VERSION")
    );
    for Part {
        name,
        licence,
        link,
        ..
    } in &parts
    {
        out += &format!("{name}: {licence}\n    {link}\n");
    }
    out += "\nThe source code of the ones under MPL-2.0, which are used unchanged:\n";
    for source in parts.iter().filter_map(|part| part.source.as_ref()) {
        out += &format!("    {source}\n");
    }

    // Many libraries share a text to the letter; each text is given once.
    let mut texts: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
    for part in &parts {
        for text in &part.texts {
            texts.entry(text).or_default().push(&part.name);
        }
    }
    let mut texts: Vec<_> = texts
        .into_iter()
        .map(|(text, names)| (names, text))
        .collect();
    texts.sort_by_key(|(names, _)| names[0].to_lowercase());
    for (names, text) in texts {
        out += &format!("\n{}\n{}\n\n{text}", "=".repeat(80), names.join(", "));
    }
    Ok(out)
}

/// What cargo knows about the packages that end up in the app: those linked into it, and the macros
/// that write code into them, but not what those macros and build scripts are made with.
fn packages(target: &str) -> Result<Vec<Value>> {
    let cargo = std::env::var("CARGO").unwrap_or_else(|_| "cargo".to_owned());
    let manifest = concat!(env!("CARGO_MANIFEST_DIR"), "/Cargo.toml");
    let tree = |edges: &str| {
        run(
            &cargo,
            &[
                "tree",
                "--locked",
                "--manifest-path",
                manifest,
                "--target",
                target,
                "--edges",
                edges,
                "--prefix",
                "none",
                "--format",
                "{p}",
            ],
        )
    };
    let linked = tree("normal,no-proc-macro")?;
    let all = tree("normal")?;
    let mut built: BTreeSet<(String, String)> = BTreeSet::new();
    for line in linked
        .lines()
        .chain(all.lines().filter(|line| line.contains("(proc-macro)")))
    {
        let mut words = line.split_whitespace();
        if let (Some(name), Some(version)) = (words.next(), words.next()) {
            built.insert((name.to_owned(), version.trim_start_matches('v').to_owned()));
        }
    }

    let metadata: Value = serde_json::from_str(&run(
        &cargo,
        &[
            "metadata",
            "--locked",
            "--manifest-path",
            manifest,
            "--filter-platform",
            target,
            "--format-version",
            "1",
        ],
    )?)?;
    let list = |key: &str| metadata[key].as_array().cloned().unwrap_or_default();
    let own = list("workspace_members");
    let mut packages = Vec::new();
    for package in list("packages") {
        let key = (
            text_of(&package, "name").to_owned(),
            text_of(&package, "version").to_owned(),
        );
        if built.remove(&key) && !own.contains(&package["id"]) {
            packages.push(package);
        }
    }
    if !built.is_empty() {
        return Err(format!("cargo metadata doesn't know {built:?}").into());
    }
    Ok(packages)
}

fn text_of<'a>(package: &'a Value, key: &str) -> &'a str {
    package[key].as_str().unwrap_or_default()
}

/// A library with the licence it is used under and the texts that go with that.
fn library(package: &Value) -> Result<Part> {
    let (name, version) = (text_of(package, "name"), text_of(package, "version"));
    let declared = text_of(package, "license");
    let folder = Path::new(text_of(package, "manifest_path"))
        .parent()
        .ok_or("no folder")?;
    let fail = |what: &str| format!("{name} {version} ({declared}): {what}");

    let mut texts = Vec::new();
    for file in licence_files(folder, Path::new("")).map_err(|e| fail(&e.to_string()))? {
        let text = tidy(&String::from_utf8_lossy(&fs::read(folder.join(file))?));
        // The bare form, with the name of nobody in it, isn't the notice that MIT asks for.
        if !text.contains("<copyright holders>") {
            texts.push(text);
        }
    }
    if texts.iter().all(|text| licences_in(text).is_empty())
        && let Some((_, supplied)) = SUPPLIED.iter().find(|(names, _)| names.contains(&name))
    {
        texts.extend(supplied.iter().map(|text| tidy(text)));
    }

    let choices = choices(declared).map_err(|e| fail(&e.to_string()))?;
    let has = |licence: &str, texts: &[String]| {
        texts
            .iter()
            .any(|text| licences_in(text).contains(&licence))
    };
    let rank = |licence: &str| LICENCES.iter().position(|(known, _)| *known == licence);
    let chosen = choices
        .iter()
        .filter(|all| all.iter().all(|l| has(l, &texts) || l == "Apache-2.0"))
        .filter_map(|all| {
            all.iter()
                .map(|l| rank(l))
                .collect::<Option<Vec<_>>>()
                .zip(Some(all))
        })
        .min_by_key(|(ranks, _)| ranks.iter().max().copied())
        .map(|(_, all)| all)
        .ok_or_else(|| fail("no licence text, or one to look at first: see notices/README.md"))?;
    if chosen.contains("Apache-2.0") && !has("Apache-2.0", &texts) {
        texts.push(tidy(APACHE));
    }
    // The licences not chosen stay out. Notices, and texts for parts of the library, stay in.
    texts.retain(|text| {
        let found = licences_in(text);
        found.iter().any(|l| chosen.contains(*l))
            || !found
                .iter()
                .any(|l| choices.iter().any(|all| all.contains(*l)))
    });
    Ok(Part {
        name: format!("{name} {version}"),
        licence: chosen
            .iter()
            .map(String::as_str)
            .collect::<Vec<_>>()
            .join(" and "),
        link: format!("https://crates.io/crates/{name}/{version}"),
        source: chosen
            .contains("MPL-2.0")
            .then(|| format!("https://static.crates.io/crates/{name}/{name}-{version}.crate")),
        texts,
    })
}

/// The files with licences and notices of a package, from its folder.
fn licence_files(package: &Path, inside: &Path) -> Result<Vec<PathBuf>> {
    let mut entries = fs::read_dir(package.join(inside))?.collect::<std::io::Result<Vec<_>>>()?;
    entries.sort_by_key(|entry| entry.file_name());
    let mut files = Vec::new();
    for entry in entries {
        let path = inside.join(entry.file_name());
        let name = entry.file_name().to_string_lossy().to_lowercase();
        if entry.file_type()?.is_dir() {
            if !(inside == Path::new("") && NOT_BUILT.contains(&name.as_str())) {
                files.extend(licence_files(package, &path)?);
            }
            continue;
        }
        let code = [".rs", ".json", ".toml", ".py", ".sh"]
            .iter()
            .any(|end| name.ends_with(end));
        let named = path.iter().any(|part| {
            let part = part.to_string_lossy().to_lowercase();
            ["licen", "unlicen", "copying", "copyright", "notice"]
                .iter()
                .any(|start| part.starts_with(start))
        });
        if named && !code {
            files.push(path);
        }
    }
    Ok(files)
}

/// The licences whose full text is in `text`.
fn licences_in(text: &str) -> Vec<&'static str> {
    let words = text
        .split_whitespace()
        .collect::<Vec<_>>()
        .join(" ")
        .to_lowercase();
    let names_kept = words.contains("neither the name") || words.contains("the names of its");
    LICENCES
        .iter()
        .filter(|(licence, sign)| {
            words.contains(sign)
                && match *licence {
                    "BSD-2-Clause" => !names_kept,
                    "BSD-3-Clause" => names_kept,
                    _ => true,
                }
        })
        .map(|(licence, _)| *licence)
        .collect()
}

/// The ways to use a library under what its `license` says ("(MIT OR Apache-2.0) AND
/// Unicode-3.0"): each is the licences that apply together.
fn choices(declared: &str) -> Result<Vec<BTreeSet<String>>> {
    let spaced = declared
        .replace('/', " OR ")
        .replace('(', " ( ")
        .replace(')', " ) ");
    let mut words = spaced.split_whitespace().peekable();
    let found = either(&mut words)?;
    match words.next() {
        None => Ok(found),
        Some(word) => Err(format!("\"{word}\" is out of place in its licence").into()),
    }
}

type Words<'a> = std::iter::Peekable<std::str::SplitWhitespace<'a>>;

fn either(words: &mut Words) -> Result<Vec<BTreeSet<String>>> {
    let mut found = both(words)?;
    while words.next_if_eq(&"OR").is_some() {
        found.extend(both(words)?);
    }
    Ok(found)
}

fn both(words: &mut Words) -> Result<Vec<BTreeSet<String>>> {
    let mut found = one(words)?;
    while words.next_if_eq(&"AND").is_some() {
        let more = one(words)?;
        found = found
            .iter()
            .flat_map(|a| more.iter().map(move |b| a | b))
            .collect();
    }
    Ok(found)
}

fn one(words: &mut Words) -> Result<Vec<BTreeSet<String>>> {
    match words.next() {
        Some("(") => {
            let found = either(words)?;
            words
                .next_if_eq(&")")
                .ok_or("its licence has an open bracket")?;
            Ok(found)
        }
        Some(licence) if !matches!(licence, ")" | "AND" | "OR" | "WITH") => {
            // An exception only allows more, and "or later" can be the version itself.
            if words.next_if_eq(&"WITH").is_some() {
                words.next();
            }
            Ok(vec![BTreeSet::from([licence
                .trim_end_matches('+')
                .to_owned()])])
        }
        _ => Err("it names no licence".into()),
    }
}

/// A text with plain line ends, no empty lines around it and one line end after it.
fn tidy(text: &str) -> String {
    let lines: Vec<_> = text.lines().map(str::trim_end).collect();
    lines.join("\n").trim_matches('\n').to_owned() + "\n"
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every system the app is made for, whichever this one is, so that a library that needs a look
    /// shows up on all of them.
    #[test]
    fn every_download_has_its_notices() {
        for target in [
            "aarch64-apple-darwin",
            "x86_64-apple-darwin",
            "aarch64-pc-windows-msvc",
            "x86_64-pc-windows-msvc",
            "aarch64-unknown-linux-gnu",
            "x86_64-unknown-linux-gnu",
        ] {
            let notices = notices(target).unwrap_or_else(|e| panic!("{target}: {e}"));
            let listed = |name: &str| notices.contains(&format!("\n{name}"));
            for name in [
                "Liberation Sans: OFL-1.1",
                "rvt 0",
                "xterm.js: MIT",
                "wry 0",
                "serde_derive 1",
            ] {
                assert!(listed(name), "{target}: {name}");
            }
            assert_eq!(
                listed("Microsoft Edge WebView2 loader: "),
                target.contains("windows")
            );
            assert_eq!(listed("gtk 0"), target.contains("linux"));
            assert_eq!(listed("objc2 0"), target.contains("apple"));
            // Only used while building.
            assert!(!listed("syn "));
            assert!(!listed("algo-"));
            assert!(notices.contains("/crates/smartstring/smartstring-"));
            // The notice Apache-2.0 asks to pass on.
            assert!(notices.contains("rvt-rs — open reader for Autodesk Revit files"));
        }
    }

    /// Fonts and scripts in this repository, too, when others are added.
    #[test]
    fn files_of_others_in_the_repository_are_listed() {
        fn look(folder: &Path, inside: &[String]) -> usize {
            let mut found = 0;
            for entry in fs::read_dir(folder).unwrap().map(|entry| entry.unwrap()) {
                let name = entry.file_name().into_string().unwrap();
                if entry.file_type().unwrap().is_dir() {
                    if name != "tests" && name != "target" {
                        found += look(&entry.path(), inside);
                    }
                } else if name.contains("LICENSE") {
                    let text = tidy(&fs::read_to_string(entry.path()).unwrap());
                    assert!(
                        inside.contains(&text),
                        "{} is not in INSIDE",
                        entry.path().display()
                    );
                    found += 1;
                }
            }
            found
        }
        let inside = INSIDE.map(|(.., text)| tidy(text));
        let crates = Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap();
        assert!(look(crates, &inside) >= 4);
    }

    #[test]
    fn licences_are_read_as_cargo_writes_them() {
        let said = |declared: &str| -> Vec<String> {
            choices(declared)
                .unwrap()
                .iter()
                .map(|all| all.iter().map(String::as_str).collect::<Vec<_>>().join("&"))
                .collect()
        };
        assert_eq!(said("MIT"), ["MIT"]);
        assert_eq!(said("MIT/Apache-2.0"), ["MIT", "Apache-2.0"]);
        assert_eq!(said("MPL-2.0+"), ["MPL-2.0"]);
        assert_eq!(
            said("(MIT OR Apache-2.0) AND Unicode-3.0"),
            ["MIT&Unicode-3.0", "Apache-2.0&Unicode-3.0"]
        );
        assert_eq!(
            said("Apache-2.0 WITH LLVM-exception OR MIT"),
            ["Apache-2.0", "MIT"]
        );
        for wrong in ["", "MIT OR", "(MIT", "MIT)", "MIT Apache-2.0"] {
            assert!(choices(wrong).is_err(), "{wrong}");
        }
    }

    #[test]
    fn a_library_that_needs_a_look_is_an_error() {
        let folder = std::env::temp_dir().join(format!("montana-notices-{}", std::process::id()));
        fs::create_dir_all(&folder).unwrap();
        let of = |licence: &str| {
            library(&serde_json::json!({
                "name": "made-up",
                "version": "1.0.0",
                "license": licence,
                "manifest_path": folder.join("Cargo.toml"),
            }))
        };
        assert!(of("MIT").is_err());
        assert!(of("GPL-3.0").is_err());
        let bare =
            include_str!("../notices/lz4_flex.txt").replace("Pascal Seitz", "<copyright holders>");
        fs::write(folder.join("LICENSE"), bare).unwrap();
        assert!(of("MIT").is_err());
        assert_eq!(of("MIT OR Apache-2.0").unwrap().licence, "Apache-2.0");
        fs::write(
            folder.join("LICENSE"),
            include_str!("../notices/lz4_flex.txt"),
        )
        .unwrap();
        assert_eq!(of("MIT OR Apache-2.0").unwrap().licence, "MIT");
        assert!(of("MIT AND GPL-3.0").is_err());
        assert!(of("BSD-3-Clause").is_err());
        fs::remove_dir_all(&folder).unwrap();
    }
}
