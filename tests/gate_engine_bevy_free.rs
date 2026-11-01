//! Boundary gate: `src/engine/` must not name Bevy.
//!
//! The engine owns the native physics state and depends only on `oxijolt` and `std`. This gate reads
//! every `.rs` file under `src/engine/` (declared with `mod` or not) and reports:
//!
//! - `bevy-ident`: any identifier `bevy` or `bevy_*`, raw identifiers included, also inside macro
//!   input. Comments, strings and doc text are not identifiers and are skipped.
//! - `crate-root`: a `crate::…` path that leaves `crate::engine`.
//! - `super-escape`: more leading `super`s than the module depth, which reaches the crate root.
//! - `crate-alias`: `extern crate self as …` in any file under `src/`, not only the engine, which
//!   binds the crate root under another name and lets a path leave the engine.
//! - `include-macro` and `path-attr`: `include!`, `#[path = …]` and `path` inside `cfg_attr`, which
//!   would load source the gate does not see.
//! - `lib-macro-order`: a macro item or a `#[macro_use]` item in `src/lib.rs` before `mod engine;`,
//!   which would put a macro in scope of the engine.
//!
//! A missing or empty engine, a file that does not parse, or an engine without a single declaration
//! is reported as "GATE broken", never as a pass.
//!
//! Limitation: this is source analysis, not macro expansion or name resolution. Paths inside macro
//! input are checked only for Bevy identifiers. A dependency renamed in `Cargo.toml` or an external
//! code-generating macro would need an extension of this gate. A renaming `extern crate bevy as …`
//! outside the engine is not checked.

use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};

use proc_macro2::{Delimiter, Span, TokenStream, TokenTree};
use syn::visit::{self, Visit};

/// One rule broken at one place.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct Violation {
    file: String,
    line: usize,
    column: usize,
    rule: &'static str,
    text: String,
}

impl fmt::Display for Violation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{}:{}:{} {} {}",
            self.file, self.line, self.column, self.rule, self.text
        )
    }
}

/// The gate cannot judge its input.
#[derive(Debug, PartialEq, Eq)]
enum Broken {
    MissingDir(PathBuf),
    Unreadable { path: PathBuf, error: String },
    NoRustFiles(PathBuf),
    Unparsable { path: PathBuf, error: String },
    NoDeclarations,
    LibWithoutEngine(PathBuf),
}

impl fmt::Display for Broken {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::MissingDir(path) => write!(f, "{} does not exist", path.display()),
            Self::Unreadable { path, error } => {
                write!(f, "{} is unreadable: {error}", path.display())
            }
            Self::NoRustFiles(path) => write!(f, "{} has no .rs files", path.display()),
            Self::Unparsable { path, error } => {
                write!(f, "{} does not parse: {error}", path.display())
            }
            Self::NoDeclarations => write!(f, "src/engine has no declarations"),
            Self::LibWithoutEngine(path) => {
                write!(f, "{} does not declare `mod engine;`", path.display())
            }
        }
    }
}

/// Checks every `.rs` file under `root` and the order of items in `lib_rs`.
fn check_tree(root: &Path, lib_rs: &Path) -> Result<Vec<Violation>, Broken> {
    if !root.is_dir() {
        return Err(Broken::MissingDir(root.to_path_buf()));
    }
    let mut files = Vec::new();
    collect_rs_files(root, &mut files)?;
    files.sort();
    if files.is_empty() {
        return Err(Broken::NoRustFiles(root.to_path_buf()));
    }

    let mut violations = Vec::new();
    let mut items = 0;
    for path in &files {
        let relative = path.strip_prefix(root).unwrap_or(path);
        let label = format!("src/engine/{}", slash_path(relative));
        let source = read(path)?;
        let report = analyze(&label, &source, module_depth(relative)).map_err(|error| {
            Broken::Unparsable {
                path: path.clone(),
                error,
            }
        })?;
        items += report.items;
        violations.extend(report.violations);
    }
    if items == 0 {
        return Err(Broken::NoDeclarations);
    }

    // `extern crate self as …` anywhere in the crate binds the root under a name the engine could use.
    let src = lib_rs
        .parent()
        .ok_or_else(|| Broken::LibWithoutEngine(lib_rs.to_path_buf()))?;
    let mut outside = Vec::new();
    collect_rs_files(src, &mut outside)?;
    outside.retain(|path| !path.starts_with(root));
    outside.sort();
    for path in &outside {
        let relative = path.strip_prefix(src).unwrap_or(path);
        let label = format!("src/{}", slash_path(relative));
        let tokens: TokenStream = read(path)?.parse().map_err(|error| Broken::Unparsable {
            path: path.clone(),
            error: format!("{error:?}"),
        })?;
        check_crate_alias(&label, tokens, &mut violations);
    }

    let lib_source = read(lib_rs)?;
    violations.extend(check_lib(&lib_source).map_err(|error| match error {
        LibError::Parse(error) => Broken::Unparsable {
            path: lib_rs.to_path_buf(),
            error,
        },
        LibError::NoEngine => Broken::LibWithoutEngine(lib_rs.to_path_buf()),
    })?);

    violations.sort();
    Ok(violations)
}

fn read(path: &Path) -> Result<String, Broken> {
    fs::read_to_string(path).map_err(|error| Broken::Unreadable {
        path: path.to_path_buf(),
        error: error.to_string(),
    })
}

fn collect_rs_files(dir: &Path, out: &mut Vec<PathBuf>) -> Result<(), Broken> {
    let unreadable = |error: std::io::Error| Broken::Unreadable {
        path: dir.to_path_buf(),
        error: error.to_string(),
    };
    for entry in fs::read_dir(dir).map_err(unreadable)? {
        let path = entry.map_err(unreadable)?.path();
        if path.is_dir() {
            collect_rs_files(&path, out)?;
        } else if path.extension().is_some_and(|ext| ext == "rs") {
            out.push(path);
        }
    }
    Ok(())
}

fn slash_path(path: &Path) -> String {
    path.components()
        .map(|part| part.as_os_str().to_string_lossy())
        .collect::<Vec<_>>()
        .join("/")
}

/// Module depth below `src/engine`: `mod.rs` is 0, `world.rs` and `a/mod.rs` are 1, `a/b.rs` is 2.
fn module_depth(relative: &Path) -> usize {
    let parts = relative.components().count();
    let is_mod_rs = relative.file_name().is_some_and(|name| name == "mod.rs");
    parts - 1 + usize::from(!is_mod_rs)
}

struct FileReport {
    violations: Vec<Violation>,
    items: usize,
}

/// Checks one engine file at the given module depth.
fn analyze(label: &str, source: &str, depth: usize) -> Result<FileReport, String> {
    let tokens: TokenStream = source.parse().map_err(|error| format!("{error:?}"))?;
    let file = syn::parse_file(source).map_err(|error| error.to_string())?;

    let mut violations = Vec::new();
    check_tokens(label, tokens, &mut violations);

    let mut visitor = PathVisitor {
        label,
        depth,
        items: 0,
        violations: &mut violations,
    };
    visitor.visit_file(&file);
    let items = visitor.items;

    violations.sort();
    Ok(FileReport { violations, items })
}

/// The rules of the violations in one source at the given depth (fixtures use it).
fn check_source(source: &str, depth: usize) -> Vec<&'static str> {
    match analyze("fixture.rs", source, depth) {
        Ok(report) => report.violations.into_iter().map(|v| v.rule).collect(),
        Err(error) => panic!("fixture does not parse: {error}"),
    }
}

fn violation(label: &str, span: Span, rule: &'static str, text: String) -> Violation {
    let start = span.start();
    Violation {
        file: label.to_owned(),
        line: start.line,
        column: start.column + 1,
        rule,
        text,
    }
}

fn ident_text(ident: &proc_macro2::Ident) -> String {
    let text = ident.to_string();
    text.strip_prefix("r#").map(str::to_owned).unwrap_or(text)
}

/// Token rules: Bevy identifiers, `include!`, `path` attributes and `extern crate self`, at any
/// nesting depth.
fn check_tokens(label: &str, tokens: TokenStream, out: &mut Vec<Violation>) {
    let trees: Vec<TokenTree> = tokens.into_iter().collect();
    for (index, tree) in trees.iter().enumerate() {
        match tree {
            TokenTree::Ident(ident) => {
                let text = ident_text(ident);
                if text == "bevy" || text.starts_with("bevy_") {
                    out.push(violation(label, ident.span(), "bevy-ident", text));
                } else if text == "include" && is_punct(trees.get(index + 1), '!') {
                    out.push(violation(label, ident.span(), "include-macro", text));
                } else if is_extern_crate_self(&trees, index) {
                    out.push(violation(
                        label,
                        ident.span(),
                        "crate-alias",
                        "extern crate self".to_owned(),
                    ));
                }
            }
            TokenTree::Punct(punct) if punct.as_char() == '#' => {
                let mut next = index + 1;
                if is_punct(trees.get(next), '!') {
                    next += 1;
                }
                if let Some(TokenTree::Group(group)) = trees.get(next)
                    && group.delimiter() == Delimiter::Bracket
                    && attribute_sets_path(group.stream())
                {
                    out.push(violation(
                        label,
                        punct.span(),
                        "path-attr",
                        group.stream().to_string(),
                    ));
                }
            }
            TokenTree::Group(group) => check_tokens(label, group.stream(), out),
            _ => {}
        }
    }
}

/// `extern crate self` starting at `trees[index]`.
fn is_extern_crate_self(trees: &[TokenTree], index: usize) -> bool {
    is_ident(trees.get(index), "extern")
        && is_ident(trees.get(index + 1), "crate")
        && is_ident(trees.get(index + 2), "self")
}

/// `crate-alias` only, at any nesting depth: the rule that also applies outside the engine.
fn check_crate_alias(label: &str, tokens: TokenStream, out: &mut Vec<Violation>) {
    let trees: Vec<TokenTree> = tokens.into_iter().collect();
    for (index, tree) in trees.iter().enumerate() {
        match tree {
            TokenTree::Ident(ident) if is_extern_crate_self(&trees, index) => {
                out.push(violation(
                    label,
                    ident.span(),
                    "crate-alias",
                    "extern crate self".to_owned(),
                ));
            }
            TokenTree::Group(group) => check_crate_alias(label, group.stream(), out),
            _ => {}
        }
    }
}

fn is_punct(tree: Option<&TokenTree>, ch: char) -> bool {
    matches!(tree, Some(TokenTree::Punct(punct)) if punct.as_char() == ch)
}

fn is_ident(tree: Option<&TokenTree>, name: &str) -> bool {
    matches!(tree, Some(TokenTree::Ident(ident)) if ident == name)
}

/// `path = …` as the attribute, or anywhere inside a `cfg_attr(…)`.
fn attribute_sets_path(attribute: TokenStream) -> bool {
    let trees: Vec<TokenTree> = attribute.into_iter().collect();
    match trees.first() {
        Some(TokenTree::Ident(ident)) if ident == "path" => is_punct(trees.get(1), '='),
        Some(TokenTree::Ident(ident)) if ident == "cfg_attr" => match trees.get(1) {
            Some(TokenTree::Group(args)) => contains_path_assignment(args.stream()),
            _ => false,
        },
        _ => false,
    }
}

fn contains_path_assignment(tokens: TokenStream) -> bool {
    let trees: Vec<TokenTree> = tokens.into_iter().collect();
    trees.iter().enumerate().any(|(index, tree)| match tree {
        TokenTree::Ident(ident) => ident == "path" && is_punct(trees.get(index + 1), '='),
        TokenTree::Group(group) => contains_path_assignment(group.stream()),
        _ => false,
    })
}

/// Path rules over the parsed file, with the current module depth.
struct PathVisitor<'a> {
    label: &'a str,
    depth: usize,
    items: usize,
    violations: &'a mut Vec<Violation>,
}

impl PathVisitor<'_> {
    fn check_path(&mut self, segments: &[(String, Span)]) {
        let Some((first, span)) = segments.first() else {
            return;
        };
        let text = segments
            .iter()
            .map(|(segment, _)| segment.as_str())
            .collect::<Vec<_>>()
            .join("::");
        if first == "crate" {
            if segments.get(1).is_none_or(|(second, _)| second != "engine") {
                self.violations
                    .push(violation(self.label, *span, "crate-root", text));
            }
            return;
        }
        let supers = segments
            .iter()
            .skip_while(|(segment, _)| segment == "self")
            .take_while(|(segment, _)| segment == "super")
            .count();
        if supers > self.depth {
            self.violations
                .push(violation(self.label, *span, "super-escape", text));
        }
    }

    fn expand_use(&mut self, tree: &syn::UseTree, prefix: &mut Vec<(String, Span)>) {
        let leaf = |this: &mut Self, prefix: &[(String, Span)], name: String, span: Span| {
            let mut path = prefix.to_vec();
            path.push((name, span));
            this.check_path(&path);
        };
        match tree {
            syn::UseTree::Path(path) => {
                prefix.push((ident_text(&path.ident), path.ident.span()));
                self.expand_use(&path.tree, prefix);
                prefix.pop();
            }
            syn::UseTree::Name(name) => {
                leaf(self, prefix, ident_text(&name.ident), name.ident.span());
            }
            syn::UseTree::Rename(rename) => {
                leaf(self, prefix, ident_text(&rename.ident), rename.ident.span());
            }
            syn::UseTree::Glob(glob) => {
                leaf(self, prefix, "*".to_owned(), glob.star_token.span);
            }
            syn::UseTree::Group(group) => {
                for item in &group.items {
                    self.expand_use(item, prefix);
                }
            }
        }
    }
}

impl<'ast> Visit<'ast> for PathVisitor<'_> {
    fn visit_item(&mut self, item: &'ast syn::Item) {
        if !matches!(
            item,
            syn::Item::Use(_) | syn::Item::Mod(_) | syn::Item::ExternCrate(_) | syn::Item::Macro(_)
        ) {
            self.items += 1;
        }
        visit::visit_item(self, item);
    }

    fn visit_item_mod(&mut self, item: &'ast syn::ItemMod) {
        if item.content.is_some() {
            self.depth += 1;
            visit::visit_item_mod(self, item);
            self.depth -= 1;
        } else {
            visit::visit_item_mod(self, item);
        }
    }

    fn visit_item_use(&mut self, item: &'ast syn::ItemUse) {
        if item.leading_colon.is_none() {
            self.expand_use(&item.tree, &mut Vec::new());
        }
    }

    fn visit_path(&mut self, path: &'ast syn::Path) {
        if path.leading_colon.is_none() {
            let segments: Vec<(String, Span)> = path
                .segments
                .iter()
                .map(|segment| (ident_text(&segment.ident), segment.ident.span()))
                .collect();
            self.check_path(&segments);
        }
        visit::visit_path(self, path);
    }

    fn visit_visibility(&mut self, _visibility: &'ast syn::Visibility) {}
}

enum LibError {
    Parse(String),
    NoEngine,
}

/// `lib-macro-order`: no macro item and no `#[macro_use]` item before `mod engine;`.
fn check_lib(source: &str) -> Result<Vec<Violation>, LibError> {
    let file = syn::parse_file(source).map_err(|error| LibError::Parse(error.to_string()))?;
    let mut violations = Vec::new();
    for item in &file.items {
        if let syn::Item::Mod(module) = item
            && module.ident == "engine"
        {
            return Ok(violations);
        }
        let attributes: &[syn::Attribute] = match item {
            syn::Item::Const(i) => &i.attrs,
            syn::Item::Enum(i) => &i.attrs,
            syn::Item::ExternCrate(i) => &i.attrs,
            syn::Item::Fn(i) => &i.attrs,
            syn::Item::ForeignMod(i) => &i.attrs,
            syn::Item::Impl(i) => &i.attrs,
            syn::Item::Macro(i) => &i.attrs,
            syn::Item::Mod(i) => &i.attrs,
            syn::Item::Static(i) => &i.attrs,
            syn::Item::Struct(i) => &i.attrs,
            syn::Item::Trait(i) => &i.attrs,
            syn::Item::TraitAlias(i) => &i.attrs,
            syn::Item::Type(i) => &i.attrs,
            syn::Item::Union(i) => &i.attrs,
            syn::Item::Use(i) => &i.attrs,
            _ => &[],
        };
        let macro_use = attributes
            .iter()
            .find(|attribute| attribute.path().is_ident("macro_use"));
        if let syn::Item::Macro(item_macro) = item {
            let span = item_macro
                .mac
                .path
                .segments
                .first()
                .map_or_else(Span::call_site, |segment| segment.ident.span());
            violations.push(violation(
                "src/lib.rs",
                span,
                "lib-macro-order",
                "macro item before `mod engine;`".to_owned(),
            ));
        } else if let Some(attribute) = macro_use {
            violations.push(violation(
                "src/lib.rs",
                attribute.pound_token.span,
                "lib-macro-order",
                "#[macro_use] item before `mod engine;`".to_owned(),
            ));
        }
    }
    Err(LibError::NoEngine)
}

#[test]
fn engine_is_bevy_free() {
    let manifest = Path::new(env!("CARGO_MANIFEST_DIR"));
    let result = check_tree(&manifest.join("src/engine"), &manifest.join("src/lib.rs"));
    let violations = match result {
        Ok(violations) => violations,
        Err(broken) => panic!("GATE broken: {broken}"),
    };
    let listing: Vec<String> = violations.iter().map(ToString::to_string).collect();
    assert!(
        violations.is_empty(),
        "src/engine must not name Bevy or leave the engine module:\n{}",
        listing.join("\n")
    );
}

#[test]
fn bevy_identifiers_are_violations() {
    assert_eq!(check_source("use bevy_ecs::prelude::*;", 1), ["bevy-ident"]);
    assert_eq!(check_source("use ::bevy::app::App;", 1), ["bevy-ident"]);
    assert_eq!(check_source("fn f(r#bevy: u8) {}", 1), ["bevy-ident"]);
    assert_eq!(check_source("use bevy as b;", 1), ["bevy-ident"]);
    assert_eq!(
        check_source("macro_rules! m { () => { bevy::prelude::App }; }", 1),
        ["bevy-ident"]
    );
    assert_eq!(
        check_source(
            "fn f() { println!(\"{:?}\", bevy_ecs::entity::Entity::PLACEHOLDER); }",
            1
        ),
        ["bevy-ident"]
    );
}

#[test]
fn comments_strings_and_docs_are_not_identifiers() {
    assert!(check_source("// bevy\nstruct S;", 1).is_empty());
    assert!(check_source("const S: &str = \"bevy\";", 1).is_empty());
    assert!(check_source("/// bevy\nstruct S;", 1).is_empty());
    assert!(check_source("//! bevy_ecs\nstruct S;", 0).is_empty());
}

#[test]
fn crate_paths_must_stay_in_the_engine() {
    assert_eq!(
        check_source("use crate::resource::JoltWorld;", 1),
        ["crate-root"]
    );
    assert_eq!(
        check_source("use crate::JoltWorld as W;", 1),
        ["crate-root"]
    );
    assert_eq!(
        check_source("fn f() -> crate::JoltWorld { todo!() }", 1),
        ["crate-root"]
    );
    assert!(check_source("use crate::engine::Engine;", 1).is_empty());
    assert_eq!(check_source("use crate::*;", 1), ["crate-root"]);
    assert!(check_source("use crate::{engine::Engine};", 1).is_empty());
}

#[test]
fn super_must_not_reach_the_crate_root() {
    assert_eq!(check_source("use super::Foo;", 0), ["super-escape"]);
    assert_eq!(
        check_source("use super::{super::plugin::Marker};", 1),
        ["super-escape"]
    );
    assert_eq!(
        check_source("fn f() { super::super::g(); }", 1),
        ["super-escape"]
    );
    assert_eq!(check_source("use super::super::*;", 1), ["super-escape"]);
    assert_eq!(
        check_source("use super::{super::Marker as M};", 1),
        ["super-escape"]
    );
    assert!(check_source("use super::Engine;", 1).is_empty());
    assert!(check_source("mod tests { use super::*; }", 0).is_empty());
    assert!(check_source("mod tests { use super::super::Engine; }", 1).is_empty());
    assert_eq!(check_source("use self::super::Foo;", 0), ["super-escape"]);
    assert_eq!(
        check_source("fn f() { self::super::super::g(); }", 1),
        ["super-escape"]
    );
    assert!(check_source("use self::super::Engine;", 1).is_empty());
}

#[test]
fn crate_self_alias_is_a_violation() {
    assert_eq!(check_source("extern crate self as x;", 1), ["crate-alias"]);
    assert_eq!(
        check_source("mod m { extern crate self as y; }", 0),
        ["crate-alias"]
    );
    assert_eq!(
        check_source("macro_rules! m { () => { extern crate self as z; }; }", 1),
        ["crate-alias"]
    );
    assert_eq!(
        check_source("extern crate self as r#w;", 1),
        ["crate-alias"]
    );
    assert!(check_source("extern crate oxijolt as o;", 1).is_empty());
    assert!(check_source("extern crate std;", 1).is_empty());
    assert!(check_source("// extern crate self as c\nstruct S;", 1).is_empty());
}

#[test]
fn visibility_is_not_a_path() {
    assert!(check_source("pub(crate) struct S;", 0).is_empty());
    assert!(check_source("pub(super) fn f() {}", 0).is_empty());
    assert!(check_source("pub(in crate::engine) struct S;", 1).is_empty());
}

#[test]
fn source_redirection_is_a_violation() {
    assert_eq!(check_source("include!(\"x.rs\");", 1), ["include-macro"]);
    assert_eq!(check_source("#[path = \"x.rs\"] mod m;", 1), ["path-attr"]);
    assert_eq!(
        check_source("#[cfg_attr(test, path = \"x.rs\")] mod m;", 1),
        ["path-attr"]
    );
}

#[test]
fn module_depth_follows_the_file_layout() {
    assert_eq!(module_depth(Path::new("mod.rs")), 0);
    assert_eq!(module_depth(Path::new("world.rs")), 1);
    assert_eq!(module_depth(Path::new("a/mod.rs")), 1);
    assert_eq!(module_depth(Path::new("a/b.rs")), 2);
}

/// A fresh fixture tree: `engine/` with the given files and a `lib.rs` with the given source.
fn fixture_tree(name: &str, files: &[(&str, &str)], lib: &str) -> (PathBuf, PathBuf) {
    fixture_tree_with(name, files, lib, &[])
}

/// As [`fixture_tree`], plus `extra` files written next to `lib.rs`, outside `engine/`.
fn fixture_tree_with(
    name: &str,
    files: &[(&str, &str)],
    lib: &str,
    extra: &[(&str, &str)],
) -> (PathBuf, PathBuf) {
    let base = Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join("gate_engine_bevy_free")
        .join(name);
    if base.exists() {
        fs::remove_dir_all(&base).expect("fixture directory can be cleared");
    }
    let engine = base.join("engine");
    fs::create_dir_all(&engine).expect("fixture directory can be created");
    for (file, source) in files {
        let path = engine.join(file);
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent).expect("fixture subdirectory can be created");
        }
        fs::write(path, source).expect("fixture file can be written");
    }
    for (file, source) in extra {
        let path = base.join(file);
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent).expect("fixture subdirectory can be created");
        }
        fs::write(path, source).expect("fixture file can be written");
    }
    let lib_rs = base.join("lib.rs");
    fs::write(&lib_rs, lib).expect("fixture lib.rs can be written");
    (engine, lib_rs)
}

#[test]
fn crate_self_alias_outside_the_engine_is_a_violation() {
    let files = [("mod.rs", "pub(crate) struct Engine;\n")];

    let (engine, lib) = fixture_tree(
        "alias_in_lib",
        &files,
        "extern crate self as x;\nmod engine;\n",
    );
    let violations = check_tree(&engine, &lib).expect("fixture tree is judged");
    assert_eq!(violations.len(), 1, "{violations:?}");
    assert_eq!(violations[0].rule, "crate-alias");
    assert_eq!(violations[0].file, "src/lib.rs");

    let (engine, lib) = fixture_tree_with(
        "alias_in_nested_module",
        &files,
        "mod engine;\nmod other;\n",
        &[("other/mod.rs", "mod m { extern crate self as y; }\n")],
    );
    let violations = check_tree(&engine, &lib).expect("fixture tree is judged");
    assert_eq!(violations.len(), 1, "{violations:?}");
    assert_eq!(violations[0].rule, "crate-alias");
    assert_eq!(violations[0].file, "src/other/mod.rs");

    let (engine, lib) = fixture_tree_with(
        "bevy_outside_the_engine",
        &files,
        "mod engine;\nmod other;\n",
        &[(
            "other.rs",
            "use bevy::prelude::*;\nextern crate std as s;\n// extern crate self as z;\nconst T: &str = \"extern crate self as w\";\n",
        )],
    );
    assert_eq!(check_tree(&engine, &lib), Ok(vec![]));
}

#[test]
fn tree_reports_violations_in_undeclared_files() {
    let (engine, lib) = fixture_tree(
        "undeclared",
        &[
            ("mod.rs", "mod world;\n"),
            ("world.rs", "pub(crate) struct Engine;\n"),
            ("planted.rs", "use bevy_ecs::prelude::*;\n"),
        ],
        "mod engine;\n",
    );
    let violations = check_tree(&engine, &lib).expect("fixture tree is judged");
    assert_eq!(violations.len(), 1);
    assert_eq!(violations[0].file, "src/engine/planted.rs");
    assert_eq!(violations[0].rule, "bevy-ident");
    assert_eq!(violations[0].text, "bevy_ecs");
    assert_eq!((violations[0].line, violations[0].column), (1, 5));
}

#[test]
fn tree_without_input_is_broken() {
    let (engine, lib) = fixture_tree("empty", &[], "mod engine;\n");
    assert_eq!(
        check_tree(&engine, &lib),
        Err(Broken::NoRustFiles(engine.clone()))
    );

    let missing = engine.join("missing");
    assert_eq!(
        check_tree(&missing, &lib),
        Err(Broken::MissingDir(missing.clone()))
    );
}

#[test]
fn tree_without_declarations_is_broken() {
    let (engine, lib) = fixture_tree("doc_only", &[("mod.rs", "//! docs\n")], "mod engine;\n");
    assert_eq!(check_tree(&engine, &lib), Err(Broken::NoDeclarations));

    let (engine, lib) = fixture_tree(
        "comment_only",
        &[
            ("mod.rs", "// only a comment\n"),
            ("world.rs", "use oxijolt::Vec3;\n"),
        ],
        "mod engine;\n",
    );
    assert_eq!(check_tree(&engine, &lib), Err(Broken::NoDeclarations));
}

#[test]
fn tree_with_unparsable_file_is_broken() {
    let (engine, lib) = fixture_tree("unparsable", &[("mod.rs", "struct {\n")], "mod engine;\n");
    assert!(matches!(
        check_tree(&engine, &lib),
        Err(Broken::Unparsable { .. })
    ));

    let files = [(
        "mod.rs",
        "pub(crate) struct Engine;
",
    )];
    let (engine, lib) = fixture_tree(
        "unparsable_lib",
        &files,
        "mod engine
",
    );
    assert!(matches!(
        check_tree(&engine, &lib),
        Err(Broken::Unparsable { path, .. }) if path == lib
    ));

    fs::remove_file(&lib).expect("fixture lib.rs can be removed");
    assert!(matches!(
        check_tree(&engine, &lib),
        Err(Broken::Unreadable { path, .. }) if path == lib
    ));
}

#[test]
fn macro_before_engine_in_lib_is_a_violation() {
    let files = [("mod.rs", "pub(crate) struct Engine;\n")];
    let (engine, lib) = fixture_tree("macro_order", &files, "macro_rules! m {}\nmod engine;\n");
    let rules: Vec<_> = check_tree(&engine, &lib)
        .expect("fixture tree is judged")
        .into_iter()
        .map(|v| v.rule)
        .collect();
    assert_eq!(rules, ["lib-macro-order"]);

    let (engine, lib) = fixture_tree(
        "macro_use_order",
        &files,
        "#[macro_use]\nextern crate std as s;\nmod engine;\n",
    );
    let rules: Vec<_> = check_tree(&engine, &lib)
        .expect("fixture tree is judged")
        .into_iter()
        .map(|v| v.rule)
        .collect();
    assert_eq!(rules, ["lib-macro-order"]);

    let (engine, lib) = fixture_tree("macro_after", &files, "mod engine;\nmacro_rules! m {}\n");
    assert_eq!(check_tree(&engine, &lib), Ok(Vec::new()));

    let (engine, lib) = fixture_tree("no_engine", &files, "mod other;\n");
    assert_eq!(
        check_tree(&engine, &lib),
        Err(Broken::LibWithoutEngine(lib.clone()))
    );
}
