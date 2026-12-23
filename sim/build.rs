use std::{env, path::Path};

// Compiles the Brain's real pathfinding, from its repo cloned next to this one. BRAIN_DIR overrides the path
fn main() {
    println!("cargo::rerun-if-env-changed=BRAIN_DIR");
    let brain = env::var("BRAIN_DIR").unwrap_or("../../CDFR2027-PAMIs-CODE-Brain".into());
    let components = Path::new(&brain).join("components");
    let sources = components.join("pathfinding/src");
    assert!(
        sources.join("path.cpp").exists(),
        "no BrainBoard code in {brain}: clone CDFR2027-PAMIs-CODE-Brain next to this repo, or set BRAIN_DIR"
    );

    let includes =
        [sources, components.join("pathfinding/include"), components.join("pami/include")];
    println!("cargo::rerun-if-changed=src/brain.cpp");
    for include in &includes {
        println!("cargo::rerun-if-changed={}", include.display());
    }
    cc::Build::new()
        .cpp(true)
        .std("c++20")
        .includes(&includes)
        .file("src/brain.cpp")
        .compile("brain");
}
