//! SimCraft — finite-element simulation (structural, thermal, electromagnetic, fluid) with a
//! simple desktop UI and an MCP server for AI agents.
pub mod assistant;
pub mod batch;
pub mod bench;
pub mod board_em;
pub mod broadband;
pub mod brep;
pub mod bridge;
pub mod buckling;
pub mod cad;
pub mod cfd;
pub mod cost;
pub mod design;
pub mod drop;
pub mod dynamics;
pub mod eddy;
pub mod vector_mg;
pub mod elastic_mg;
pub mod explore;
pub mod fatigue;
pub mod fdtd;
pub mod fem;
pub mod fields;
pub mod gears;
pub mod geometry;
pub mod kicad;
pub mod gpu;
pub mod gui;
pub mod gyroid;
pub mod help;
pub mod hyper;
pub mod joint;
pub mod lattice;
pub mod limits;
pub mod manufacture;
pub mod material;
pub mod mcp;
pub mod mesh;
pub mod mma;
pub mod motion;
pub mod warp;
pub mod motor;
pub mod multigrid;
pub mod model;
pub mod octree;
pub mod outcome;
pub mod render;
pub mod report;
pub mod profile;
pub mod radiation;
pub mod results;
pub mod session;
pub mod shell;
pub mod skin;
pub mod sparse;
pub mod step;
pub mod strength;
pub mod study;
pub mod surrogate;
pub mod tested;
pub mod topo;
pub mod ui;
pub mod vibration;
pub mod vtk;

/// The user's own folder, on every system.
pub fn home() -> Option<std::path::PathBuf> {
    std::env::home_dir().filter(|h| !h.as_os_str().is_empty())
}
