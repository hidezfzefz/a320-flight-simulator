# Airport binary assets

Reserved for future binary airport assets (e.g. terrain tiles, airport
ground textures, taxiway signage models).

Version 1 of the `world` subsystem is fully procedural and data-driven:
airport geometry lives in `data/airports/*.json` and terrain is generated
deterministically in `rust/world/src/terrain.rs`. No binary assets are
required or shipped here.
