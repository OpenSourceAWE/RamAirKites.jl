# Changelog

## [Unreleased]

### Changed
- BREAKING: RamAirKite runs on SymbolicAWEModels 0.21.1, with KiteUtils 0.15,
  VortexStepMethod 6.3.1 and KiteGeometry 0.8.5, which it depends on directly. A system is
  a KiteGeometry `SystemDefinition`: the factories and `create_sys_struct` return `(sys,
  transforms)`, built with `system_definition` and placed with `place!`, and a model is
  `SymbolicAWEModel(set, sys; transforms)`. Edit the definition before building the model,
  and read and set its values by field after `init!`: `sam.wings[1].heading`,
  `sam.winches[:power_winch].brake = true`; `sam.sys_struct` is gone. The examples load
  the YAML export with `load_authoring`.
- A wing's `course` is 0° towards zenith and +90° to the right as seen from the ground
  station, as its `heading` is. Logs written before keep the old zero, half a turn off.
- BREAKING: `QUATERNION` and `REFINE` are no longer re-exported; the wing is
  `RIGID_DYNAMICS`. `SystemStructure` and `load_sys_struct_from_yaml` are no longer
  re-exported; `SystemDefinition`,
  `load_authoring`, `place!` and
  `segment_stretch_stats` are.
- BREAKING: removed `copy_to_simple!`, `calc_spring_props`, `step_response!` and
  RamAirKite's own `segment_stretch_stats` (SymbolicAWEModels exports one taking the model). The
  factories no longer take `prn`, `unit_stiffness` or `unit_damping`.
- BREAKING: `sim_turn!` and `sim_oscillate!` return only the log, not a tuple, and no longer
  take `lin_model`, as `sim!` in SymbolicAWEModels 0.21 no longer does.
- `data/ram_air_kite/system.yaml` names `vsm_settings.yaml` under `vsm_settings`.
- The tests share the parked-kite setup in `park_definition!` (`test/ram_helpers.jl`).
- BREAKING: Julia 1.13 is required, as SymbolicAWEModels 0.21 requires it; 1.11 and 1.12
  are no longer supported.
- BREAKING: SymbolicAWEModels renames `groups` to `stations` and drops the `WING` and
  `QUASI_STATIC` dynamics types. A wing node is a `BODY_STATIC` point riding the
  wing body, wing membership is carried by its station, and `set.quasi_static` no
  longer selects anything. `WING` is no longer re-exported. The logged aerodynamic
  force is `aero_force_KA`, `SysState` has no `roll`, `pitch` or `yaw`, and
  `sys_struct.total_mass` is gone: each wing reports its own. Examples, tests and
  factory functions updated to match.
- `vsm_settings.yaml` drops the artificial damping keys VortexStepMethod 6 no
  longer reads.
- BREAKING: `plot`, `replay` and `record` on a `SystemStructure` need
  `MakieControlPlots` loaded, not just a Makie backend.
- `data/ram_air_kite/ram_air_kite_export.yaml` drops its `materials` block, its tethers
  name the segments the file lists instead of generating their own, a wing no longer lists
  its `point_idxs`, and its bridle segments carry the `compression_frac` of 0.1
  that `create_ram_sys_struct` builds.
- The wing carries the kite's 0.9 kg itself as `extra_mass` and its 16 points none,
  so its own COM and inertia come from `ram_air_kite_body.obj`. Its body frame is set
  by reference points: y along the outer leading edges, z up to the inner stations,
  the origin between the inner leading edges. The YAML export and the `ram` and
  `4_attach_ram` factories give the same mass and frame; `simple_ram` gives the mass.
- The factories place their bridle points on the sections `obj_to_yaml` writes, by
  leading-edge distance along the span, instead of VortexStepMethod's `le_interp` and
  `te_interp`, which an OBJ wing no longer has. Points move by up to 0.11 m.
- The factory wings take their VSM solver settings from `vsm_settings.yaml`, as the
  YAML model does.
- The wing's airfoil polars are generated from `ram_air_kite_body.obj` and
  cached under `data/ram_air_kite/obj_geometry/`; `ram_air_kite_foil.dat` and
  the bundled `*_polar.csv` are no longer read.
- Reworked the "ram" model bridle: removed the wing-fixed "loose point" so each
  of the 4 stations now uses 4 deforming aerodynamic attachment points
  (previously 3 deforming points plus 1 fixed point).
- Retuned `examples/ram_air_kite.jl` (`AERO_Z_OFFSET`, `POSITION_P`, depower).
- `examples/ram_air_kite.jl` steers with `HEADING_P = 2.5`: the OBJ wing
  tracks the heading setpoint as the old wing did at 0.8.
- `examples/steering_test_ram_air.jl` scales `STEERING_SEQ` by 0.4 instead of
  0.3, so the OBJ wing keeps swinging about the zenith and the turn-rate-law
  fit has samples above `STEERING_LIMIT`.
- Moved bridle/spring property definitions from `SymbolicAWEModels` into
  `src/simulation_utils.jl`.

### Added
- `examples/ram_air_kite.jl` now warns and stops the run gracefully when a VSM
  solve fails mid-simulation, so the logged data can still be plotted.
- `examples/show_bridle.jl`: interactive 3D visualization of the ram-air kite
  bridle (hover + click), wired into `examples/menu.jl`.
- `examples/steering_test_ram_air.jl`: new example exercising steering.
- Support for loading the kite geometry from a YAML export
  (`data/ram_air_kite/ram_air_kite_export.yaml`), used by the examples and
  covered by `test/test-yaml-load.jl`.

