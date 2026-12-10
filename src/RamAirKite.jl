# Copyright (c) 2025 Bart van de Lint
# SPDX-License-Identifier: MPL-2.0

"""
    RamAirKite

Package for simulation of generic ram-air kites built on SymbolicAWEModels.jl.
Provides the "ram", "simple_ram", "4_attach_ram" and "tether" system definitions and
steering manoeuvres for them.

Unlike V3Kite.jl which uses KCU-specific steering/depower percentages,
RamAirKite uses generic 3-winch torque control.
"""
module RamAirKite

using SymbolicAWEModels
using VortexStepMethod
using KiteUtils
using LinearAlgebra

# Re-export commonly used names from SymbolicAWEModels
export SymbolicAWEModel, SystemDefinition, Logger, SysState
export load_authoring, set_data_path, get_data_path
export init!, next_step!, update_sys_state!, log!, save_log, load_log, place!
export run_value, set_run_value!, segment_stretch_stats
export find_steady_state!, sim_oscillate!
export RIGID_DYNAMICS, PARTICLE_DYNAMICS

include("predefined_structures.jl")
include("simulation.jl")
include("simulation_utils.jl")

# Predefined structure factory exports
export create_ram_sys_struct, create_simple_ram_sys_struct
export create_4_attach_ram_sys_struct, create_tether_sys_struct
export create_sys_struct

# Simulation exports
export ram_air_data_path
export sim_turn!

end # module
