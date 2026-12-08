# Copyright (c) 2025 Bart van de Lint, Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

using Pkg
if Base.active_project() != joinpath(@__DIR__, "Project.toml")
    Pkg.activate(joinpath(@__DIR__))
end
Pkg.instantiate()

using Timers
tic()
@info "Loading packages..."
using Test
using RamAirKite
using SymbolicAWEModels
using VortexStepMethod
using LinearAlgebra
include("ram_helpers.jl")
toc()

PHYSICAL_MODEL = "ram"      # Options: "ram", "simple_ram", "4_attach_ram"
SIM_TIME = 10.0             # Total simulation time [s]
DT = 0.05                   # Time step [s]
V_WIND = 12.51              # Wind speed [m/s]
UPWIND_DIR = -90.0          # Upwind direction [deg]
TETHER_LENGTH = 50.0        # Tether length [m]
ELEVATION = 74.0            # Initial elevation angle [deg]
AERO_Z_OFFSET = 1.0         # Body-frame z-offset for VSM panels [m]
PROFILE_LAW = 3             # Wind profile law (3 = EXPLOG)
REMAKE_CACHE = false         # If true, force rebuild of compiled model cache
MAX_STEERING = 2.0          # Steering torque limit [Nm]

@info "Creating ram air kite model..."
set_data_path(ram_air_data_path())
set::Settings = Settings("system.yaml")
set.physical_model = PHYSICAL_MODEL
set.v_wind = V_WIND
set.upwind_dir = UPWIND_DIR
set.profile_law = PROFILE_LAW
set.l_tether = TETHER_LENGTH

@testset "Initial equilibrium" begin
    # 1. system definition
    sys, transforms = create_sys_struct(set::Settings)
    toc("System definition created after: ")
    @test sys isa SystemDefinition
    @test length(sys.points) == 46
    @test length(sys.segments) == 46
    @test length(sys.tethers) == 4
    @test all(t -> t.init_stretched_length ≈ TETHER_LENGTH, sys.tethers)
    @test length(sys.winches) == 3
    @test length(sys.wings) == 1
    @test placed_mass(sys) ≈ set.mass
    @test rad2deg(transforms[1].elevation) ≈ set.elevation

    park_definition!(sys, transforms; elevation=ELEVATION, aero_z_offset=AERO_Z_OFFSET)

    # 2. model
    sam = SymbolicAWEModel(set, sys; transforms)
    @test sam.aero[1] isa AbstractVSMAero
    vsm_wing = sam.aero[1].vsm_wing
    @test section_area(vsm_wing.unrefined_sections) ≈ 4.76 atol=0.01
    @test vsm_wing.span ≈ 3.29 atol=0.01
    toc("Model created after: ")
    # 3. init
    init!(sam; remake=REMAKE_CACHE)
    toc("Model initialized after: ")

    # After init!, find the aerodynamic steady state
    find_steady_state!(sam; dt=0.05, vsm_interval=0)
    toc("Steady state found after: ")

    # Extra stabilization: free steps to dissipate DAE constraint forces
    @info "Stabilizing for 2 seconds..."
    for _ in 1:40
        next_step!(sam; dt=0.05)
    end
    toc("Stabilization done after: ")

    # Angle of attack — using the geometric formula from update_sys_state!
    # (atan of apparent wind in body frame), without the twist correction
    # that wing.aoa includes. This matches the SysLog AoA used in plotting.
    va_b = run_value(sam, :wings, 1, :va_b)
    aoa_rad = atan(va_b[3], va_b[1])
    aoa_deg = rad2deg(aoa_rad)
    @debug "Angle of attack (geometric): $(round(aoa_deg; digits=2))°"
    @test 2 < aoa_deg < 15

    # The kite should have settled: wing acceleration is very low at equilibrium.
    acc_norm = norm(run_value(sam, :wings, 1, :acc_w))
    @info "Wing acceleration magnitude: $(round(acc_norm; digits=4)) m/s²"
    @test acc_norm < 5.0
end
nothing
