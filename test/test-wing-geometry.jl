# Copyright (c) 2025 Bart van de Lint, Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

using Pkg
if Base.active_project() != joinpath(@__DIR__, "Project.toml")
    Pkg.activate(joinpath(@__DIR__))
end
Pkg.instantiate()

using Test
using LinearAlgebra
using RamAirKite
using SymbolicAWEModels
using SymbolicAWEModels: Settings
using RamAirKite.KiteGeometry: Pose, turned_position

include("ram_helpers.jl")

let
    set_data_path(ram_air_data_path())
    set = Settings("system.yaml")
    set.physical_model = "ram"
    yaml_path = joinpath(get_data_path(), "ram_air_kite_export.yaml")

    @testset "Wing geometry" begin
        sys, transforms = load_authoring(yaml_path; set, name="ram")
        vsm_wing = SymbolicAWEModel(set, sys; transforms).aero[1].vsm_wing

        # the 41 sections obj_to_yaml writes for the 40 panels
        @test length(vsm_wing.unrefined_sections) == 41
        @test section_area(vsm_wing.unrefined_sections) ≈ 4.76 atol=0.01
        @test vsm_wing.span ≈ 3.29 atol=0.01
    end

    @testset "YAML and factory wing mass" begin
        yaml_sys, yaml_transforms = load_authoring(yaml_path; set, name="ram")
        factory_sys, factory_transforms = create_sys_struct(set)
        yaml_sam = SymbolicAWEModel(set, yaml_sys; transforms=yaml_transforms)
        factory_sam = SymbolicAWEModel(set, factory_sys; transforms=factory_transforms)
        com_offset(sam) = run_value(sam, :bodies, 1, :extra_com_offset_b)

        @test yaml_sys.bodies[1].extra_mass ≈ set.mass
        @test factory_sys.bodies[1].extra_mass ≈ yaml_sys.bodies[1].extra_mass
        @test norm(com_offset(yaml_sam)) > 0
        # the factory places its origin points on the VSM sections, 3.4 cm from the exported
        # ones, 1.3 cm of it vertical
        @test com_offset(factory_sam) ≈ com_offset(yaml_sam) atol=0.015
        # the canopy mesh spreads the wing's mass over a span of 3.3 m
        @test all(>(0.05), principal_inertia(yaml_sys))
        @test principal_inertia(factory_sys) ≈ principal_inertia(yaml_sys) atol=1e-6
    end

    @testset "Each factory places its kite at the settings' elevation and azimuth" begin
        for model in ("ram", "simple_ram", "4_attach_ram", "tether")
            set.physical_model = model
            sys, (transform,) = create_sys_struct(set)
            kite = turned_position(Pose(sys), transform) -
                   sys.points[transform.base_point].pos_ENU
            @test atand(kite[3], norm(kite[1:2])) ≈ set.elevation atol=1e-6
            @test atand(kite[2], kite[1]) ≈ set.azimuth atol=1e-6
        end
        set.physical_model = "ram"
    end
end
nothing
