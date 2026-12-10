# Copyright (c) 2025 Uwe Fechner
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
using SymbolicAWEModels: Settings
toc()

@info "Setting up YAML smoke test..."
let
    set_data_path(ram_air_data_path())
    set = Settings("system.yaml")
    set.physical_model = "ram"
    set.v_wind = 15.51
    set.upwind_dir = -90.0
    set.profile_law = 3
    set.l_tether = 50.0

    @testset "YAML Load Smoke Test" begin
        sys, transforms = load_authoring(
            joinpath(get_data_path(), "ram_air_kite_export.yaml"); set, name="ram")

        toc("YAML loaded after: ")
        @test sys isa SystemDefinition
        @test sys.metadata.name == "ram"

        # Expected quantities from the exported model
        @test length(sys.points) == 46
        @test length(sys.segments) == 46
        @test length(sys.tethers) == 4
        @test length(sys.winches) == 3
        @test length(sys.wings) == 1
        @test length(sys.spanwise_stations) == 4
        @test length(sys.pulleys) == 4
        @test length(transforms) == 1

        # Every reference resolves to an index of its block
        point_idxs = eachindex(sys.points)
        @test all(segment -> all(in(point_idxs), segment.points), sys.segments)
        @test all(tether -> tether.start_point in point_idxs &&
                            tether.end_point in point_idxs, sys.tethers)
        @test all(station -> all(in(point_idxs), station.points), sys.spanwise_stations)

        # Components are found by name
        for name in (:power_winch, :steering_left_winch, :steering_right_winch)
            @test sys.winches[name].name == name
        end
        for name in (:power_left, :power_right, :steering_left, :steering_right)
            @test sys.tethers[name].name == name
        end
        @test sys.points[:power_left_anchor].fixed
        @test sys.points[:steering_right_point_2].name == :steering_right_point_2

        # The stations section the one wing, and the transform turns its body
        @test all(station -> station.wing == 1, sys.spanwise_stations)
        @test transforms[1].body == sys.wings[1].body

        @info "YAML export load smoke test passed."
    end
end
nothing
