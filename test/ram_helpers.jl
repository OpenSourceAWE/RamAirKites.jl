# Copyright (c) 2025 Bart van de Lint, Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

using LinearAlgebra: Symmetric, eigvals, norm

"""
    section_area(sections)

Canopy area of the strips between neighbouring sections: the mean chord of each pair times
the leading-edge distance in the y-z plane, so the sweep does not add to it.
"""
function section_area(sections)
    sections = sort(sections; by=section -> section.LE_point[2])
    chord(section) = norm(section.TE_point - section.LE_point)
    return sum((chord(sections[i]) + chord(sections[i+1])) / 2 *
               norm(sections[i+1].LE_point[2:3] - sections[i].LE_point[2:3])
               for i in 1:length(sections)-1)
end

"""
    principal_inertia(sys)

The principal moments [kg m²] of the wing body's own inertia in the definition `sys`,
without the points it carries.
"""
principal_inertia(sys) = eigvals(Symmetric(Matrix(sys.bodies[1].extra_inertia_KA)))

"""
    placed_mass(sys)

The mass [kg] placed on the definition `sys`: its bodies' and points' `extra_mass`, without
the tether segments.
"""
placed_mass(sys) = sum(body -> something(body.extra_mass, 0.0), sys.bodies) +
                   sum(point -> something(point.extra_mass, 0.0), sys.points)

"""
    park_definition!(sys, transforms; elevation, aero_z_offset=nothing, depower=0.01)

Set up the "ram" definition `sys` and its `transforms` for a parked flight: the kite at
`elevation` [deg], its VSM panels `aero_z_offset` [m] along the body z-axis where given,
the power winch braked, no body-frame damping of the points, compression stiffness a
hundredth of the tension stiffness, steering tethers `depower` longer than the power tethers
and the station moment pivots at the leading edge, so tether forces do not twist the
stations. Places `sys`.
"""
function park_definition!(sys, transforms; elevation, aero_z_offset=nothing, depower=0.01)
    transforms[1].elevation = deg2rad(elevation)
    if !isnothing(aero_z_offset)
        wing_model = sys.wings[1].model
        sys.wings[1].model = WingModel(; (field => getfield(wing_model, field)
            for field in fieldnames(typeof(wing_model)))..., aero_z_offset)
    end
    sys.winches[:power_winch].brake = 1.0
    for point in sys.points
        point.model isa PointModel && (point.body_frame_damping = 0.0)
    end
    for segment in sys.segments
        segment.compression_frac = 0.01
    end
    sys.tethers[:steering_left].init_stretch_frac = 1.0 + depower
    sys.tethers[:steering_right].init_stretch_frac = 1.0 + depower
    for station in sys.spanwise_stations
        station.moment_frac = 0.0
    end
    return place!(sys, transforms)
end
