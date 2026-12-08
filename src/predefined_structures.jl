# Copyright (c) 2025 Bart van de Lint, Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

"""
Factory functions building the `SystemDefinition` and transforms of the ram-air kite
models.
"""

using SymbolicAWEModels: create_vsm_wing
using SymbolicAWEModels.KiteGeometry: KiteGeometry, MaterialTable, expand_tether!,
    line_segment, wing_origin

# ==================== ROW HELPERS ==================== #

"""
    definition_rows()

Empty rows of a definition being built, with the transform each point is in (`1` or
`nothing`) and the materials its lines are made of.
"""
definition_rows() = (; points=KiteGeometry.Point[],
    point_transforms=Union{Nothing, Int}[], segments=KiteGeometry.Segment[],
    stations=KiteGeometry.SpanwiseStation[], pulleys=KiteGeometry.Pulley[],
    tethers=KiteGeometry.Tether[], materials=MaterialTable())

"""
    push_point!(rows, point, transform=nothing)

Append `point`, in `transform`, to `rows`.
"""
function push_point!(rows, point, transform=nothing)
    push!(rows.points, point)
    push!(rows.point_transforms, transform)
    return rows
end

"""
    find_axis_point(P, l, v=[0,0,1])

Calculate the coordinates of a point `Q` that lies on a line defined by vector `v`
and is at a distance `l` from a given point `P`.
"""
function find_axis_point(P, l, v=[0,0,1])
    l = float(l)
    D = (v ⋅ P)^2 - norm(v)^2 * (norm(P)^2 - l^2)
    D < 0 && error("No real solution: l is too small or parameters invalid")
    t = (v ⋅ P - √D) / norm(v)^2
    return [t * v[1], t * v[2], t * v[3]]
end

"""
    add_tether!(rows, name, set, attach; z, d_pos, diameter)

Append a fixed ground anchor in transform 1, `set.l_tether` from the point named `attach`
along `z`, and a tether of `set.segments` segments of `diameter` [m] from `attach` to it.
Returns the anchor's name.
"""
function add_tether!(rows, name, set::Settings, attach; z=[0,0,1], d_pos=zeros(3),
                     diameter=NaN)
    attach_pos = rows.points[findfirst(point -> point.name == attach, rows.points)].pos_ENU
    anchor = Symbol(name, :_anchor)
    anchor_pos = find_axis_point(attach_pos, set.l_tether, z) .+ d_pos
    push_point!(rows, Point(; name=anchor, fixed=true, pos_ENU=anchor_pos), 1)
    push!(rows.tethers, expand_tether!(rows.points, rows.segments, rows.point_transforms,
        name, attach, anchor, set.segments, set, rows.materials;
        init=(; init_stretched_length=float(set.l_tether)), model=TetherModel(),
        segment_model=SegmentSpring(), diameter))
    return anchor
end

"""
    bridle_kwargs(set) -> NamedTuple

Keyword arguments of a bridle line: `set.bridle_tether_diameter`, at a hundredth of the
standard tether stiffness.
"""
function bridle_kwargs(set::Settings)
    diameter = 0.001 * set.bridle_tether_diameter
    return (; diameter, unit_stiffness=set.e_tether * (diameter / 2)^2 * π * 0.01)
end

"""
    wing_frame_refs(points)

Body-frame references of the wing in the 4-station bridle factories: y from the -y outer
leading-edge point to the +y one, z from the middle of the outer leading edges to the
point on the inner chords at their x, so the frame keeps the CAD axes, and the origin
between the inner leading edges.
"""
function wing_frame_refs(points)
    tip_x = points[1].pos_ENU[1]
    inner_x = (points[5].pos_ENU[1], points[6].pos_ENU[1])
    weight = (tip_x - inner_x[1]) / (inner_x[2] - inner_x[1])
    return (;
        y_ref_points=[22, 1],
        z_ref_points=[[Any[1, 0.5], Any[22, 0.5]],
                      [Any[5, (1 - weight) / 2], Any[18, (1 - weight) / 2],
                       Any[6, weight / 2], Any[19, weight / 2]]],
        origin_idx=[Any[5, 0.5], Any[18, 0.5]])
end

"""
    wing_surface_pos(vsm_wing, span_frac, chord_frac)

Position in the CAD frame at `span_frac` along the span and `chord_frac` along the chord
of `vsm_wing`, interpolated linearly between its unrefined sections. `span_frac` runs
from -1 at the +y tip to 1 at the -y tip and measures leading-edge distance in the y-z
plane, so the sweep does not shift it.
"""
function wing_surface_pos(vsm_wing, span_frac, chord_frac)
    sections = sort(vsm_wing.unrefined_sections; by=section -> -section.LE_point[2])
    span_dist = cumsum([0.0; [norm(sections[i+1].LE_point[2:3] - sections[i].LE_point[2:3])
                              for i in 1:length(sections)-1]])
    section_fracs = 2 .* span_dist ./ span_dist[end] .- 1
    i = clamp(searchsortedlast(section_fracs, span_frac), 1, length(sections) - 1)
    weight = (span_frac - section_fracs[i]) / (section_fracs[i+1] - section_fracs[i])
    le_pos = (1 - weight) * sections[i].LE_point + weight * sections[i+1].LE_point
    te_pos = (1 - weight) * sections[i].TE_point + weight * sections[i+1].TE_point
    return le_pos + chord_frac * (te_pos - le_pos)
end

"""
    vsm_wing(set)

The VSM wing of `set`, built with the `vsm_settings.yaml` of the data path.
"""
function vsm_wing(set::Settings)
    vsm_set_path = joinpath(get_data_path(), "vsm_settings.yaml")
    vsm_set = VortexStepMethod.VSMSettings(vsm_set_path; data_prefix=false)
    return create_vsm_wing(set, vsm_set; prn=false)
end

"""
    station_point!(rows, name, pos)

Append the point `name` at `pos`, fixed in the wing's body.
"""
station_point!(rows, name, pos) = push_point!(rows, Point(; name, pos_ENU=pos, body=:wing))

"""
    add_station!(rows, points, moment_frac)

Append a dynamic spanwise station of the wing through the point indices `points`.
"""
function add_station!(rows, points, moment_frac)
    push!(rows.stations, SpanwiseStation(; name=Symbol(length(rows.stations) + 1),
        wing=:wing, points, model=StationModel(; type="DYNAMIC", moment_frac)))
    return rows
end

"""
    add_bridle!(rows, wing, set, bridle_top, span_fracs, moment_frac, z)

Append one side of the 4-station bridle: two stations of four wing points at `span_fracs`,
nine bridle points below `bridle_top` along `-z`, their lines and two pulleys. Returns the
names of its power and steering attachment points.
"""
function add_bridle!(rows, wing, set::Settings, bridle_top, span_fracs, moment_frac, z)
    i_pnt = length(rows.points)
    i_seg = length(rows.segments)
    for (i, span_frac) in enumerate(span_fracs),
        (j, chord_frac) in enumerate(set.bridle_fracs)
        pos = wing_surface_pos(wing, span_frac, chord_frac)
        station_point!(rows, Symbol(i_pnt + 4(i - 1) + j), pos)
    end
    add_station!(rows, collect(i_pnt .+ (1:4)), moment_frac)
    add_station!(rows, collect(i_pnt .+ (5:8)), moment_frac)

    bridle_pos = [bridle_top[1], bridle_top[2], bridle_top[3], bridle_top[4],
                  bridle_top[2] - 1z, bridle_top[1] - 2z, bridle_top[3] - 2z,
                  bridle_top[1] - 4z, bridle_top[3] - 4z]
    for (k, pos) in enumerate(bridle_pos)
        push_point!(rows, Point(; name=Symbol(i_pnt + 8 + k), pos_ENU=pos,
            model=PointModel(; body_frame_damping=1.0, world_frame_damping=0.0)), 1)
    end

    lines = [(1, 9, 0.0), (2, 10, 0.0), (3, 11, 0.0), (4, 12, 0.0),
             (5, 9, 0.0), (6, 10, 0.0), (7, 11, 0.0), (8, 12, 0.0),
             (9, 14, 2.0), (10, 13, 1.0), (11, 15, 2.0), (12, 17, 4.0), (13, 14, 1.0),
             (13, 15, 1.0), (14, 16, 2.0), (15, 16, 2.0), (15, 17, 2.0)]
    for (k, (i, j, rest_length)) in enumerate(lines)
        push!(rows.segments, line_segment(Symbol(i_seg + k), (i_pnt + i, i_pnt + j), set,
            rows.materials; rest_length, model=SegmentSpring(), bridle_kwargs(set)...))
    end
    for (i, j) in ((13, 14), (16, 17))
        push!(rows.pulleys, Pulley(; name=Symbol(length(rows.pulleys) + 1),
            segments=(i_seg + i, i_seg + j), model=PulleyModel(; type="DYNAMIC")))
    end
    return Symbol(i_pnt + 16), Symbol(i_pnt + 17)
end

"""
    wing_definition(name, set, rows; winches, wing_model)

The `SystemDefinition` `name` of `rows` and `winches`, with one rigid wing of `wing_model`
on a body carrying `set.mass`.
"""
function wing_definition(name, set::Settings, rows; winches, wing_model)
    wing = KiteGeometry.Wing(; name=:wing, pos_ENU=zeros(3), body=:wing, model=wing_model)
    body = Body(; name=:wing, pos_ENU=zeros(3), extra_mass=float(set.mass))
    return system_definition(name, set; rows.points, rows.segments, rows.materials,
        spanwise_stations=rows.stations, rows.pulleys, rows.tethers, winches,
        wings=[wing], bodies=[body])
end

"""
    placed(sys, set, rows, base_point; rot_point, body)

`sys` placed by its one transform, which moves the points `rows` puts in transform 1 and
the body `body` to `set`'s elevation, azimuth and heading about the point `base_point` at
the origin, turning `rot_point`. Returns `(sys, transforms)`.
"""
function placed(sys, set::Settings, rows, base_point; rot_point, body)
    transforms = [Transform(; name=:main, elevation=deg2rad(set.elevation),
        azimuth=deg2rad(set.azimuth), heading=deg2rad(set.heading), base_pos=zeros(3),
        base_point=findfirst(point -> point.name == base_point, sys.points), rot_point,
        body, points=findall(==(1), rows.point_transforms),
        bodies=isnothing(body) ? Int[] : [body])]
    place!(sys, transforms)
    return sys, transforms
end

# ==================== MODEL FACTORY FUNCTIONS ==================== #

"""
    bridle_sys_struct(name, set; moment_frac, d_winch_pos)

The definition and transforms of a ram-air kite with the 4-station pulley bridle, its
stations' moment pivot at `moment_frac` of the chord and its steering winches offset by
`d_winch_pos`.
"""
function bridle_sys_struct(name, set::Settings; moment_frac, d_winch_pos)
    wing = vsm_wing(set)
    rows = definition_rows()
    z = wing.R_cad_body[:, 3]
    top_left = set.top_bridle_points
    top_right = [point .* [1, -1, 1] for point in top_left]
    power_left, steering_left =
        add_bridle!(rows, wing, set, top_left, (-3/4, -1/4), moment_frac, z)
    power_right, steering_right =
        add_bridle!(rows, wing, set, top_right, (1/4, 3/4), moment_frac, z)

    power = 0.001 * set.power_tether_diameter
    steering = 0.001 * set.steering_tether_diameter
    power_anchor = add_tether!(rows, :power_left, set, power_left; z, diameter=power)
    add_tether!(rows, :power_right, set, power_right; z, diameter=power)
    steering_left_anchor = add_tether!(rows, :steering_left, set, steering_left;
                                       z, d_pos=d_winch_pos[1], diameter=steering)
    steering_right_anchor = add_tether!(rows, :steering_right, set, steering_right;
                                        z, d_pos=d_winch_pos[2], diameter=steering)
    winches = [
        Winch(; name=:power_winch, tethers=[:power_left, :power_right],
              winch_point=power_anchor)
        Winch(; name=:steering_left_winch, tethers=[:steering_left],
              winch_point=steering_left_anchor)
        Winch(; name=:steering_right_winch, tethers=[:steering_right],
              winch_point=steering_right_anchor)
    ]
    wing_model = WingModel(; dynamics_type="RIGID_DYNAMICS",
                           wing_frame_refs(rows.points)...)
    sys = wing_definition(name, set, rows; winches, wing_model)
    return placed(sys, set, rows, steering_right_anchor; rot_point=wing_origin(sys, 1),
                  body=1)
end

"""
    create_ram_sys_struct(set::Settings; d_winch_pos)

The `SystemDefinition` and transforms of the primary "ram" model, with a
stability-enhancing bridle: 4 deformable stations of 4 points each, a pulley bridle,
4 tethers and 3 winches.

# Keywords
- `d_winch_pos`: Steering winch position offsets [m]. Default `[zeros(3), zeros(3)]`.
"""
create_ram_sys_struct(set::Settings; d_winch_pos=[zeros(3), zeros(3)]) =
    bridle_sys_struct("ram", set; moment_frac=0.25, d_winch_pos)

"""
    create_4_attach_ram_sys_struct(set::Settings)

The `SystemDefinition` and transforms of a ram-air kite with a 4-point attachment bridle:
as [`create_ram_sys_struct`](@ref), with the stations' moment pivot at the second bridle
fraction.
"""
create_4_attach_ram_sys_struct(set::Settings) = bridle_sys_struct("4_attach_ram", set;
    moment_frac=set.bridle_fracs[2], d_winch_pos=[zeros(3), zeros(3)])

"""
    create_simple_ram_sys_struct(set::Settings)

The `SystemDefinition` and transforms of a ram-air kite without a bridle: each of its
4 tethers is a single segment from the wing to the ground. Sets `set.segments` to 1.
"""
function create_simple_ram_sys_struct(set::Settings)
    set.segments = 1
    wing = vsm_wing(set)
    span_fracs = [-1/2, 1/2]
    top_left = set.top_bridle_points
    top_right = [point .* [1, -1, 1] for point in top_left]
    ground = [0, 0, -float(set.l_tether)]

    rows = definition_rows()
    station_point!(rows, Symbol(1), top_left[2])
    station_point!(rows, Symbol(2), top_right[2])
    station_point!(rows, Symbol(3),
                   wing_surface_pos(wing, span_fracs[1], set.bridle_fracs[4]))
    station_point!(rows, Symbol(4),
                   wing_surface_pos(wing, span_fracs[2], set.bridle_fracs[4]))
    for i in 5:8
        push_point!(rows, Point(; name=Symbol(i), pos_ENU=ground, fixed=true), 1)
    end
    station_point!(rows, Symbol(9),
                   wing_surface_pos(wing, span_fracs[1], set.bridle_fracs[1]))
    station_point!(rows, Symbol(10),
                   wing_surface_pos(wing, span_fracs[2], set.bridle_fracs[1]))
    add_station!(rows, [9, 3], 0.25)
    add_station!(rows, [10, 4], 0.25)

    diameters = 0.001 .* [set.power_tether_diameter, set.power_tether_diameter,
                          set.steering_tether_diameter, set.steering_tether_diameter]
    for (i, diameter) in enumerate(diameters)
        push!(rows.segments, line_segment(Symbol(i), (i, i + 4), set, rows.materials;
                                          model=SegmentSpring(), diameter))
        push!(rows.tethers, Tether(; name=Symbol(i), segments=[i],
                                   init_stretched_length=float(set.l_tether)))
    end
    winches = [
        Winch(; name=Symbol(1), tethers=[1, 2], winch_point=5)
        Winch(; name=Symbol(2), tethers=[3], winch_point=7)
        Winch(; name=Symbol(3), tethers=[4], winch_point=8)
    ]
    sys = wing_definition("simple_ram", set, rows; winches,
                          wing_model=WingModel(; dynamics_type="RIGID_DYNAMICS"))
    return placed(sys, set, rows, Symbol(5); rot_point=nothing, body=1)
end

"""
    create_tether_sys_struct(set::Settings)

The `SystemDefinition` and transforms of 4 tethers without a kite, for testing tether
dynamics: each runs from a point held on its sphere to a fixed anchor.
"""
function create_tether_sys_struct(set::Settings)
    rows = definition_rows()
    for name in (:power_left, :power_right, :steering_left, :steering_right)
        push_point!(rows, Point(; name, pos_ENU=zeros(3),
                                model=PointModel(; fix_sphere=true)), 1)
    end
    power = 0.001 * set.power_tether_diameter
    steering = 0.001 * set.steering_tether_diameter
    power_anchor = add_tether!(rows, :power_left, set, :power_left; diameter=power)
    add_tether!(rows, :power_right, set, :power_right; diameter=power)
    steering_left_anchor = add_tether!(rows, :steering_left, set, :steering_left;
                                       diameter=steering)
    steering_right_anchor = add_tether!(rows, :steering_right, set, :steering_right;
                                        diameter=steering)
    winches = [
        Winch(; name=:power_winch, tethers=[:power_left, :power_right],
              winch_point=power_anchor, model=WinchModel(; brake=1.0))
        Winch(; name=:steering_left_winch, tethers=[:steering_left],
              winch_point=steering_left_anchor, model=WinchModel(; brake=1.0))
        Winch(; name=:steering_right_winch, tethers=[:steering_right],
              winch_point=steering_right_anchor, model=WinchModel(; brake=1.0))
    ]
    sys = system_definition("tether", set; rows.points, rows.segments, rows.materials,
                            rows.tethers, winches)
    return placed(sys, set, rows, steering_right_anchor; rot_point=[1 => 1.0], body=nothing)
end

"""
    create_sys_struct(set::Settings; kwargs...)

The `(SystemDefinition, transforms)` of the model `set.physical_model` names: "ram",
"simple_ram", "4_attach_ram" or "tether". `kwargs` go to its factory.
"""
function create_sys_struct(set::Settings; kwargs...)
    model = set.physical_model
    if model == "ram"
        return create_ram_sys_struct(set; kwargs...)
    elseif model == "simple_ram"
        return create_simple_ram_sys_struct(set; kwargs...)
    elseif model == "4_attach_ram"
        return create_4_attach_ram_sys_struct(set; kwargs...)
    elseif model == "tether"
        return create_tether_sys_struct(set; kwargs...)
    else
        error("Unknown physical_model: \"$model\". " *
              "Supported: \"ram\", \"simple_ram\", \"4_attach_ram\", \"tether\"")
    end
end
