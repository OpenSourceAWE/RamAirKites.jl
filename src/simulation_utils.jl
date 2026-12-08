# Copyright (c) 2025 Bart van de Lint
# SPDX-License-Identifier: MPL-2.0

"""
Steering manoeuvres of a three-winch ram-air kite.
"""

"""
    sim_turn!(sam; dt, total_time, steering_time, steering_magnitude, vsm_interval, prn,
              lin_model, y_op, torque_damp)

Run a turning maneuver simulation.

Applies a one-sided steering torque for `steering_time` seconds, then releases.

# Arguments
- `sam::SymbolicAWEModel`: Initialized AWE model.

# Keywords
- `dt`: Time step [s]. Default `1/sam.set.sample_freq`.
- `total_time`: Simulation duration [s]. Default 10.0.
- `steering_time`: Duration of the steering impulse [s]. Default 2.0.
- `steering_magnitude`: Torque magnitude [N·m]. Default 10.0.
- `vsm_interval`: Steps between VSM updates. Default 3.
- `prn`: Print performance summary. Default false.
- `lin_model`: Optional `StateSpace` for linear comparison.
- `y_op`: Operating point output vector, required with `lin_model`.
- `torque_damp`: Torque damping coefficient. Default 0.9.

# Returns
- `(SysLog, Nothing)` or `(SysLog, SysLog)` when `lin_model` is provided.
"""
function sim_turn!(
    sam::SymbolicAWEModel;
    dt=1/sam.set.sample_freq,
    total_time=10.0,
    steering_time=2.0,
    steering_magnitude=10.0,
    vsm_interval=3,
    prn=false,
    lin_model=nothing,
    y_op=nothing,
    torque_damp=0.9
)
    steps = Int(round(total_time / dt))
    steering_steps = Int(round(steering_time / dt))
    num_winches = length(sam.definition.winches)
    @assert num_winches == 3 "sim_turn! requires exactly 3 winches, got $num_winches"
    set_values = zeros(Float64, steps, num_winches)

    for step in 1:steps
        if step <= steering_steps
            set_values[step, :] = [0.0, steering_magnitude, -steering_magnitude]
        end
    end

    return sim!(sam, set_values; dt, total_time, vsm_interval, prn, lin_model, y_op,
                torque_damp)
end

"""
    sim_oscillate!(sam; dt, total_time, vsm_interval, steering_freq, steering_magnitude,
                   bias, prn, lin_model, y_op, torque_damp)

Run a simulation with sinusoidal steering oscillation.

Applies alternating left/right steering torque following a sine wave at
`steering_freq` Hz, with an optional steady `bias` torque.

# Arguments
- `sam::SymbolicAWEModel`: Initialized AWE model.

# Keywords
- `dt`: Time step [s]. Default `1/sam.set.sample_freq`.
- `total_time`: Simulation duration [s]. Default 10.0.
- `vsm_interval`: Steps between VSM updates. Default 3.
- `steering_freq`: Steering oscillation frequency [Hz]. Default 0.5.
- `steering_magnitude`: Peak steering torque magnitude [N·m]. Default 1.0.
- `bias`: Constant torque bias added to the steering [N·m]. Default 0.0.
- `prn`: Print performance summary. Default false.
- `lin_model`: Optional `StateSpace` for linear comparison.
- `y_op`: Operating point output vector, required with `lin_model`.
- `torque_damp`: Torque damping coefficient. Default 0.9.

# Returns
- `(SysLog, Nothing)` or `(SysLog, SysLog)` when `lin_model` is provided.
"""
function sim_oscillate!(
    sam::SymbolicAWEModel;
    dt=1/sam.set.sample_freq,
    total_time=10.0,
    vsm_interval=3,
    steering_freq=0.5,
    steering_magnitude=1.0,
    bias=0.0,
    prn=false,
    lin_model=nothing,
    y_op=nothing,
    torque_damp=0.9
)
    steps = Int(round(total_time / dt))
    num_winches = length(sam.definition.winches)
    @assert num_winches == 3 "sim_oscillate! requires exactly 3 winches, got $num_winches"
    set_values = zeros(Float64, steps, num_winches)

    for step in 1:steps
        t = step * dt
        steering = steering_magnitude * sin(2π * steering_freq * t) + bias
        set_values[step, :] = [0.0, steering, -steering]
    end

    return sim!(sam, set_values; dt, total_time, vsm_interval, prn, lin_model, y_op,
                torque_damp)
end
