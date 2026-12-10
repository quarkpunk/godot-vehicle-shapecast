#include <vehicle/vehicle.hpp>
#include <vehicle/wheel.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/core/class_db.hpp>

using namespace godot;

Vehicle::Vehicle() {
    set_angular_damp(0.5f);
    set_linear_damp(0.1f);

    // default values for dynamic boost
    default_linear_damp  = get_linear_damp();
    default_angular_damp = get_angular_damp();
}

void Vehicle::_ready() {
    // skip editor
    if (Engine::get_singleton()->is_editor_hint()) {
        set_process(false);
        set_physics_process(false);
        return;
    }

    collect_wheels();
}

void Vehicle::_notification(int p_what) {
    if (p_what == NOTIFICATION_CHILD_ORDER_CHANGED) {
        if (!Engine::get_singleton()->is_editor_hint()) {
            collect_wheels();
        }
    }
}

void Vehicle::collect_wheels() {
    wheels.clear();
    const int child_count = get_child_count();
    for (int i = 0; i < child_count; ++i) {
        Wheel* wheel = Object::cast_to<Wheel>(get_child(i));
        if (wheel) {
            wheel->set_vehicle(this);
            wheels.push_back(wheel);
        }
    }
}

void Vehicle::_integrate_forces(PhysicsDirectBodyState3D* state) {
    if (wheels.is_empty()) return;

    const double delta = state->get_step();
    if (delta <= 0.0) return;

    // sub-stepping: divide step by N if it is large
    int steps = 1;
    if (delta > sub_step_threshold && max_substeps > 1) {
        steps = Math::min(max_substeps,
            static_cast<int>(Math::ceil(delta / sub_step_threshold)));
    }
    const double sub_dt = delta / static_cast<double>(steps);

    body_xform   = state->get_transform();
    body_lin_vel = state->get_linear_velocity();
    body_ang_vel = state->get_angular_velocity();

    // steering wheel smoothing
    const float target_steer = Math::deg_to_rad(max_steer_angle_deg) * steer_input;
    current_steer_angle = Math::move_toward(current_steer_angle, target_steer,
        steer_speed * static_cast<float>(delta));

    // apply steering wheel
    for (int i = 0; i < wheels.size(); ++i) {
        if (wheels[i]->get_is_steerable()) {
            wheels[i]->set_steering_angle(current_steer_angle);
        }
    }

    // anti-roll
    // once per step (not per substep, so as not to increase the effect)
    _apply_anti_roll(state);

    // phys apply drive and brakes
    for (int s = 0; s < steps; ++s) {
        _apply_drive_and_brakes(state, sub_dt);
    }

    // stabilization when stopping (damp boost)
    _apply_stability(delta);

    // signal moving
    const bool now_stopped = is_nearly_stopped();
    if (now_stopped && !is_stopped) emit_signal("moving", false);
    else if (!now_stopped && is_stopped) emit_signal("moving", true);
    is_stopped = now_stopped;

    // signal air borne
    const bool now_airborne = get_is_airborne();
    if (now_airborne != is_airborne) {
        emit_signal("airborne", now_airborne);
        is_airborne = now_airborne;
    }
}

void Vehicle::_apply_drive_and_brakes(PhysicsDirectBodyState3D* state, double sub_dt) {
    // assembling driven wheels and their slip for the differential
    int driven_count = 0;
    float sum_abs_slip = 0.0f;

    for (int i = 0; i < wheels.size(); ++i) {
        if (wheels[i]->get_is_driven()) {
            driven_count++;
            sum_abs_slip += Math::abs(wheels[i]->get_last_slip_ratio());
        }
    }

    if (driven_count == 0) {
        driven_count = 1;
    }

    const float total_drive_torque = max_engine_torque * throttle_input;
    const float brake_per_wheel = max_brake_force * brake_input / static_cast<float>(wheels.size());

    for (int i = 0; i < wheels.size(); ++i) {
        Wheel* w = wheels[i];
        float torque_i = 0.0f;

        if (w->get_is_driven() && Math::abs(total_drive_torque) > 1e-4f) {
            if (!use_open_diff) {
                // locked / spool — equally
                torque_i = total_drive_torque / static_cast<float>(driven_count);
            }
            else {
                // open diff with viscous coupling: the more slip a wheel has
                // less torque it experiences (simplified)
                const float slip_i = Math::abs(w->get_last_slip_ratio());
                const float w_i = 1.0f / (1.0f + diff_viscous * slip_i);

                // weight other wheels
                float w_sum = 0.0f;
                for (int j = 0; j < wheels.size(); ++j) {
                    if (wheels[j]->get_is_driven()) {
                        w_sum += 1.0f / (1.0f + diff_viscous *
                            Math::abs(wheels[j]->get_last_slip_ratio()));
                    }
                }
                if (w_sum > 1e-5f) {
                    torque_i = total_drive_torque * (w_i / w_sum);
                }
                else {
                    torque_i = total_drive_torque / static_cast<float>(driven_count);
                }
            }
        }

        w->integrate_forces(state, sub_dt, torque_i, brake_per_wheel);
    }
}

void Vehicle::_apply_anti_roll(PhysicsDirectBodyState3D* state) {
    if (!arb_enabled || wheels.size() < 2) return;

    // search for pairs
    // left/right by local X (the x sign at the wheel position)
    // compare each left wheel with each right wheel, closest in Z
    // assume that the wheels are in pairs (left, right) in a row
    for (int i = 0; i + 1 < wheels.size(); i += 2) {
        Wheel* a = wheels[i];
        Wheel* b = wheels[i + 1];

        const float comp_a = a->get_current_compression();
        const float comp_b = b->get_current_compression();
        const float diff = comp_a - comp_b;

        if (Math::abs(diff) < 1e-4f) continue;

        // sign: the more compressed wheel receives force DOWNWARDS (towards the ground)
        // the less compressed wheel receives force UPWARDS (lifts off), this reduces roll
        // direction: along the contact normal or local up-force of the body
        const Vector3 body_up = state->get_transform().basis.get_column(1).normalized();

        // use "add force upwards to compression, downwards to decompression" option
        const float force = arb_stiffness * diff;

        const Vector3 pos_a = a->get_global_position() - state->get_transform().origin;
        const Vector3 pos_b = b->get_global_position() - state->get_transform().origin;

        state->apply_force(body_up * force, pos_a);
        state->apply_force(body_up * -force, pos_b);
    }
}

void Vehicle::_apply_stability(double delta) {
    if (is_nearly_stopped()) {
        stopped_hold_timer = STOP_HOLD_TIME;
    }

    const bool apply = (stopped_hold_timer > 0.0f);
    if (apply) stopped_hold_timer -= static_cast<float>(delta);

    if (apply && !was_stopped_boosted) {
        set_linear_damp(default_linear_damp  + stability_linear_damp_boost);
        set_angular_damp(default_angular_damp + stability_angular_damp_boost);
        was_stopped_boosted = true;
    }
    else if (!apply && was_stopped_boosted) {
        set_linear_damp(default_linear_damp);
        set_angular_damp(default_angular_damp);
        was_stopped_boosted = false;
    }
}

bool Vehicle::get_is_airborne() {
    if (wheels.is_empty()) return false;
    for (int i = 0; i < wheels.size(); ++i) {
        if (wheels[i]->get_is_grounded()) return false;
    }
    return true;
}

void Vehicle::_bind_methods() {
    ClassDB::bind_method(D_METHOD("set_throttle_input", "value"), &Vehicle::set_throttle_input);
    ClassDB::bind_method(D_METHOD("get_throttle_input"), &Vehicle::get_throttle_input);

    ClassDB::bind_method(D_METHOD("set_brake_input", "value"), &Vehicle::set_brake_input);
    ClassDB::bind_method(D_METHOD("get_brake_input"), &Vehicle::get_brake_input);

    ClassDB::bind_method(D_METHOD("set_steer_input", "value"), &Vehicle::set_steer_input);
    ClassDB::bind_method(D_METHOD("get_steer_input"), &Vehicle::get_steer_input);

    ClassDB::bind_method(D_METHOD("set_steer_speed", "speed"), &Vehicle::set_steer_speed);
    ClassDB::bind_method(D_METHOD("get_steer_speed"), &Vehicle::get_steer_speed);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "steer_speed"), "set_steer_speed", "get_steer_speed");

    ClassDB::bind_method(D_METHOD("set_max_engine_torque", "torque"), &Vehicle::set_max_engine_torque);
    ClassDB::bind_method(D_METHOD("get_max_engine_torque"), &Vehicle::get_max_engine_torque);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_engine_torque"), "set_max_engine_torque", "get_max_engine_torque");

    ClassDB::bind_method(D_METHOD("set_max_brake_force", "force"), &Vehicle::set_max_brake_force);
    ClassDB::bind_method(D_METHOD("get_max_brake_force"), &Vehicle::get_max_brake_force);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_brake_force"), "set_max_brake_force", "get_max_brake_force");

    ClassDB::bind_method(D_METHOD("set_max_steer_angle_deg", "deg"), &Vehicle::set_max_steer_angle_deg);
    ClassDB::bind_method(D_METHOD("get_max_steer_angle_deg"), &Vehicle::get_max_steer_angle_deg);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_steer_angle_deg"), "set_max_steer_angle_deg", "get_max_steer_angle_deg");

    ClassDB::bind_method(D_METHOD("set_use_open_diff", "v"), &Vehicle::set_use_open_diff);
    ClassDB::bind_method(D_METHOD("get_use_open_diff"), &Vehicle::get_use_open_diff);
    ADD_PROPERTY(PropertyInfo(Variant::BOOL, "use_open_diff"), "set_use_open_diff", "get_use_open_diff");

    ClassDB::bind_method(D_METHOD("set_diff_viscous", "v"), &Vehicle::set_diff_viscous);
    ClassDB::bind_method(D_METHOD("get_diff_viscous"), &Vehicle::get_diff_viscous);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "diff_viscous"), "set_diff_viscous", "get_diff_viscous");

    ClassDB::bind_method(D_METHOD("set_arb_enabled", "v"), &Vehicle::set_arb_enabled);
    ClassDB::bind_method(D_METHOD("get_arb_enabled"), &Vehicle::get_arb_enabled);
    ADD_PROPERTY(PropertyInfo(Variant::BOOL, "arb_enabled"), "set_arb_enabled", "get_arb_enabled");

    ClassDB::bind_method(D_METHOD("set_arb_stiffness", "v"), &Vehicle::set_arb_stiffness);
    ClassDB::bind_method(D_METHOD("get_arb_stiffness"), &Vehicle::get_arb_stiffness);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "arb_stiffness"), "set_arb_stiffness", "get_arb_stiffness");

    ClassDB::bind_method(D_METHOD("get_is_airborne"), &Vehicle::get_is_airborne);

    ADD_SIGNAL(MethodInfo("moving",
        PropertyInfo(Variant::BOOL, "value")
    ));
    
    ADD_SIGNAL(MethodInfo("airborne",
        PropertyInfo(Variant::BOOL, "value")
    ));
}