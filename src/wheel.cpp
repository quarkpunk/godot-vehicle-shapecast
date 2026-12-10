#include <vehicle/wheel.hpp>
#include <vehicle/vehicle.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/time.hpp>
#include <godot_cpp/classes/convex_polygon_shape3d.hpp>
#include <godot_cpp/classes/physics_direct_space_state3d.hpp>
#include <godot_cpp/classes/physics_ray_query_parameters3d.hpp>
#include <godot_cpp/classes/world3d.hpp>

using namespace godot;

Wheel::Wheel() {
    set_enabled(true);
    set_max_results(8);
}

void Wheel::_ready() {
    if (Engine::get_singleton()->is_editor_hint()) {
        set_process(false);
        set_physics_process(false);
        return;
    }

    set_enabled(true);

    if (wheel_mesh) {
        wheel_mesh_basis = wheel_mesh->get_transform().basis;
    }

    // build wheel geometry
    _update_shape_geometry();

    if (vehicle) {
        add_exception(vehicle);
    }
}

void Wheel::set_wheel_segments(int value) {
    wheel_segments = Math::max(3, value);
    _update_shape_geometry();
}

void Wheel::set_wheel_radius(float p_radius) {
    wheel_radius = Math::max(0.05f, p_radius);
    _update_shape_geometry();
}

void Wheel::set_wheel_width(float p_width) {
    wheel_width = Math::max(0.05f, p_width);
    _update_shape_geometry();
}

void Wheel::set_suspension_length(float p_length) {
    suspension_length = Math::max(0.05f, p_length);
    set_target_position(Vector3(0.0f, -(suspension_length + shapecast_offset), 0.0f));
}

void Wheel::set_steering_angle(float p_angle_rad) {
    if (!is_steerable) return;

    steering_angle = p_angle_rad;
    Vector3 rot = get_rotation();
    rot.y = steering_angle;
    set_rotation(rot);
}

void Wheel::_update_shape_geometry() {
    Ref<ConvexPolygonShape3D> poly = get_shape();
    if (poly.is_null()) {
        poly.instantiate();
        set_shape(poly);
    }

    PackedVector3Array points;
    points.resize(wheel_segments * 2);

    float half_width = wheel_width * 0.5f;
    for (int i = 0; i < wheel_segments; ++i) {
        // move the geometry up by shapecast_offset to start casting from inside the body
        const float angle = (Math::TAU * i) / static_cast<float>(wheel_segments);
        const float y = Math::cos(angle) * wheel_radius;
        const float z = Math::sin(angle) * wheel_radius;
        points.set(i, Vector3(-half_width, y + shapecast_offset, z));
        points.set(i + wheel_segments, Vector3(half_width, y + shapecast_offset, z));
    }

    poly->set_points(points);
    set_target_position(Vector3(0.0f, -(suspension_length + shapecast_offset), 0.0f));
}

// pacejka magic formula
float Wheel::_pacejka(float slip, float B, float C, float D, float E) const {
    if (D <= 0.0f || Math::abs(slip) < 1e-6f) return 0.0f;
    const float Bx = B * slip;
    return D * Math::sin(C * Math::atan(Bx - E * (Bx - Math::atan(Bx))));
}

// top-down safety raycast if the wheel falls under the terrain or gets stuck in a wall
// the beam finds the surface and returns the wheel to the top
bool Wheel::_raycast_height(Vector3 &out_ground_point, Vector3 &out_ground_normal) {
    PhysicsDirectSpaceState3D *space = get_world_3d()->get_direct_space_state();
    if (!space) {
        return false;
    }

    const Transform3D xform = get_global_transform();
    const Vector3 up_dir = xform.basis.get_column(1).normalized();
    const Vector3 anchor = xform.origin;

    // hit the beam well above the attachment point (from inside the body) to the bottom point of the wheel
    Vector3 ray_start = anchor + up_dir * (wheel_radius + 0.5f);
    Vector3 ray_end = anchor - up_dir * (suspension_length + wheel_radius);

    Ref<PhysicsRayQueryParameters3D> params = PhysicsRayQueryParameters3D::create(
        ray_start, ray_end, get_collision_mask(),
        { vehicle->get_rid() }
    );

    Dictionary hit = space->intersect_ray(params);
    if (hit.is_empty()) {
        return false;
    }

    Vector3 hit_pos = hit["position"];
    Vector3 hit_norm = hit["normal"];

    // check if the surface is actually higher than the bottom of the completely broken wheel
    float dist_from_anchor = (anchor - hit_pos).dot(up_dir);
    if (dist_from_anchor < (suspension_length + wheel_radius)) {
        out_ground_point = hit_pos;
        out_ground_normal = hit_norm;
        return true;
    }

    return false;
}

void Wheel::integrate_forces(PhysicsDirectBodyState3D* state, double sub_dt, float drive_torque, float brake_force) {
    if (!vehicle || sub_dt <= 0.0) return;

    const float d = static_cast<float>(sub_dt);
    const float max_slope_rad = Math::deg_to_rad(max_slope_angle_deg);
    const int wheel_count = Math::max(1, vehicle->get_wheel_count());
    const float vehicle_mass = vehicle->get_mass();
    const float mass_per_wheel = vehicle_mass / static_cast<float>(wheel_count);

    const Transform3D wheel_xform = get_global_transform();
    const Vector3 wheel_up = wheel_xform.basis.get_column(1).normalized();
    const Vector3 wheel_right = wheel_xform.basis.get_column(0).normalized();
    const Vector3 wheel_forward = -wheel_xform.basis.get_column(2).normalized();
    const Vector3 anchor_pos = wheel_xform.origin;

    // update shapecast
    force_shapecast_update();

    const bool colliding = is_colliding();
    const int hit_count = colliding ? get_collision_count() : 0;

    // Separate contacts into
    // SUPPORT (ground/rocks)
    // WALLS (vertical obstacles)
    Vector3 ground_normal(0, 0, 0);
    Vector3 ground_point(0, 0, 0);
    Vector3 wall_normal(0, 0, 0);
    Vector3 wall_point(0, 0, 0);
    int ground_hits = 0;
    int wall_hits = 0;

    for (int i = 0; i < hit_count; ++i) {
        const Vector3 n = get_collision_normal(i);
        const Vector3 p = get_collision_point(i);
        const float slope = Math::acos(Math::clamp(n.dot(Vector3::UP), -1.0f, 1.0f));

        if (slope <= max_slope_rad) {
            ground_normal += n;
            ground_point  += p;
            ground_hits++;
        }
        else {
            wall_normal += n;
            wall_point  += p;
            wall_hits++;
        }
    }

    // 1. collision with a wall
    // even if we stand on the ground
    if (wall_hits > 0) {
        wall_normal = (wall_normal / static_cast<float>(wall_hits)).normalized();
        wall_point /= static_cast<float>(wall_hits);

        Vector3 push_dir = wall_normal;
        push_dir.y = 0.0f;
        if (push_dir.length_squared() > 0.0001f) {
            push_dir.normalize();
            
            // contact positions
            const Vector3 wall_offset = wall_point - state->get_transform().origin;
            const Vector3 point_vel = state->get_linear_velocity() +
                state->get_angular_velocity().cross(wall_offset);
            
            // entry speed into the wall
            const float vel_into_wall = -point_vel.dot(push_dir);

            // harshly reduce the speed directed towards the wall (bumper effect)
            if (vel_into_wall > 0.0f) {
                float stop_force = (mass_per_wheel * vel_into_wall) / d;
                stop_force = Math::min(stop_force, vehicle_mass * 30.0f);
                state->apply_force(push_dir * stop_force, wall_offset);
            }

            // constant pushing if the wheel is already pressed into the wall (anti-penetration)
            const Vector3 current_wheel_center = anchor_pos - wheel_up * (suspension_length * (1.0f - current_compression));
            const float dist_to_wall = (current_wheel_center - wall_point).dot(push_dir);
            const float penetration = wheel_radius - dist_to_wall;

            // soft progressive expulsion (like an elastic air chamber)
            if (penetration > 0.0f) {
                float depen_force = penetration * spring_stiffness * 0.45f;
                depen_force = Math::min(depen_force, vehicle_mass * 15.0f);
                state->apply_force(push_dir * depen_force, wall_offset);
            }
            
            // tread effect: if wheel accelerate towards an obstacle, the wheel climbs up
            if (is_driven && Math::abs(drive_torque) > 0.001f && penetration > 0.01f && wall_normal.y > -0.3f) {
                // check if we heading towards this wall
                const float driving_into_wall = -wheel_forward.dot(push_dir) * Math::sign(drive_torque);
                if (driving_into_wall > 0.2f) {
                    float climb_force = Math::min(Math::abs(drive_torque / wheel_radius) * 0.65f, vehicle_mass * 8.0f);
                    state->apply_force(Vector3::UP * climb_force * driving_into_wall, wall_offset);
                }
            }
        }
    }

    // 2. suspension compression calculation + safety raycast from sag
    bool has_ground = (ground_hits > 0);
    bool rescued_by_ray = false;

    if (has_ground) {
        ground_normal = (ground_normal / static_cast<float>(ground_hits)).normalized();
        ground_point  /= static_cast<float>(ground_hits);

        const float safe_fraction = get_closest_collision_safe_fraction();
        const float total_cast = suspension_length + shapecast_offset;
        const float hit_dist = safe_fraction * total_cast;

        if (safe_fraction < 0.001f) {
            const float vertical_dist = (anchor_pos - ground_point).dot(wheel_up) - wheel_radius;
            current_compression = Math::clamp(1.0f - (vertical_dist / suspension_length), 0.0f, 1.0f);
        }
        else {
            const float actual_sus_len = Math::max(0.0f, hit_dist - shapecast_offset);
            current_compression = Math::clamp(1.0f - (actual_sus_len / suspension_length), 0.0f, 1.0f);
        }
    }

    const bool need_rescue =
        !has_ground || current_compression < 0.05f ||
        get_closest_collision_safe_fraction() < 0.001f;

    if (need_rescue) {
        Vector3 rescue_point, rescue_normal;
        if (_raycast_height(rescue_point, rescue_normal)) {
            const float slope = Math::acos(
                Math::clamp(rescue_normal.dot(Vector3::UP), -1.0f, 1.0f));
            if (slope <= max_slope_rad) {
                const float ray_sus_len =
                    (anchor_pos - rescue_point).dot(wheel_up) - wheel_radius;
                const float ray_compression = Math::clamp(
                    1.0f - (ray_sus_len / suspension_length), 0.0f, 1.0f);

                if (!has_ground || ray_compression > current_compression + 0.05f) {
                    has_ground = true;
                    rescued_by_ray = true;
                    ground_point = rescue_point;
                    ground_normal = rescue_normal;
                    current_compression = ray_compression;
                }
            }
        }
    }

    // 3. wheel in the air
    // no ground, no safety reaycast activation
    if (!has_ground) {
        filtered_comp_vel = 0.0f;
        is_grounded = false;
        was_colliding = false;
        last_slip_ratio = 0.0f;
        last_slip_angle = 0.0f;
        last_load = 0.0f;

        if (is_driven && Math::abs(drive_torque) > 0.001f) {
            wheel_angular_velocity += (drive_torque * 0.02f) * d;
        }
        else {
            wheel_angular_velocity = Math::move_toward(
                wheel_angular_velocity, 0.0f, (brake_force * 0.05f + 2.0f) * d
            );
        }
        wheel_angular_velocity = Math::clamp(wheel_angular_velocity, -40.0f, 40.0f);

        // visual spin
        spin_angle = Math::fposmod(spin_angle - wheel_angular_velocity * d, Math::TAU);

        // signal
        emit_signal("grounded", false);
        emit_signal("contact");
        return;
    }

    // 4. physics of suspension and traction on the ground
    if (!was_colliding) {
        prev_compression = current_compression;
        filtered_comp_vel = 0.0f;
        was_colliding = true;

        // synchronize the spin at the first touch (to avoid jerking)
        const float fwd_vel_guess = state->get_linear_velocity().dot(wheel_forward);
        if (Math::abs(wheel_angular_velocity) < 0.5f && Math::abs(fwd_vel_guess) > 0.3f) {
            wheel_angular_velocity = fwd_vel_guess / wheel_radius;
        }

        // signal collision
        emit_signal("grounded", true);
        emit_signal("contact", ground_point, ground_normal);
    }

    float raw_vel = (current_compression - prev_compression) / d;
    raw_vel = Math::clamp(raw_vel, -6.0f, 6.0f);

    const float filter_k = (Math::abs(raw_vel) > 1.5f) ? 0.7f : 0.3f;
    filtered_comp_vel = Math::lerp(filtered_comp_vel, raw_vel, filter_k);
    prev_compression = current_compression;

    // signal suspension impact
    if (Math::abs(filtered_comp_vel) > SIGNAL_IMPACT_THRESHOLD && !signal_impact_active) {
        const float now = static_cast<float>(Time::get_singleton()->get_ticks_msec()) / 1000.0f;
        if (now - signal_last_impact_time > SIGNAL_IMPACT_COOLDOWN) {
            const float strength = Math::abs(filtered_comp_vel) / 6.0f;
            emit_signal("impact", ground_point, strength);
            signal_impact_active = true;
            signal_last_impact_time = now;
        }
    }
    else if (Math::abs(filtered_comp_vel) < SIGNAL_IMPACT_THRESHOLD * 0.5f) {
        signal_impact_active = false;
    }

    // simulated soft pneumatic tire
    // simulated main suspension + asymmetric shock absorber
    const float tire_cushion = Math::smoothstep(0.0f, 0.25f, current_compression);
    const float effective_comp = current_compression * Math::lerp(0.35f, 1.0f, tire_cushion);
    const float stiffness_mult = 1.0f + spring_stiffness_progression *
        current_compression * current_compression;
    
    const float eff_damper = (filtered_comp_vel < 0.0f)
        ? damper_stiffness * rebound_damper_multiplier
        : damper_stiffness;

    float spring_force = effective_comp * (spring_stiffness * stiffness_mult) + filtered_comp_vel * eff_damper;
    spring_force = Math::clamp(spring_force, 0.0f, vehicle_mass * 20.0f);
    last_spring_force = spring_force;

    const Vector3 force_offset = ground_point - state->get_transform().origin;
    state->apply_force(ground_normal * spring_force, force_offset);

    // vectors in the contact plane
    const Vector3 forward_ground = (wheel_forward - ground_normal * wheel_forward.dot(ground_normal)).normalized();
    const Vector3 right_ground = (wheel_right - ground_normal * wheel_right.dot(ground_normal)).normalized();
    const Vector3 point_vel = state->get_linear_velocity() + state->get_angular_velocity().cross(force_offset);

    const float forward_speed = point_vel.dot(forward_ground);
    const float lateral_speed = point_vel.dot(right_ground);

    // load forces
    const float static_wheel_load = mass_per_wheel * 9.81f;
    const float contact_patch_preload = static_wheel_load * 0.35f;
    const float effective_load = Math::max(spring_force, contact_patch_preload);
    last_load = effective_load;

    // grip boost (not when braking)
    const float speed_sq = point_vel.length_squared();
    float offroad_grip_boost = 1.0f;
    if (speed_sq < 4.0f && brake_force < 0.01f) {
        offroad_grip_boost = Math::lerp(1.25f, 1.0f, speed_sq / 4.0f);
    }

    // maximum peak grip forces of tire
    const float D_lat = effective_load * lateral_grip * offroad_grip_boost;
    const float D_lon = effective_load * forward_grip  * offroad_grip_boost;

    // calculation of longitudinal force demand (gas + brake + roll)
    float F_lon_demand = 0.0f;
    const bool has_throttle = is_driven && (Math::abs(drive_torque) > 0.001f);

    // slip ratio with dead zone
    const float wheel_surface_vel = wheel_angular_velocity * wheel_radius;
    const float vel_diff = wheel_surface_vel - forward_speed;
    const float slip_denom = Math::max(Math::abs(forward_speed), 0.5f);

    if (Math::abs(vel_diff) < 0.15f) last_slip_ratio = 0.0f;
    else last_slip_ratio = vel_diff / slip_denom;

    if (has_throttle) {
        const float F_traction = drive_torque / wheel_radius;
        const bool is_reversing = (Math::sign(F_traction) != Math::sign(forward_speed)) && (Math::abs(forward_speed) > 0.1f);
        F_lon_demand += is_reversing ? (F_traction * 1.5f) : F_traction;
    }

    // braking and rolling resistance always work against the current motion (or hold in place)
    const float active_brake = has_throttle ? 0.0f : brake_force;
    const float total_resistance = active_brake + rolling_resistance * spring_force;

    if (Math::abs(forward_speed) > 0.05f) {
        F_lon_demand -= Math::sign(forward_speed) * total_resistance;
    }
    else if (!has_throttle) {
        // on a slope with the throttle released or the brake applied
        // reduce micro-speed, but NOT more than the brake + resistance can handle
        const float stop_demand = (mass_per_wheel * Math::abs(forward_speed)) / d;
        const float max_hold_brake = (brake_force > 0.0f) ? brake_force : (rolling_resistance * spring_force * 4.0f);
        F_lon_demand -= Math::sign(forward_speed) * Math::min(stop_demand, max_hold_brake);
    }

    // we also take into account the load from the power demand
    // (when the car is on a steep slope and is pulled down)
    const float load_slip = (Math::abs(F_lon_demand) / Math::max(D_lon, 1.0f)) * 0.2f;
    const float total_lon_slip = Math::max(Math::abs(last_slip_ratio), load_slip);

    // the Pacejka curve determines how much longitudinal force a tire can actually transmit to the ground
    float pacejka_lon_cap = _pacejka(total_lon_slip, pacejka_B, pacejka_C, D_lon, pacejka_E);

    if (total_lon_slip > 0.25f) pacejka_lon_cap = Math::max(pacejka_lon_cap, D_lon * 0.55f);
    else pacejka_lon_cap = Math::max(pacejka_lon_cap, Math::min(Math::abs(F_lon_demand), D_lon));

    const float F_lon = Math::clamp(F_lon_demand, -pacejka_lon_cap, pacejka_lon_cap);

    // lateral force
    const float slip_angle_denom = Math::max(Math::abs(forward_speed), 0.4f);
    last_slip_angle = Math::atan2(Math::abs(lateral_speed), slip_angle_denom);
    float pacejka_lat_cap = _pacejka(last_slip_angle, pacejka_B, pacejka_C, D_lat, pacejka_E);

    // friction circle
    // if the tire is already heavily loaded longitudinally (skidding or spinning)
    // lateral grip decreases proportionally (the car starts to slide sideways down the slope)
    const float lon_usage = Math::clamp(Math::abs(F_lon) / Math::max(D_lon, 1.0f), 0.0f, 0.95f);
    const float friction_circle_mult = Math::sqrt(1.0f - lon_usage * lon_usage * 0.75f);
    pacejka_lat_cap *= friction_circle_mult;

    const float lat_cancel = (mass_per_wheel * Math::abs(lateral_speed)) / d;
    float F_lat = -Math::sign(lateral_speed) * Math::min(pacejka_lat_cap, lat_cancel);
    if (Math::abs(lateral_speed) < 0.01f) F_lat = 0.0f;

    state->apply_force(forward_ground * F_lon, force_offset);
    state->apply_force(right_ground * F_lat, force_offset);

    // physical spin of the wheel
    float net_torque = 0.0f;

    // thrust
    if (is_driven && Math::abs(drive_torque) > 0.001f) {
        net_torque += drive_torque;
    }

    // brake with "holding" at zero
    if (brake_force > 0.001f) {
        const float brake_torque = brake_force * wheel_radius;
        if (Math::abs(wheel_angular_velocity) > 0.1f) {
            net_torque -= Math::sign(wheel_angular_velocity) * brake_torque;
        }
        else {
            net_torque -= Math::clamp(
                wheel_angular_velocity * 20.0f,
                -brake_torque,
                brake_torque
            );
        }
    }

    // longitudinal force response (smoothed + scaled by speed)
    // (no wheel shake at low speeds)
    // rolling resistance (only if the wheel is rolling)
    if (Math::abs(wheel_angular_velocity) > 0.1f) {
        const float rr_torque = rolling_resistance * spring_force * wheel_radius;
        net_torque -= Math::sign(wheel_angular_velocity) * rr_torque;
    }

    wheel_angular_velocity = Math::clamp(wheel_angular_velocity, -150.0f, 150.0f);

    // damping of micro-oscillations at low speed without gas
    if (Math::abs(forward_speed) < 0.5f && Math::abs(drive_torque) < 1.0f) {
        wheel_angular_velocity = Math::move_toward(
            wheel_angular_velocity, 0.0f, 5.0f * d);
    }

    // visal spin
    spin_angle = Math::fposmod(spin_angle - wheel_angular_velocity * d, Math::TAU);

    is_grounded = true;
}

void Wheel::_process(double delta) {
    if (!wheel_mesh) return;

    const float d = static_cast<float>(delta);

    const float target_y = is_grounded
        ? -suspension_length * (1.0f - current_compression)
        : -suspension_length;

    const float camber_deg = Math::lerp(camber_droop_deg, camber_compressed_deg, current_compression);
    const float side_sign = is_left_wheel ? 1.0f : -1.0f;
    const float camber_rad = Math::deg_to_rad(camber_deg) * side_sign;
    const float lateral_shift = Math::sin(camber_rad) * wheel_radius * 0.4f;

    const Vector3 pos = wheel_mesh->get_position();
    const float smooth_y = Math::lerp(pos.y, target_y, Math::min(1.0f, 25.0f * d));
    wheel_mesh->set_position(Vector3(lateral_shift, smooth_y, 0.0f));

    // simple rotation from speed of the vehicle - as it was originally
    const Vector3 vehicle_vel = vehicle ? vehicle->get_linear_velocity() : Vector3{};
    const float forward_speed = vehicle_vel.dot(
        -get_global_transform().basis.get_column(2).normalized());

    const float target_ang_vel = forward_speed / wheel_radius;
    wheel_angular_velocity = Math::lerp(wheel_angular_velocity, target_ang_vel, 15.0f * d);
    spin_angle = Math::fmod(spin_angle - wheel_angular_velocity * d, Math::TAU);

    const Basis camber_basis = Basis(Vector3(0.0f, 0.0f, 1.0f), camber_rad);
    const Basis spin_basis = Basis(Vector3(1.0f, 0.0f, 0.0f), static_cast<float>(spin_angle));
    wheel_mesh->set_basis(camber_basis * spin_basis * wheel_mesh_basis);
}

void Wheel::_bind_methods() {
    ClassDB::bind_method(D_METHOD("set_wheel_segments", "segments"), &Wheel::set_wheel_segments);
    ClassDB::bind_method(D_METHOD("get_wheel_segments"), &Wheel::get_wheel_segments);
    ADD_PROPERTY(PropertyInfo(Variant::INT, "wheel_segments"), "set_wheel_segments", "get_wheel_segments");

    ClassDB::bind_method(D_METHOD("set_wheel_radius", "radius"), &Wheel::set_wheel_radius);
    ClassDB::bind_method(D_METHOD("get_wheel_radius"), &Wheel::get_wheel_radius);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "wheel_radius"), "set_wheel_radius", "get_wheel_radius");

    ClassDB::bind_method(D_METHOD("set_wheel_width", "width"), &Wheel::set_wheel_width);
    ClassDB::bind_method(D_METHOD("get_wheel_width"), &Wheel::get_wheel_width);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "wheel_width"), "set_wheel_width", "get_wheel_width");

    ClassDB::bind_method(D_METHOD("set_suspension_length", "length"), &Wheel::set_suspension_length);
    ClassDB::bind_method(D_METHOD("get_suspension_length"), &Wheel::get_suspension_length);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "suspension_length"), "set_suspension_length", "get_suspension_length");

    ClassDB::bind_method(D_METHOD("set_spring_stiffness", "stiffness"), &Wheel::set_spring_stiffness);
    ClassDB::bind_method(D_METHOD("get_spring_stiffness"), &Wheel::get_spring_stiffness);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "spring_stiffness"), "set_spring_stiffness", "get_spring_stiffness");

    ClassDB::bind_method(D_METHOD("set_damper_stiffness", "damper"), &Wheel::set_damper_stiffness);
    ClassDB::bind_method(D_METHOD("get_damper_stiffness"), &Wheel::get_damper_stiffness);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "damper_stiffness"), "set_damper_stiffness", "get_damper_stiffness");

    ClassDB::bind_method(D_METHOD("set_damper_rebound", "rebound"), &Wheel::set_damper_rebound);
    ClassDB::bind_method(D_METHOD("get_damper_rebound"), &Wheel::get_damper_rebound);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "damper_rebound"), "set_damper_rebound", "get_damper_rebound");

    ClassDB::bind_method(D_METHOD("set_lateral_grip", "grip"), &Wheel::set_lateral_grip);
    ClassDB::bind_method(D_METHOD("get_lateral_grip"), &Wheel::get_lateral_grip);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "lateral_grip"), "set_lateral_grip", "get_lateral_grip");

    ClassDB::bind_method(D_METHOD("set_forward_grip", "grip"), &Wheel::set_forward_grip);
    ClassDB::bind_method(D_METHOD("get_forward_grip"), &Wheel::get_forward_grip);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "forward_grip"), "set_forward_grip", "get_forward_grip");

    ClassDB::bind_method(D_METHOD("set_is_steerable", "steerable"), &Wheel::set_is_steerable);
    ClassDB::bind_method(D_METHOD("get_is_steerable"), &Wheel::get_is_steerable);
    ADD_PROPERTY(PropertyInfo(Variant::BOOL, "is_steerable"), "set_is_steerable", "get_is_steerable");

    ClassDB::bind_method(D_METHOD("set_is_driven", "driven"), &Wheel::set_is_driven);
    ClassDB::bind_method(D_METHOD("get_is_driven"), &Wheel::get_is_driven);
    ADD_PROPERTY(PropertyInfo(Variant::BOOL, "is_driven"), "set_is_driven", "get_is_driven");

    ClassDB::bind_method(D_METHOD("set_is_left_wheel", "left"), &Wheel::set_is_left_wheel);
    ClassDB::bind_method(D_METHOD("get_is_left_wheel"), &Wheel::get_is_left_wheel);
    ADD_PROPERTY(PropertyInfo(Variant::BOOL, "is_left_wheel"), "set_is_left_wheel", "get_is_left_wheel");

    ClassDB::bind_method(D_METHOD("set_camber_droop_deg", "camber_droop"), &Wheel::set_camber_droop_deg);
    ClassDB::bind_method(D_METHOD("get_camber_droop_deg"), &Wheel::get_camber_droop_deg);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "camber_droop_deg"), "set_camber_droop_deg", "get_camber_droop_deg");

    ClassDB::bind_method(D_METHOD("set_camber_compressed_deg", "camber_compressed"), &Wheel::set_camber_compressed_deg);
    ClassDB::bind_method(D_METHOD("get_camber_compressed_deg"), &Wheel::get_camber_compressed_deg);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "camber_compressed_deg"), "set_camber_compressed_deg", "get_camber_compressed_deg");

    ClassDB::bind_method(D_METHOD("set_wheel_mesh", "mesh"), &Wheel::set_wheel_mesh);
    ClassDB::bind_method(D_METHOD("get_wheel_mesh"), &Wheel::get_wheel_mesh);
    ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "wheel_mesh", PROPERTY_HINT_NODE_TYPE, "Node3D"), "set_wheel_mesh", "get_wheel_mesh");

    ClassDB::bind_method(D_METHOD("set_pacejka_b", "pacejka_b"), &Wheel::set_pacejka_b);
    ClassDB::bind_method(D_METHOD("get_pacejka_b"), &Wheel::get_pacejka_b);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "pacejka_b"), "set_pacejka_b", "get_pacejka_b");

    ClassDB::bind_method(D_METHOD("set_pacejka_c", "pacejka_c"), &Wheel::set_pacejka_c);
    ClassDB::bind_method(D_METHOD("get_pacejka_c"), &Wheel::get_pacejka_c);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "pacejka_c"), "set_pacejka_c", "get_pacejka_c");

    ClassDB::bind_method(D_METHOD("set_pacejka_e", "pacejka_e"), &Wheel::set_pacejka_e);
    ClassDB::bind_method(D_METHOD("get_pacejka_e"), &Wheel::get_pacejka_e);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "pacejka_e"), "set_pacejka_e", "get_pacejka_e");

    ClassDB::bind_method(D_METHOD("get_current_compression"), &Wheel::get_current_compression);
    ClassDB::bind_method(D_METHOD("get_last_slip_ratio"), &Wheel::get_last_slip_ratio);
    ClassDB::bind_method(D_METHOD("get_last_slip_angle"), &Wheel::get_last_slip_angle);
    ClassDB::bind_method(D_METHOD("get_last_spring_force"), &Wheel::get_last_spring_force);
    ClassDB::bind_method(D_METHOD("get_wheel_angular_velocity"), &Wheel::get_wheel_angular_velocity);

    ClassDB::bind_method(D_METHOD("get_is_grounded"), &Wheel::get_is_grounded);

    ADD_SIGNAL(MethodInfo("grounded",
        PropertyInfo(Variant::BOOL, "value")
    ));

    ADD_SIGNAL(MethodInfo("impact",
        PropertyInfo(Variant::VECTOR3, "point"),
        PropertyInfo(Variant::FLOAT, "strength")
    ));

    ADD_SIGNAL(MethodInfo("contact",
        PropertyInfo(Variant::VECTOR3, "point"),
        PropertyInfo(Variant::VECTOR3, "normal")
    ));
}