#pragma once

#include <godot_cpp/classes/rigid_body3d.hpp>
#include <godot_cpp/classes/physics_direct_body_state3d.hpp>
#include <godot_cpp/templates/vector.hpp>

namespace godot {

class Wheel;

class Vehicle : public RigidBody3D {
    GDCLASS(Vehicle, RigidBody3D)

private:
    Vector<Wheel*> wheels;

    // engine / brakes / steering
    float max_engine_torque = 350.0f;
    float max_brake_force = 4000.0f;
    float max_steer_angle_deg = 32.0f;
    float steer_speed = 3.0f;

    // inputs
    float throttle_input = 0.0f;
    float brake_input = 0.0f;
    float steer_input = 0.0f;
    float current_steer_angle = 0.0f;

    // differential
    bool use_open_diff = true;
    float diff_viscous = 2.0f;

    // anti-roll bar
    bool arb_enabled = true;
    float arb_stiffness = 8000.0f;
    float arb_front_bias = 0.5f;

    // stabilization when stopped
    float default_linear_damp  = 0.1f;
    float default_angular_damp = 0.5f;
    float stability_linear_damp_boost  = 2.0f;
    float stability_angular_damp_boost = 6.0f;
    float stopped_hold_timer = 0.0f;
    bool was_stopped_boosted = false;
    static constexpr float STOP_HOLD_TIME = 0.4f;

    // sub-stepping
    int max_substeps = 3;
    float sub_step_threshold = 1.0f / 60.0f;

    bool is_stopped = false;
    bool is_airborne = false;

    Transform3D body_xform;
    Vector3 body_lin_vel;
    Vector3 body_ang_vel;

    void collect_wheels();
    void _apply_anti_roll(PhysicsDirectBodyState3D* state);
    void _apply_drive_and_brakes(PhysicsDirectBodyState3D* state, double delta);
    void _apply_stability(double delta);

protected:
    static void _bind_methods();
    void _notification(int p_what);

public:
    Vehicle();
    ~Vehicle() override = default;
    void _ready() override;
    void _integrate_forces(PhysicsDirectBodyState3D* state) override;

public:
    bool is_nearly_stopped() const {
        return get_linear_velocity().length_squared()  < 0.09f &&
               get_angular_velocity().length_squared() < 0.09f;
    }

    int get_wheel_count() const { return wheels.size(); }
    const Vector<Wheel*>& get_wheels() const { return wheels; }

    void set_throttle_input(float p_value) {
        throttle_input = Math::clamp(p_value, -1.0f, 1.0f);
        if (Math::abs(throttle_input) > 0.01f) set_sleeping(false);
    }
    float get_throttle_input() const { return throttle_input; }

    void set_brake_input(float p_value) {
        brake_input = Math::clamp(p_value, 0.0f, 1.0f);
        if (brake_input > 0.01f) set_sleeping(false);
    }
    float get_brake_input() const { return brake_input; }

    void set_steer_input(float p_value) {
        steer_input = Math::clamp(p_value, -1.0f, 1.0f);
        if (Math::abs(steer_input) > 0.01f) set_sleeping(false);
    }

    float get_steer_input() const { return steer_input; }

    void set_max_engine_torque(float p) { max_engine_torque = Math::max(0.0f, p); }
    float get_max_engine_torque() const { return max_engine_torque; }

    void set_steer_speed(float p) { steer_speed = Math::max(0.0f, p); }
    float get_steer_speed() const { return steer_speed; }

    void set_max_brake_force(float p) { max_brake_force = Math::max(0.0f, p); }
    float get_max_brake_force() const { return max_brake_force; }

    void set_max_steer_angle_deg(float p) { max_steer_angle_deg = Math::max(0.0f, p); }
    float get_max_steer_angle_deg() const { return max_steer_angle_deg; }

    void set_use_open_diff(bool p) { use_open_diff = p; }
    bool get_use_open_diff() const { return use_open_diff; }

    void set_diff_viscous(float p) { diff_viscous = Math::max(0.0f, p); }
    float get_diff_viscous() const { return diff_viscous; }

    void set_arb_enabled(bool p) { arb_enabled = p; }
    bool get_arb_enabled() const { return arb_enabled; }

    void set_arb_stiffness(float p) { arb_stiffness = Math::max(0.0f, p); }
    float get_arb_stiffness() const { return arb_stiffness; }

    bool get_is_airborne();
};

}