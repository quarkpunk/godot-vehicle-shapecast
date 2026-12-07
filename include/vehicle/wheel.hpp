#pragma once

#include <godot_cpp/classes/shape_cast3d.hpp>
#include <godot_cpp/classes/rigid_body3d.hpp>
#include <godot_cpp/classes/physics_direct_body_state3d.hpp>

namespace godot {

class Vehicle;

class Wheel : public ShapeCast3D {
    GDCLASS(Wheel, ShapeCast3D)

private:
    // geometry
    int wheel_segments = 16;
    float wheel_radius = 0.5f;
    float wheel_width  = 0.35f;
    float suspension_length = 0.4f;
    float shapecast_offset  = 0.25f;
    float max_slope_angle_deg = 90.0f;

    // suspension
    float damper_stiffness = 3700.0f;
    float spring_stiffness = 35000.0f;
    float spring_stiffness_progression = 0.5f;
    float rebound_damper_multiplier = 1.8f;

    // tire
    float lateral_grip = 1.2f;
    float forward_grip = 1.80f;
    float rolling_resistance = 0.025f;

    // camber
    float camber_droop_deg = 2.5f;
    float camber_compressed_deg = -4.0f;

    // pacejka
    float pacejka_B = 10.5f;
    float pacejka_C = 1.45f;
    float pacejka_E = 0.2f;

    // suspension condition
    float prev_compression = 0.0f;
    float current_compression = 0.0f;
    float filtered_comp_vel = 0.0f;
    float steering_angle = 0.0f;

    // state
    float wheel_angular_velocity = 0.0f;
    float last_slip_ratio = 0.0f;
    float last_slip_angle = 0.0f;
    float last_spring_force = 0.0f;
    float last_load = 0.0f;

    // flags
    bool is_driven    = true;
    bool is_steerable = false;
    bool is_left_wheel = true;
    bool is_grounded = false;
    bool was_colliding = false;

    // signal
    bool signal_impact_active = false;
    float signal_last_impact_time = -1.0f;
    static constexpr float SIGNAL_IMPACT_COOLDOWN = 0.15f;
    static constexpr float SIGNAL_IMPACT_THRESHOLD = 3.0f;

    Vehicle* vehicle = nullptr;
    Node3D* wheel_mesh = nullptr;
    Basis wheel_mesh_basis = {};
    double spin_angle = 0.0;

    void _update_shape_geometry();
    bool _raycast_height(Vector3 &out_ground_point, Vector3 &out_ground_normal);
    float _pacejka(float slip, float b, float c, float d, float e) const;

protected:
    static void _bind_methods();

public:
    Wheel();
    ~Wheel() override = default;

    void _ready() override;
    void _process(double delta) override;

    // called from from Vehicle class
    void integrate_forces(PhysicsDirectBodyState3D* state, double sub_dt, float drive_torque, float brake_force);

public:
    bool get_is_grounded() const { return is_grounded; }

    void set_vehicle(Vehicle* p_vehicle) { vehicle = p_vehicle; }
    void set_steering_angle(float p_angle_rad);

    void set_wheel_segments(int value);
    void set_wheel_radius(float p_radius);
    void set_wheel_width(float p_width);
    void set_suspension_length(float p_length);

    int get_wheel_segments() const { return wheel_segments; }
    float get_wheel_radius() const { return wheel_radius; }
    float get_wheel_width() const { return wheel_width; }
    float get_suspension_length() const { return suspension_length; }

    void set_spring_stiffness(float p) { spring_stiffness = p; }
    float get_spring_stiffness() const { return spring_stiffness; }

    void set_damper_stiffness(float p) { damper_stiffness = p; }
    float get_damper_stiffness() const { return damper_stiffness; }

    void set_damper_rebound(float p) { rebound_damper_multiplier = p; }
    float get_damper_rebound() const { return rebound_damper_multiplier; }

    void set_lateral_grip(float p) { lateral_grip = p; }
    float get_lateral_grip() const { return lateral_grip; }

    void set_forward_grip(float p) { forward_grip = p; }
    float get_forward_grip() const { return forward_grip; }

    void set_is_steerable(bool p) { is_steerable = p; }
    bool get_is_steerable() const { return is_steerable; }

    void set_is_driven(bool p) { is_driven = p; }
    bool get_is_driven() const { return is_driven; }

    void set_is_left_wheel(bool p) { is_left_wheel = p; }
    bool get_is_left_wheel() const { return is_left_wheel; }

    void set_camber_droop_deg(float v) { camber_droop_deg = v; }
    float get_camber_droop_deg() const { return camber_droop_deg; }

    void set_camber_compressed_deg(float v) { camber_compressed_deg = v; }
    float get_camber_compressed_deg() const { return camber_compressed_deg; }

    void set_wheel_mesh(Node3D* p_mesh) { wheel_mesh = p_mesh; }
    Node3D* get_wheel_mesh() const { return wheel_mesh; }

    void set_pacejka_b(float value) { pacejka_B = value; }
    void set_pacejka_c(float value) { pacejka_C = value; }
    void set_pacejka_e(float value) { pacejka_E = value; }
    float get_pacejka_b() const { return pacejka_B; }
    float get_pacejka_c() const { return pacejka_C; }
    float get_pacejka_e() const { return pacejka_E; }

    float get_current_compression() const { return current_compression; }
    float get_last_slip_ratio() const { return last_slip_ratio; }
    float get_last_slip_angle() const { return last_slip_angle; }
    float get_last_spring_force() const { return last_spring_force; }
    float get_last_load() const { return last_load; }
    float get_wheel_angular_velocity() const { return wheel_angular_velocity; }
};

}