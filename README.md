# Vehicle ShapeCast 3D
This is a simple custom implementation of vehicle and wheel physics based on the `ShapeCast3D` node. It implements a rigid wheel with a damper effect and largely corrects the problem of wheels falling through the collision surface. The vehicle body itself inherits the classic `RigidBody3D`. All code is written in C++ 17 and is provided as a shared library using `godot-cpp` and the built-in `Jolt` physics

<p align="center">
    <img src="./doc/demo1.gif" />
</p>

This physics was developed as a basis for my own game project, but I know many people are having trouble implementing vehicle wheel physics, so I decided to share the implementation with anyone who might need it

## Pacejka
This is a semi-empirical mathematical model that describes the dependence of the tire's adhesion forces on the road and the stabilizing moment on slip, slip angle, vertical load, and wheel camber

**E (Curvature Factor)** is the most important for controlled sliding
* Negative E (e.g. `-0.5...-2.0`): The force drops **smoothly** after the peak. This is what's needed for drifting or sliding on mud the car doesnt break loose instantly, but gradually loses traction, allowing for controlled drifting
* Positive E (e.g. `+0.5...+1.0`): The force drops **sharply** after the peak. This **sharp break** is more suitable for simulating ice or very slippery surfaces, where traction disappears suddenly

**B (Stiffness Factor)** how quickly the peak occurs
* Less than B (e.g. `5-8`): The peak occurs at a **greater** slip angle. The wheel needs to be turned more to begin sliding. The curve is flatter, allowing more time to react
* More B (e.g. `12–15`): The peak occurs at a **shallow angle**. The steering becomes sharp, but the stall occurs sooner. For sliding, it's best not to set B too high, otherwise the car will bite the steering wheel and then stall abruptly

**C (Shape Curve Factor)**
* C is typically kept around `1.2–1.6`. For sliding, you can try `1.2–1.4`: this makes the plateau after the peak slightly flatter (the force lasts longer before dropping off). Too high a C (closer to `2`) produces a sharper "hump" curve


## Pacejka Example
Values ​​for different surfaces

| Surface     | B   | C    | E     | Effect                       |
|-------------|-----|------|-------|------------------------------|
| Dry Asphalt | ~10 | ~1.9 | ~0.97 | Sharp peak, quick drop       |
| Wet Asphalt | ~12 | ~2.3 | ~1.0  | Sharper                      |
| Snow/Mud    | ~5  | ~2.0 | ~1.0  | Soft peak, low maximum force |
| Ice         | ~4  | ~2.0 | ~1.0  | Very low maximum force       |

## Wheel and Suspension
Parameters of the wheel and suspension with description

| Parameter            | Description                       |
|----------------------|-----------------------------------|
| wheel_segments       | Number of convex tire segments    |
| wheel_radius         | Wheel radius, m                   |
| wheel_width          | Wheel width, m                    |
| suspension_length    | Suspension travel, m              |
| shapecast_offset     | Shapecast offset upward (from the vehicle body), m |
| spring_stiffness     | Spring stiffness (max. force at full compression), N |
| damper_stiffness     | Damper stiffness (compression), N * s/m |
| rebound_damper       | Rebound damper multiplier (>1 = stiffer rebound) |
| lateral_grip         | Lateral grip                      |
| forward_grip         | Longitudinal grip                 |
| camber_droop_deg     | Camber drop                       |
| camber_compressed_deg | Camber at full compression       |

Signals emitted that return the wheel state

| Signal | Description |
|--------------------------|--------------------------------------|
| grounded (value: `bool`) | Wheel grounded (after a fall)        |
| contact (point: `Vector3`, normal: `Vector3`) | Contact wheel   |
| impact(point: `Vector3`, strength: `float`)   | Hit impact wheel |

## Project settings
For more stable physics of vehicles and their wheels, it is recommended to additionally configure the physics configurations for the physics engine
```code
[physics]
common/physics_ticks_per_second=90
common/physics_interpolation=true
jolt_physics_3d/simulation/velocity_steps=12
jolt_physics_3d/simulation/position_steps=6
jolt_physics_3d/simulation/penetration_slop=0.01
jolt_physics_3d/simulation/speculative_contact_distance=0.08
jolt_physics_3d/queries/use_enhanced_internal_edge_removal=true
jolt_physics_3d/collisions/collision_margin_fraction=0.05
```
You can simply copy these lines and paste them into your `project.godot` file in your project directory

## Building
Clone the latest version of `godot-cpp` into this directory
```bash
git clone https://github.com/godotengine/godot-cpp.git
```

Create a folder for the build
```bash
mkdir build && cd build
```

If you plan to build this project on more recent versions of Godot (for example 4.7) like me, i strongly recommend not to forget and explicitly specify the `GODOTCPP_API_VERSION` and `GODOTCPP_TARGET` parameters for the CMake build
```bash
cmake -DCMAKE_BUILD_TYPE=Release .. -DGODOTCPP_API_VERSION=4.7 -DGODOTCPP_TARGET=template_debug
```

Compile
```bash
cmake --build . -j4
```

## License
You can do whatever you want with this implementation, i dont care