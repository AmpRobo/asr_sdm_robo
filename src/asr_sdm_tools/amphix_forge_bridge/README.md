# amphix_forge_bridge

Connects the robot's ROS 2 graph to [AmphiX Forge](https://github.com/AmpRobo/amphix_forge)
over the LAN. AmphiX Forge does not need ROS 2 installed: it finds the bridge with a UDP
broadcast and talks to it over one TCP connection (line-delimited JSON).

```text
 AmphiX Forge (desktop / web server)           Robot
 ───────────────────────────────────           ──────────────────────────────────────────
 Robots > Add robot > Scan  ── udp/47800 ──►   amphix_forge_bridge ◄── /control/joint_states
 Connect                    ── tcp/47801 ──►    (rclcpp node)      ◄── /robot_description
   telemetry 20 Hz          ◄──────────────                        ◄── /battery_state, /amphix_forge/mode
   Home / Run / Stop / E-STOP ────────────►                        ──► /amphix_forge/command, /amphix_forge/estop
```

C++17 `rclcpp` node. Besides `std_msgs` / `sensor_msgs` it needs only TinyXML2 (URDF, via
`tinyxml2_vendor`) and JsonCpp (`libjsoncpp-dev`); networking is plain POSIX sockets on one
`poll()` thread, so `rosdep install --from-paths src --ignore-src -y` covers everything.

| Source | Contents |
| --- | --- |
| `include/amphix_forge_bridge/protocol.hpp` | Wire format and pure helpers (URDF parsing, unit conversion, mode rules) |
| `include/amphix_forge_bridge/server.hpp` | UDP discovery + TCP server, no ROS dependency |
| `src/bridge_node.cpp` | The ROS 2 node: subscriptions, publishers, parameters |

## Build and run

```bash
colcon build --packages-select amphix_forge_bridge
source install/setup.bash
ros2 launch amphix_forge_bridge amphix_forge_bridge.launch.py
# with a token (recommended on shared networks):
ros2 launch amphix_forge_bridge amphix_forge_bridge.launch.py auth_token:=my-secret
```

Then in AmphiX Forge: **Robots → Add robot → Scan LAN**, pick the robot (enter the token if
it asks for one) and **Connect**. If the broadcast is blocked (different subnet, VPN, Wi-Fi
client isolation), enter the robot's IP address and port `47801` by hand.

Firewall on the robot (if `ufw` is enabled):

```bash
sudo ufw allow 47800/udp
sudo ufw allow 47801/tcp
```

## What the app sees

| App field | Source |
| --- | --- |
| Joints | `joint_state_topic` (`sensor_msgs/JointState`), all joints in message order, or `joint_names` |
| Joint limits / units | `robot_description_topic` (URDF): revolute in degrees, continuous wrapped to ±180°, prismatic in mm; unknown joints ±180 |
| Battery | `battery_topic` (`sensor_msgs/BatteryState.percentage`) |
| Temperature | `temperature_topic` (`sensor_msgs/Temperature`), else the hottest `/sys/class/thermal` zone ("CPU temp") |
| Mode | `mode_topic` (`std_msgs/String`: `idle` / `running` / `homing` / `estop`) while it publishes at least every 3 s; otherwise tracked by the bridge from the commands it forwarded |

Values older than 2 s (joints) or 10 s (battery) are sent as "no data".

## What the app sends

Each button press is published as `std_msgs/String` on `command_topic`
(`/amphix_forge/command`): `home`, `run`, `stop` or `estop`. In addition `estop_topic`
(`/amphix_forge/estop`, `std_msgs/Bool`, transient local) goes `true` on `estop` and back to
`false` on `home`. The bridge enforces the same rule as the app's simulator: `run` is refused
while the e-stop is latched.

The bridge does **not** drive the actuators itself. Subscribe to these topics in the control
stack (e.g. `asr_sdm_control_manager`) to act on them, and publish `/amphix_forge/mode` so
the app shows the real state.

## Parameters

See [`config/amphix_forge_bridge.yaml`](config/amphix_forge_bridge.yaml). Notable ones:

| Parameter | Default | |
| --- | --- | --- |
| `robot_id`, `robot_name` | hostname | Shown in the app; the id must be unique per robot |
| `port` / `discovery_port` | `47801` / `47800` | Both far from the DDS port range |
| `auth_token` | `""` | Shared secret; also `AMPHIX_FORGE_TOKEN` env or the `auth_token:=` launch argument |
| `telemetry_rate` | `20.0` | Hz, per connected app |

> **Security.** Without a token, anyone on the network can connect and publish the commands
> above. The link is not encrypted; use it on a trusted LAN.

## Protocol

Documented at the top of
[`include/amphix_forge_bridge/protocol.hpp`](include/amphix_forge_bridge/protocol.hpp).

```bash
colcon test --packages-select amphix_forge_bridge && colcon test-result --verbose
```

`test_protocol` and `test_server` (gtest) run without a ROS graph; the server test binds
ephemeral ports on 127.0.0.1.
