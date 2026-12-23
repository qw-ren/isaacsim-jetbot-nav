# Isaac PPO policy deployment (ROS 2 proposal interface)

This deployment bundle contains the frozen checkpoint selected from the Isaac Sim PPO run and an inference node that publishes only `geometry_msgs/TwistStamped` to `/jetbot/policy_proposal`. It does not publish `/jetbot/nav_cmd_vel` or `/jetbot/cmd_vel`; the existing command mux, velocity gate and actuator remain the command path.

## Frozen artifact

- Checkpoint: `rl/checkpoints/jetbot_ppo_best_policy.pt`
- SHA-256: `92ec05d0085a52a8e02985c39f9dc66149194f2382c9d91b544641534a18eb47`
- Selection: best Isaac monitor checkpoint at 2816/4096 PhysX PPO transitions, initialized from A83_e1.
- Quick Isaac screen: 5/6 arrivals; one adjacent-lane reverse single-box task stopped by the retained 0.40 m protection; no obstacle contacts were reported. A83_e1 also scored 5/6 on the same six layouts, stopping on the same task with slightly less minimum clearance. These are small screening sets, not a broad generalization guarantee.

## Interface contract

The actor expects the exact 148-float layout used in training: 72 sector minimum ranges divided by 5 m, 72 sector coverage flags, the fixed-map route target in chassis coordinates divided by 0.7 m, and measured chassis linear/angular velocity normalized by the active CASE limits. The target is a 0.7 m lookahead along `/plan`, transformed from its path frame into `chassis` using TF at the odometry timestamp.

The project standard for the current warehouse integration is the frozen **3x JetBot v2 r040** profile. The checkpoint was trained in PR8 Isaac Sim 4.5 with the corresponding large JetBot asset, PhysX pose feedback, ideal complete 1440-ray scans, a 0.2 s control step, the terminal goal-approach controller, and a 0.40 m radial protective stop. The legacy `MODULE_INTERFACES.md` 1x values (0.37 m/s, 0.03 m wheel radius, 0.1125 m wheelbase) are historical and do not describe the current robot.

There is a small wheel-radius number difference between the training adapter and the current frozen 3x CASE: PPO used 0.1005 m to convert normalized actions; the measured current 3x CASE uses 0.1008658983 m. Both use 0.2802 m wheelbase, 0.8 m/s, 0.6 rad/s and the same 0.34/0.40 m footprint/protection values. The deployment node preserves the training action conversion; the downstream velocity gate applies the exact active CASE wheel coupling and limits. CASE validation accepts the current 3x measurement and rejects the legacy 1x geometry. This small adapter difference still needs the live gate check described below.

The model was not trained on FAST-LIVO/AMCL localization or physical Hesai scan/dropout distribution. The node publishes explicit physical zero while waiting for fresh data, TF, or complete scans. Unknown sectors are never filled as free space; incomplete scans cause a zero proposal because they are outside the checkpoint's scan training distribution. This matters for the current repository pipeline: `sensor_bridge.py` initializes all 1440 scan bins to NaN and only fills bins with height-filtered point returns. Therefore a live scan is likely to contain unknown sectors, and this deployment may safely remain at zero instead of driving. Before treating the policy as usable with the current ROS sensor stack, measure scan coverage in the target CASE. If any of the 72 PPO sectors is unknown, do not weaken the zero-output rule or synthesize free-space readings; adapt/retrain against the actual scan distribution, then re-evaluate.

Use the actual generated simulation `CASE.json` with `simulation_only=true`, `navigation.extensions.command_mux=true`, and `navigation.extensions.control_source="ppo"`, under the current `jetbot_3x_nav_v2_r040_20261101` profile. The existing Nav2 planner remains enabled to produce `/plan`; the mux selects PPO proposals for motion. Do not use the checkpoint with the legacy 1x case or on a physical robot.

## Run in an isolated Isaac ROS case

Create a fresh case from one of the current 3x v2 navigation configs. For example, on the team's Isaac host, derive a PPO-source copy of the accepted BA route config and start it in Nav2 mode (Nav2 is needed for the global plan even though its velocity proposals are unselected):

```bash
cd /home/admin/jetbot-warehouse
python3 - <<'PY'
import json
from pathlib import Path
source = Path("/path/to/isaacsim-jetbot-nav/isaac_sim/jetbot_fastlivo/warehouse_soft040_BA_20261101.json")
target = Path("/tmp/warehouse_soft040_ppo.json")
config = json.loads(source.read_text())
config.setdefault("extensions", {})["command_mux"] = True
config["extensions"]["control_source"] = "ppo"
target.write_text(json.dumps(config, indent=2) + "\n")
print(target)
PY
isaac_sim/jetbot_fastlivo/manage_jetbot.sh start ppo_ba_01 600 nav2 stationary /tmp/warehouse_soft040_ppo.json
```

Use the actual generated case path printed by `manage_jetbot.sh` and confirm `CASE.json` has `simulation_only: true`, `robot_variant.scale: 3.0`, current 3x motion limits, `navigation.extensions.command_mux: true`, and `navigation.extensions.control_source: "ppo"`. The managed launcher isolates ROS with `ROS_DOMAIN_ID=51`; keep that value for this case and do not run another case on the same domain. Confirm the case is idle before starting the policy. In a terminal using the same ROS/Isaac Python environment (which must import `rclpy`, `torch`, `numpy`, `tf2_ros`, and the declared message packages), run:

```bash
source /path/to/the/team/ROS-setup.sh
export ROS_DOMAIN_ID=<the value in CASE.json>
PPO_CASE=/home/admin/jetbot-warehouse/artifacts/ppo_ba_01/CASE.json \
PPO_PYTHON=python3 bash /path/to/isaacsim-jetbot-nav/rl/run_ppo_policy.sh
```

The script defaults to the checkpoint committed beside it; set `PPO_CHECKPOINT` only when deliberately selecting another file. The node requires `/jetbot/scan`, `/jetbot/odom`, `/plan`, `/clock` and the timestamped transform from the path frame to `chassis`. It emits `TwistStamped` with `frame_id=chassis`, simulation-clock stamps, and physical m/s / rad/s values with a 5 Hz simulation-time inference target and 20 Hz wall-time transport heartbeat. Repeated proposals keep the original computation stamp. Stop the policy with Ctrl-C before stopping the managed case; shutdown publishes a zero proposal. The existing mux/gate remains responsible for final safety limits and actuator output.

Start the policy in a new disarmed/idle case. Verify mux ownership, proposal freshness, velocity-gate output and normal case shutdown before claiming integrated navigation. A clean node startup or nonzero proposal alone is not navigation acceptance.

## Local offline check

```bash
python -m unittest rl.deployment.test_ppo_policy_core -v
```

These tests verify the committed checkpoint hash, architecture loading, 148D scan/path encoding and action mapping. They do not require ROS or Isaac and do not replace a live ROS/Isaac acceptance run.

## Integration timing correction (2026-12-07)

The frozen model remains unchanged. The adapter now checks inputs and renews its
transport at 20 wall Hz, computing a new action only when at least 0.2 simulation
seconds have elapsed. This avoids a 5-simulation-Hz publisher exceeding the
unchanged mux 0.25-wall-second lease in slow headed simulation. Heartbeats reuse
the computation timestamp; the action hold is bounded by 0.25 simulation seconds
and 2 wall seconds. Missing/unknown scans invalidate the hold immediately.
Clock/sensor wall freshness remains checked, a clock that stops advancing for
0.5 wall seconds produces zero, and clock reversal requires a new policy node.
No startup packet is published before a valid simulation clock is discovered.

A global path retains its two-simulation-second age limit, rather than being
rejected after two wall seconds while a 1-simulation-Hz planner is running at
RTF 0.24. This change applies to path geometry only; odometry, scans, clock and
the mux/gate keep their existing wall watchdogs. It does not permit stale paths
when simulation time advances past their lifetime.

`tools/validate_ppo_transport_ros.py` uses the real ROS policy, mux and velocity
gate in isolated domain52 with explicitly synthetic sensor/path/TF fixtures and
no simulator/actuator. It verifies transport and faults, not PPO navigation.
Actual project scans still fail the complete-scan model contract, so this timing
fix does not qualify the frozen model for local navigation.
