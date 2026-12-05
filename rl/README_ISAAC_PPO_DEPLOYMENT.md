# Isaac PPO policy deployment (ROS 2 proposal interface)

This deployment bundle contains the frozen checkpoint selected from the Isaac Sim PPO run and an inference node that publishes only `geometry_msgs/TwistStamped` to `/jetbot/policy_proposal`. It does not publish `/jetbot/nav_cmd_vel` or `/jetbot/cmd_vel`; the existing command mux, velocity gate and actuator remain the command path.

## Frozen artifact

- Checkpoint: `rl/checkpoints/jetbot_ppo_best_policy.pt`
- SHA-256: `92ec05d0085a52a8e02985c39f9dc66149194f2382c9d91b544641534a18eb47`
- Selection: best Isaac monitor checkpoint at 2816/4096 PhysX PPO transitions, initialized from A83_e1.
- Quick Isaac screen: 5/6 arrivals; one adjacent-lane reverse single-box task stopped by the retained 0.40 m protection; no obstacle contacts were reported. A83_e1 also scored 5/6 on the same six layouts, stopping on the same task with slightly less minimum clearance. These are small screening sets, not a broad generalization guarantee.

## Interface contract

The actor expects the exact 148-float layout used in training: 72 sector minimum ranges divided by 5 m, 72 sector coverage flags, the fixed-map route target in chassis coordinates divided by 0.7 m, and measured chassis linear/angular velocity normalized by the active CASE limits. The target is a 0.7 m lookahead along `/plan`, transformed from its path frame into `chassis` using TF at the odometry timestamp.

The checkpoint was trained in PR8 Isaac Sim 4.5 with PhysX pose feedback, ideal complete 1440-ray scans, a 0.2 s control step, 1x JetBot geometry, the existing terminal goal-approach controller, and a 0.40 m radial protective stop. It was not trained on FAST-LIVO/AMCL localization or the physical Hesai scan/dropout distribution. The node validates the CASE action/geometry limits and publishes an explicit physical zero while waiting for fresh data, TF, or complete scans. Unknown sectors are never filled as free space; incomplete scans cause a zero proposal because they are outside the checkpoint's scan training distribution.

Use the actual generated simulation `CASE.json` with `simulation_only=true`, `command_mux=true`, and `control_source="ppo"`. The case limits must match the checkpoint metadata (1x JetBot). Do not enable the model on a 3x case or physical robot with this checkpoint.

## Run in an isolated Isaac ROS case

First create a fresh simulation case with the team's existing `manage_jetbot.sh`, choosing the PPO mux source and this interface configuration. Confirm the case is IDLE and its `ROS_DOMAIN_ID` is dedicated. In a terminal using the same ROS/Isaac Python environment (which must import `rclpy`, `torch`, `numpy`, `tf2_ros`, and the declared message packages), run:

```bash
source /path/to/the/team/ROS-setup.sh
export ROS_DOMAIN_ID=<the value in CASE.json>
PPO_CASE=/path/to/the/active/case/CASE.json \
PPO_CHECKPOINT="$PWD/rl/checkpoints/jetbot_ppo_best_policy.pt" \
PPO_PYTHON=python3 bash rl/run_ppo_policy.sh
```

The node requires `/jetbot/scan`, `/jetbot/odom`, `/plan`, `/clock` and the timestamped transform from the path frame to `chassis`. It emits `TwistStamped` with `frame_id=chassis`, simulation-clock stamps, and physical m/s / rad/s values at 5 Hz. Stop it with Ctrl-C; shutdown publishes a zero proposal. The existing mux/gate remains responsible for final safety limits and actuator output.

Start the policy in a new disarmed/idle case. Verify mux ownership, proposal freshness, velocity-gate output and normal case shutdown before claiming integrated navigation. A clean node startup or nonzero proposal alone is not navigation acceptance.

## Local offline check

```bash
python -m unittest rl.deployment.test_ppo_policy_core -v
```

These tests verify the committed checkpoint hash, architecture loading, 148D scan/path encoding and action mapping. They do not require ROS or Isaac and do not replace a live ROS/Isaac acceptance run.
