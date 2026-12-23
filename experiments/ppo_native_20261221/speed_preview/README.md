# PPO + conservative speed preview (integration experiment)

This is a separate variant, not the delivered raw PPO. Model bytes, 314D encoder,
terminal/visibility modules, global planner, estimated localization, mux, gate,
watchdogs and proposal timestamps are retained. No training or checkpoint edits.

`deploy_with_preview.py` is a transparent copy of the delivered ROS entry with a
pre-publish call to `speed_preview.preview`, observed-action feedback, reduction
logging, status metadata and context-safe shutdown. The original entry and six
identity-pinned runtime files stay unchanged. Both held and newly inferred
proposals are checked against the latest raw scan on each 20 wall-Hz heartbeat.
The 5 simulation-Hz network cadence remains unchanged. Reduction does not refresh
the model computation stamp. The preview changes speed, never invents a turn.
If no speed meets the preview margin, physical zero is emitted.

Only finite, in-range returns are geometric evidence. Unknown beams stay unknown;
this is not a free-space certificate. Existing scan validity and visibility checks
remain mandatory. The preview samples the exact retained gate's 16 points over
1.5s, plus a denser horizon to 1.8s, and asks for 0.50m clearance. The retained
0.40m/1.5s gate is neither edited nor reset. The extra 0.10m is a conservative
response margin (at 0.8m/s one 0.12s scan period is about 0.096m), not a proven
collision guarantee. Independent DDS arrival order and newly appearing obstacles
can still cause the original gate to stop. This wrapper cannot clear that fault.

Local: 6 tests including 100 randomized scans pass; two recorded first-rejection
scans replay to lower speeds with unchanged angular commands and >=0.50m preview
clearance. This only verifies these snapshots, not closed-loop success.

Run local checks from this directory with `/usr/bin/python3 -m unittest`.
ROS isolation and native scene results are separate files; do not infer success
from these local checks. Before each run use the existing manager and a new ID.
