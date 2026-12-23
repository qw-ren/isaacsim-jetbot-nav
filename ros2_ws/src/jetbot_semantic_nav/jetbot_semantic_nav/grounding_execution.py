"""Explicit, bounded simulation trials; unrestricted learned execution stays off."""


def permitted(runtime, grounding, text, object_id=None):
    policy = (grounding or {}).get('simulation_execution', {})
    if (runtime.get('simulation_only') is not True or
            runtime.get('operator_enabled') is not True or
            grounding.get('backend') != 'pretrained_chinese_encoder' or
            policy.get('enabled') is not True):
        return False
    commands = policy.get('commands', {})
    if not isinstance(commands, dict):
        return False
    expected = commands.get(text)
    if not isinstance(expected, str) or not expected:
        return False
    return object_id is None or expected == object_id


def preview_trial_target(runtime, semantic, request, preview, now_sim):
    """Return the exact visual ID for a bounded, same-case preview-confirmed trial.

    The manager loads its own preview artifact and consumes it once. This does
    not qualify the learned model or grant general execution permission.
    """
    import math
    grounding=semantic.get('object_grounding',{})
    policy=grounding.get('preview_trial',{})
    if (runtime.get('simulation_only')is not True or runtime.get('operator_enabled')is not True
        or semantic.get('mode')!='vision' or semantic.get('object_geometry')!='measured_point'
        or grounding.get('backend')!='pretrained_chinese_encoder' or policy.get('enabled')is not True):return None
    commands=policy.get('commands',[])
    if not isinstance(commands,list) or request.get('text')not in commands or request.get('dry_run',False)is not False:return None
    source=preview.get('request',{})
    if (preview.get('state')!='DRY_RUN_COMPLETE' or preview.get('disarmed')is not True
        or source.get('dry_run')is not True or source.get('text')!=request.get('text')
        or source.get('task_id')!=request.get('preview_task_id')):return None
    stamp=preview.get('finished_stamp');limit=policy.get('max_age_sim_s',5.)
    if any(type(v)not in(int,float)or not math.isfinite(v)for v in (stamp,limit,now_sim))or not 0<limit<=5. or not 0<=now_sim-stamp<=limit:return None
    row=preview.get('selected_object',{});key=row.get('object_id')
    if (row.get('source')!='vision' or row.get('geometry')!='measured_point' or row.get('class_name')!='box'
        or not isinstance(key,str)or not key.startswith('vision-map:')or preview.get('grounding',{}).get('object_id')!=key):return None
    goal=preview.get('goal',[])
    if len(goal)!=3 or not all(type(v)in(int,float)and math.isfinite(v)for v in goal):return None
    return key
