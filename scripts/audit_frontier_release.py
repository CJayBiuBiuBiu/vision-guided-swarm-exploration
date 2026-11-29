"""Check the candidate pool, release gate and assignments against trace records."""

import math


def audit_frontier_release(run, events, directory):
    from recovery_memory import FRONTIER_RELEASE_RADIUS_M, FrontierReleaseGate

    def require(condition, message):
        if not condition:
            raise ValueError(f"{message} in {directory}")

    mode = run["frontier_release_mode"]
    require([event["mode"] for event in events if event["event"] == "frontier_release_mode"] == [mode],
            "Frontier release mode differs")
    gate = FrontierReleaseGate()
    last_pool = None
    release_steps = recovered_assignments = 0
    starved_s = opportunities_s = applied_s = 0.0
    for event in events:
        kind = event["event"]
        if kind == "assigned" and last_pool is not None and last_pool["applied"]:
            require(event["selected_xy"] in last_pool["narrow_xy"], "Assignment outside reopened candidates")
            recovered_assignments += 1
        if kind != "frontier_pool":
            continue
        now = event["control_stamp"]
        starved = event["standard_candidates"] == 0 and event["standard_points"] < event["raw_points"]
        ready = gate.update(now, starved)
        if last_pool is not None:
            elapsed = now - last_pool["control_stamp"]
            require(elapsed >= 0, "Candidate pool time moved backwards")
            if elapsed <= 1.0:
                starved_s += elapsed * (last_pool["standard_candidates"] == 0 and
                                         last_pool["standard_points"] < last_pool["raw_points"])
                opportunities_s += elapsed * bool(last_pool["narrow_xy"])
                applied_s += elapsed * last_pool["applied"]
        require((event["raw_xy"] is not None) == ready, "Frontier starvation gate timing differs")
        if ready:
            distances = {tuple(point): min(math.dist(point, center) for center in event["failure_centers"])
                         for point in event["raw_xy"]}
            accepted = {point for point, distance in distances.items() if distance >= FRONTIER_RELEASE_RADIUS_M}
            expect = sum(distance >= 1.8 for distance in distances.values())
            require(len(distances) == event["raw_points"] and len(accepted) == event["narrow_points"]
                    and expect == event["standard_points"] and
                    len(event["narrow_xy"]) == event["narrow_candidates"] and
                    all(tuple(point) in accepted for point in event["narrow_xy"]),
                    "Frontier pool does not match blacklist geometry")
        applied = mode == "narrow" and ready and event["narrow_candidates"] > 0
        require(event["applied"] == applied, "Unexpected frontier release")
        release_steps += applied
        last_pool = event
    require(last_pool is not None, "Missing candidate pools")
    return dict(frontier_starved_s=round(starved_s, 6), frontier_release_opportunity_s=round(opportunities_s, 6),
                frontier_release_applied_s=round(applied_s, 6), frontier_release_steps=release_steps,
                frontier_release_assignments=recovered_assignments)
