"""Pure reductions for the Phase 4C evaluator."""
import math
from statistics import median


CATEGORIES = {
    'hall-floor': 'open floor',
    'living-clutter': 'living room clutter',
    'coffee-surface': 'elevated coffee table',
    'dining-clutter': 'dining room clutter',
    'kitchen-clutter': 'kitchen clutter',
    'sofa-edge': 'under furniture',
    'under_sofa': 'under furniture',
    'behind': 'behind appliance',
}


def summarize(rows, truth, reference, **metadata):
    terminal = next((row for row in rows if row['kind'] == 'finished'), None)
    blocked = next((row for row in rows if row['kind'] == 'no_candidate'), {})
    results = [row for row in rows if row['kind'] == 'result']
    # Key by decision ID to tolerate duplicate trace rows in development logs.
    decisions = list({row['decision']: row for row in rows if row['kind'] == 'decision'
                      and row['selected_id'] is not None}.values())
    successful = [row for row in results if row['selected_id'] is not None
                  and row['navigation'] == 'succeeded']
    failure_states = ('failed', 'rejected', 'cancelled')
    replans = sum(row['navigation'] in failure_states and row['selected_id'] is not None
                  and later['selected_id'] is not None for row, later in zip(results, results[1:]))
    category = ('absent' if metadata.get('target') == 'none'
                else CATEGORIES.get(metadata.get('scenario')))
    result = dict(metadata, target_category=category, termination='incomplete', success=False)
    if terminal is None:
        return result
    start = next((row['sim_s'] for row in rows if row['kind'] == 'decision'),
                 terminal['sim_s'])
    points = [point for stamp, point in truth if start <= stamp <= terminal['sim_s']]
    distance = sum(math.dist(a, b) for a, b in zip(points, points[1:])) if len(points) > 1 else None
    confirmed = terminal['outcome'] == 'target_confirmed'
    estimate = next((row['observed_position'] for row in results
                     if row['observation'] == 'confirmed'), None)
    timings = [row['planning_ms'] for row in decisions]
    return dict(result, termination=terminal['outcome'], success=confirmed,
                attempts=terminal['attempts'], elapsed_sim_s=terminal['elapsed_sim_s'],
                actual_travel_m=distance, truth_samples=len(points),
                requested_movements=len(decisions), successful_movements=len(successful),
                navigation_failures=sum(row['navigation'] in failure_states
                                        for row in results),
                invalid_observations=sum(row['observation'] == 'invalid' for row in results),
                entropy=terminal['entropy'], unobserved_mass=terminal['unobserved_mass'],
                median_decision_ms=median(timings) if timings else None,
                localization_error_m=math.dist(estimate, reference)
                if estimate is not None and reference is not None else None,
                replans_after_navigation_failure=replans,
                shortlist_routes_rejected_by_live=sum(
                    row.get('shortlist_routes_rejected_by_live', 0) for row in decisions),
                selected_ids=[row['selected_id'] for row in decisions],
                live_exclusions=[row['candidate_headings_excluded_by_live'] for row in decisions],
                terminal_candidate_exclusions=blocked.get('excluded_by_live'),
                terminal_planning_ms=blocked.get('planning_ms'))
