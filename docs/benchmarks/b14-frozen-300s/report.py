"""Generate the consolidated benchmark report from completed aggregate analysis."""
import argparse
from pathlib import Path
import json

from analyze import LABELS, POLICIES, ROOT, TIMEPOINTS


def fmt(v, digits=2):
    return '—' if v is None else f'{v:.{digits}f}'


def med(s, scope, k):
    r = s[scope][k]
    return f"{fmt(r['median'])} (n={r['n']})"


def count(data):
    return f"{data['success']}/{data['n']}"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=ROOT)
    root = parser.parse_args().root
    analysis = root/'analysis'
    data = json.loads((analysis/'summary.json').read_text())
    overall = data['overall']
    lines = [
        '# Frozen release B14 benchmark', '',
        'All 60 registered policy trials are included. The earlier 130-second comparison is separate.',
        'See [frozen manifest](manifest.json), [protocol](PROTOCOL.md), [trial CSV](results.csv), '
        '[raw logs](trials/), and [paired outcomes](analysis/paired-scenarios.csv).', '',
        '## Confirmation', '',
        '| Policy | Confirmed | Fraction | 95% Wilson interval |',
        '| --- | ---: | ---: | ---: |',
    ]
    for p in POLICIES:
        d = overall[p]
        lo, hi = d['wilson_95']
        lines.append(f"| {LABELS[p]} | {count(d)} | {d['rate']:.0%} | {lo:.1%}–{hi:.1%} |")
    lines += ['', '| Clutter level | Fixed | Nearest | NBV |', '| --- | ---: | ---: | ---: |']
    for level,d in data['clutter'].items():
        lines.append(f"| {level} | " + ' | '.join(count(d[p]) for p in POLICIES)+' |')
    lines += ['', '| Simulation seconds | Fixed | Nearest | NBV |', '| --- | ---: | ---: | ---: |']
    for t in TIMEPOINTS:
        lines.append(f"| {t} | "+' | '.join(count(data['cumulative_by_300s'][p][str(t)]) for p in POLICIES)+' |')
    lines += ['', '## Effort and execution', '',
        '| Policy | Elapsed, all (s) | Travel, all (m) | Confirmation time, successes (s) | Travel, successes (m) | Decision latency (ms) | RTF | Contact runs / audited |',
        '| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |']
    for p in POLICIES:
        d=overall[p]
        metrics=[med(d,a,k) for a,k in (
            ('all_trial','elapsed_sim_s'),('all_trial','actual_travel_m'),
            ('successful_only','time_to_confirmation_s'),('successful_only','actual_travel_m'),
            ('all_trial','median_decision_ms'),('all_trial','real_time_factor'))]
        lines.append('| '+' | '.join([LABELS[p],*metrics,f"{d['contact_runs']}/{d['contact_audited_runs']}"])+' |')
    lines += ['', 'All effort entries are medians. Failed trials with low travel remain failures. '
        'Successful-only summaries can compare different scenario subsets. Decision latency is a per-decision '
        'wall-clock measurement summarized by trial median. Travel is physical position integration over simulated time.', '',
        '## Paired comparison', '',
        '| Comparison | First only | Second only | Both | Neither | First minus second | Paired bootstrap 95% | Exact two-sided p |',
        '| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |']
    for match,d in data['paired'].items():
        b,a=match.split('_minus_')
        lo,hi=d['paired_bootstrap_95']
        lines.append(f"| {LABELS[b]} vs {LABELS[a]} | {d['b_only']} | {d['a_only']} | {d['both']} | "
                     f"{d['neither']} | {d['success_difference']:+.1%} | {lo:+.1%} to {hi:+.1%} | "
                     f"{d['exact_mcnemar_two_sided_p']:.3f} |")
    lines += ['', 'These paired contrasts are descriptive for 20 scenarios. Each clutter stratum contains '
        'five scenarios. Exact comparisons are unadjusted for multiplicity, and the bootstrap resamples whole scenarios. '
        'Clutter levels also differ in placement, orientation, and observability.', '',
        '## Failures and observation categories', '']
    for p in POLICIES:
        d=overall[p]
        lines.append(f"- **{LABELS[p]}** — "+(', '.join(f'{k}: {v}' for k,v in d['failed_only'].items()) or 'all trials confirmed'))
    lines += ['', 'Navigation failures, valid and invalid observations, replans, viewpoint changes, contact samples, '
              'localization errors, rooms visited and observability bins remain in the CSV and '
              '[analytical summary](analysis/summary.json).', '',
              '## Figures', '',
              '- [Confirmation and time thresholds](analysis/success.png) · [SVG](analysis/success.svg)',
              '- [Travel and duration](analysis/search-effort.png) · [SVG](analysis/search-effort.svg)',
              '- [Paired outcomes](analysis/paired-outcomes.png) · [SVG](analysis/paired-outcomes.svg)',
              '- [Decision overhead](analysis/overhead.png) · [SVG](analysis/overhead.svg)', '']
    (root/'REPORT.md').write_text('\n'.join(lines))


if __name__=='__main__':
    main()
