"""Analyze complete B14 paired trials from the checkpoint CSV."""
import argparse
import csv
from collections import Counter
from itertools import combinations
import json
import math
from pathlib import Path
from statistics import median

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parent
POLICIES = ('fixed', 'nearest', 'nbv')
LABELS = dict(fixed='Fixed Route', nearest='Nearest Viewpoint', nbv='Bayesian NBV')
COLORS = dict(fixed='#666D78', nearest='#107C83', nbv='#AA5124')
TIMEPOINTS = (60, 120, 180, 240, 300)


def wilson(k, n, z=1.96):
    p = k/n
    d = 1+z*z/n
    m = (p+z*z/(2*n))/d
    h = z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))/d
    return [max(0,m-h), min(1,m+h)]


def number(row, key):
    raw = row.get(key)
    if raw in (None, ''):
        return None
    value = float(raw)
    return value if math.isfinite(value) else None


def values(rows, key):
    return [value for row in rows if (value := number(row,key)) is not None]


def median_stats(rows, key):
    vals = values(rows,key)
    return dict(n=len(vals), median=median(vals) if vals else None,
                min=min(vals) if vals else None, max=max(vals) if vals else None)


def rate(rows):
    k = sum(r['confirmed'] for r in rows)
    return dict(success=k,n=len(rows),rate=k/len(rows),wilson_95=wilson(k,len(rows)))


def cumulative(rows, seconds):
    k = sum(r['confirmed'] and number(r,'time_to_confirmation_s') <= seconds for r in rows)
    return dict(success=k,n=len(rows),rate=k/len(rows),wilson_95=wilson(k,len(rows)))


def stats(rows):
    confirmed = [r for r in rows if r['confirmed']]
    return dict(**rate(rows),
                all_trial={k:median_stats(rows,k) for k in
                           ('elapsed_sim_s','actual_travel_m','valid_observations',
                            'invalid_observations','navigation_failures','same_goal_replans',
                            'viewpoint_reselections','non_floor_contact_samples','median_decision_ms',
                            'median_localization_xy_m','real_time_factor','wall_runtime_s','rooms_visited')},
                successful_only={k:median_stats(confirmed,k) for k in
                                 ('time_to_confirmation_s','actual_travel_m','localization_error_m')},
                outcomes=Counter(r['termination'] for r in rows),
                failed_only=Counter(r['termination'] for r in rows if not r['confirmed']),
                navigation_failure_reasons=Counter(reason for r in rows
                    for reason in r['nav_reasons']),
                contact_runs=sum((number(r,'non_floor_contact_samples') or 0)>0 for r in rows),
                contact_audited_runs=len(values(rows,'non_floor_contact_samples')))


def paired(table):
    rng = np.random.default_rng(4813)
    ids = sorted({key for key,_ in table})
    output = {}
    for a,b in combinations(POLICIES,2):
        aa,bb = [table[key,a] for key in ids],[table[key,b] for key in ids]
        delta = np.asarray([int(y['confirmed'])-int(x['confirmed']) for x,y in zip(aa,bb)])
        a_only,b_only = int(sum(delta<0)),int(sum(delta>0))
        discordant = a_only+b_only
        p = (min(1., 2 * sum(math.comb(discordant,x) for x in range(min(a_only,b_only)+1))
                           / 2**discordant) if discordant else 1.)
        samples = rng.choice(delta, size=(10000,len(delta)), replace=True).mean(axis=1)
        both = [(x,y) for x,y in zip(aa,bb) if x['confirmed'] and y['confirmed']]
        shifts = {}
        for key in ('elapsed_sim_s','actual_travel_m','median_decision_ms'):
            for scope, pairs in [('all',list(zip(aa,bb))),('both_confirmed',both)]:
                diff = [number(y,key)-number(x,key) for x,y in pairs
                        if number(x,key) is not None and number(y,key) is not None]
                shifts[f'{scope}_{key}'] = dict(n=len(diff),median=median(diff) if diff else None)
        output[f'{b}_minus_{a}'] = dict(a_only=a_only,b_only=b_only,both=len(both),
                    neither=len(ids)-a_only-b_only-len(both),
                    success_difference=float(delta.mean()),
                    paired_bootstrap_95=np.quantile(samples,[.025,.975]).tolist(),
                    exact_mcnemar_two_sided_p=p, paired_differences=shifts)
    return output


def save(fig, out, label):
    fig.savefig(out/f'{label}.png', dpi=190, bbox_inches='tight')
    fig.savefig(out/f'{label}.svg', bbox_inches='tight')
    plt.close(fig)


def make_figures(out, table, subsets, summary):
    plt.rcParams.update({'font.size':10, 'axes.spines.top':False,'axes.spines.right':False,
                         'axes.grid':True,'axes.axisbelow':True,'grid.alpha':.22})
    fig, axes = plt.subplots(1,3,figsize=(14,4),layout='constrained')
    for i,p in enumerate(POLICIES):
        s = summary['overall'][p]
        y = s['rate']
        lo,hi = s['wilson_95']
        axes[0].bar(i,y,color=COLORS[p],alpha=.85)
        axes[0].errorbar(i,y,yerr=[[y-lo],[hi-y]],color='#22262C',capsize=4)
        axes[0].annotate(f"{s['success']}/{s['n']}",(i,hi+.035),ha='center')
        for level in range(4):
            s=summary['clutter'][str(level)][p]
            x=level+(i-1)*.22
            axes[1].bar(x,s['rate'],width=.20,color=COLORS[p])
            axes[1].annotate(str(s['success']),(x,s['rate']+.035),ha='center',fontsize=9)
        seq=summary['cumulative_by_300s'][p]
        events=sorted(number(r,'time_to_confirmation_s') for r in subsets[p] if r['confirmed']
                      and number(r,'time_to_confirmation_s')<=300)
        xs=[0,*events,300]
        ys=[*(i/len(subsets[p]) for i in range(len(events)+1)),len(events)/len(subsets[p])]
        axes[2].step(xs,ys,where='post',color=COLORS[p],label=LABELS[p])
        axes[2].scatter(TIMEPOINTS,[seq[str(s)]['rate'] for s in TIMEPOINTS],color=COLORS[p],s=16)
    axes[0].set(title='Overall terminal confirmation',ylabel='Confirmed fraction',ylim=(0,1.16),
               xticks=range(3),xticklabels=['Fixed','Nearest','NBV'])
    axes[1].set(title='Confirmed by clutter level (5 each)',xlabel='Clutter level',ylim=(0,1.14), xticks=range(4))
    axes[2].set(title='Confirmation by simulation time',xlabel='Simulation seconds',ylim=(0,1.05),xlim=(0,300))
    axes[2].legend(frameon=False,fontsize=8,loc='upper left')
    fig.suptitle('B14 frozen held-out benchmark  |  20 paired scenarios',fontsize=15)
    save(fig,out,'success')

    fig,axes=plt.subplots(2,2,figsize=(10,7),layout='constrained')
    for ax,key,label,only in zip(axes.flat,
        ('elapsed_sim_s','actual_travel_m','time_to_confirmation_s','actual_travel_m'),
        ('Elapsed simulation time (s)','Actual travel (m)','Time to confirmation (s)','Actual travel (m)'),
        (False,False,True,True)):
        for index,p in enumerate(POLICIES):
            for n,row in enumerate(subsets[p]):
                v=number(row,key)
                if v is None or (only and not row['confirmed']):
                    continue
                ax.scatter(index+((n%5)-2)*.027,v,color=COLORS[p],
                           alpha=.7,marker='o' if row['confirmed'] else 'x')
        ax.set(xticks=range(3),xticklabels=['Fixed','Nearest','NBV'],ylabel=label,
               title='Confirmed trials only' if only else 'All trials with a recorded measurement')
    fig.suptitle('Search effort  |  circle = confirmed, cross = unconfirmed',fontsize=15)
    save(fig,out,'search-effort')

    ids=sorted({key for key,_ in table})
    fig,ax=plt.subplots(figsize=(10,3),layout='constrained')
    z=np.array([[table[s,p]['confirmed'] for s in ids] for p in POLICIES])
    ax.imshow(z,cmap=matplotlib.colors.ListedColormap(['#DADCE0','#197A61']),aspect='auto')
    ax.set(xticks=range(len(ids)),xticklabels=ids,yticks=range(3),yticklabels=[LABELS[p] for p in POLICIES],
           title='Paired outcomes by scenario  |  green = confirmed')
    ax.tick_params(axis='x',rotation=45,labelsize=8)
    ax.grid(False)
    save(fig,out,'paired-outcomes')

    fig,axes=plt.subplots(1,2,figsize=(10,4),layout='constrained')
    for p in POLICIES:
        for row in subsets[p]:
            x,y=number(row,'actual_travel_m'),number(row,'median_decision_ms')
            if x is not None and y is not None:
                axes[0].scatter(x,y,color=COLORS[p],marker='o' if row['confirmed'] else 'x',alpha=.7)
            x,y=number(row,'elapsed_sim_s'),number(row,'real_time_factor')
            if x is not None and y is not None:
                axes[1].scatter(x,y,color=COLORS[p],marker='o' if row['confirmed'] else 'x',alpha=.7)
        axes[0].scatter([],[],color=COLORS[p],label=LABELS[p])
    axes[0].set(xlabel='Actual travel (m)',ylabel='Trial median decision time (ms)',
                title='Decision compute versus movement')
    axes[1].set(xlabel='Search duration (simulation s)',ylabel='Simulation / wall time',
                title='Real-time factor')
    axes[0].legend(frameon=False,fontsize=8)
    save(fig,out,'overhead')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,default=ROOT)
    root=parser.parse_args().root
    with (root/'results.csv').open() as stream:
        rows=list(csv.DictReader(stream))
    manifest=json.loads((root/'manifest.json').read_text())
    keys={(s['id'],p) for s in manifest['scenarios'] for p in s['order']}
    assert len(rows)==60 and {(r['scenario'],r['policy']) for r in rows}==keys, 'Incomplete or duplicate pairs'
    for row in rows:
        row['confirmed']=row['success']=='True'
        row['nav_reasons']=json_like_list(row.get('navigation_failure_reasons'))
        row['rooms_visited']=str(len(set(json_like_list(row.get('room_sequence')))-{'hallway'})) if row.get('room_sequence') else ''
    table={(r['scenario'],r['policy']):r for r in rows}
    subsets={p:[r for r in rows if r['policy']==p] for p in POLICIES}
    summary=dict(overall={p:stats(r) for p,r in subsets.items()},
        clutter={str(i):{p:rate([r for r in subsets[p] if int(r['level'])==i]) for p in POLICIES} for i in range(4)},
        cumulative_by_300s={p:{str(t):cumulative(r,t) for t in TIMEPOINTS} for p,r in subsets.items()},
        paired=paired(table),
        observability={category:{p:rate([r for r in subsets[p] if r['observability']==category])
                       for p in POLICIES} for category in sorted({r['observability'] for r in rows})},
        wall_time_sum_s=sum(values(rows,'wall_runtime_s')),
        definitions=dict(cumulative='Observed confirmations by deadline over all 20 planned trials per policy',
            uncertainty='Marginal Wilson intervals and scenario-paired bootstrap differences; exact unadjusted McNemar tests are descriptive',
            contact='Number of audited non-floor contact samples; missing contact telemetry is unknown',
            decision_latency='Median of per-trial medians, rather than treating decisions as independent trials'))
    out=root/'analysis'
    out.mkdir(exist_ok=True)
    (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    with (out/'paired-scenarios.csv').open('w',newline='') as stream:
        fields=['scenario','level','observability']+[f'{p}_{k}' for p in POLICIES for k in
                  ('confirmed','termination','elapsed_sim_s','actual_travel_m','median_decision_ms','room_sequence')]
        writer=csv.DictWriter(stream,fields)
        writer.writeheader()
        for s in manifest['scenarios']:
            key=s['id']
            row=dict(scenario=key,level=s['level'],observability=s['difficulty'])
            for p in POLICIES:
                row.update({f'{p}_{k}':table[key,p].get(k,'') for k in
                            ('confirmed','termination','elapsed_sim_s','actual_travel_m','median_decision_ms','room_sequence')})
            writer.writerow(row)
    make_figures(out,table,subsets,summary)
    print('Analyzed all 60 trials')


def json_like_list(text):
    # Checkpoint CSV serializes Python lists using str(list).
    import ast
    return ast.literal_eval(text) if text else []


if __name__=='__main__':
    main()
