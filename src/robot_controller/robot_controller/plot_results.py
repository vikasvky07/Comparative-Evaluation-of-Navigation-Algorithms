
import os, csv, glob
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
 
LOG_DIR   = os.path.expanduser('~/robot_ws/logs')
WAYPOINTS = [(0.0,0.0),(8.0,10.0),(16.0,-10.0),(24.0,9.0),(29.0,-10.0)]
IDEAL_LEN = sum(
    np.sqrt((WAYPOINTS[i+1][0]-WAYPOINTS[i][0])**2+(WAYPOINTS[i+1][1]-WAYPOINTS[i][1])**2)
    for i in range(len(WAYPOINTS)-1))
 
# Algorithm groups for separate comparison plots
GROUP1 = ['P_only','PI_only','PD_only','PID_basic','PID_ZN','PID_AutoTuned']
GROUP2 = ['PID_AutoTuned','Fuzzy_PID','DWA','MPC']
RUN_ORDER = GROUP1 + ['Fuzzy_PID','DWA','MPC']
 
COLORS = {
    'P_only':       '#E74C3C',
    'PI_only':      '#E67E22',
    'PD_only':      '#F1C40F',
    'PID_basic':    '#2ECC71',
    'PID_ZN':       '#1ABC9C',
    'PID_AutoTuned':'#3498DB',
    'Fuzzy_PID':    '#9B59B6',
    'DWA':          '#E91E63',
    'MPC':          '#0D47A1',
}
DEFAULT_COLOR = '#7F8C8D'
 
def get_color(label):
    for k,v in COLORS.items():
        if k.lower() in label.lower():
            return v
    return DEFAULT_COLOR
 
def load_csv(fp):
    d = {k:[] for k in ['time','distance_error','heading_error',
                         'linear_vel','angular_vel','path_length',
                         'obstacle_count','front_obstacle_dist']}
    d['run_label'] = ''
    with open(fp,'r') as f:
        for row in csv.DictReader(f):
            try:
                d['time'].append(float(row['time']))
                d['distance_error'].append(float(row['distance_error']))
                d['heading_error'].append(float(row['heading_error']))
                d['linear_vel'].append(float(row['linear_vel']))
                d['angular_vel'].append(float(row['angular_vel']))
                d['path_length'].append(float(row['path_length']))
                d['obstacle_count'].append(int(row.get('obstacle_count',0)))
                d['front_obstacle_dist'].append(float(row.get('front_obstacle_dist',10)))
                if not d['run_label'] and row.get('run_label'):
                    d['run_label'] = row['run_label']
            except: continue
    return {k: np.array(v) if isinstance(v,list) else v for k,v in d.items()}
 
def metrics(d):
    t,dist,head,lv,av,pl,obs = (d['time'],d['distance_error'],d['heading_error'],
        d['linear_vel'],d['angular_vel'],d['path_length'],d['obstacle_count'])
    if len(t)<10: return {}
    final_path = float(pl[-1]) if len(pl) else 1.0
    eff = IDEAL_LEN/final_path*100 if final_path>0 else 0.0
 
    ttg = float(t[-1])
    for i,v in enumerate(dist):
        if v<0.3: ttg=float(t[i]); break
 
    last = int(len(dist)*0.8)
    hc   = head - np.mean(head)
    osc  = int(np.sum((hc[:-1]*hc[1:])<0))
    increases = [dist[i]-dist[i-1] for i in range(1,len(dist)) if dist[i]>dist[i-1]+0.5]
 
    # Rise time — time to reduce error by 90%
    init = float(dist[0]) if len(dist) else 1.0
    rise = ttg
    for i,v in enumerate(dist):
        if v < init*0.1: rise=float(t[i]); break
 
    # Settling time
    settle = ttg
    for i in range(len(dist)-20):
        if np.all(dist[i:i+20]<0.5): settle=float(t[i]); break
 
    return {
        'time_to_goal':   round(ttg,2),
        'rise_time':      round(rise,2),
        'settling_time':  round(settle,2),
        'overshoot':      round(float(np.mean(increases)) if increases else 0.0, 3),
        'sse':            round(float(np.mean(dist[last:])),4),
        'oscillations':   osc,
        'linear_smooth':  round(float(np.var(lv)),5),
        'angular_smooth': round(float(np.var(av)),4),
        'stability':      round(float(np.std(dist[last:])),4),
        'efficiency':     round(eff,1),
        'obstacle_count': int(obs[-1]) if len(obs) else 0,
        'avg_speed':      round(float(np.mean(lv[lv>0.05])) if np.any(lv>0.05) else 0.0,3),
        'actual_path':    round(final_path,2),
        'ideal_path':     round(IDEAL_LEN,2),
    }
 
def sort_runs(runs):
    ordered = [n for n in RUN_ORDER if n in runs]
    return ordered + [n for n in runs if n not in ordered]
 
def bar_chart(ax, labels, values, title, ylabel, colors, fmt='{:.1f}', annotate=True):
    bars = ax.bar(labels, values, color=colors, alpha=0.88, edgecolor='k', linewidth=0.5)
    ax.set_title(title, fontsize=12, fontweight='bold')
    ax.set_ylabel(ylabel); ax.grid(alpha=0.3, axis='y')
    ax.tick_params(axis='x', rotation=20)
    if annotate:
        for b,v in zip(bars,values):
            ax.text(b.get_x()+b.get_width()/2, b.get_height()+ax.get_ylim()[1]*0.01,
                    fmt.format(v), ha='center', fontsize=9, fontweight='bold')
 
def group_labels(ax, n1, n2, labels):
    """Draw group bracket labels under x-axis"""
    ticks = list(range(len(labels)))
    if n1 > 0:
        ax.axvline(x=n1-0.5, color='gray', ls='--', alpha=0.5)
    if n2 > 0 and n1+n2 < len(labels):
        ax.axvline(x=n1+n2-0.5, color='gray', ls='--', alpha=0.5)
 
def plot_all():
    files = sorted(glob.glob(os.path.join(LOG_DIR,'*.csv')))
    if not files: print('No CSV files found!'); return
 
    all_data={}; all_metrics={}
    for fp in files:
        d = load_csv(fp)
        if len(d['time'])<10: continue
        lbl = d['run_label'] or os.path.basename(fp).rsplit('_',1)[0]
        if lbl not in all_data or len(d['time'])>len(all_data[lbl]['time']):
            all_data[lbl]=d; all_metrics[lbl]=metrics(d)
 
    if not all_data: print('No valid data!'); return
    labels  = sort_runs(list(all_data.keys()))
    colors  = [get_color(l) for l in labels]
    g1_lbls = [l for l in labels if l in GROUP1]
    g2_lbls = [l for l in labels if l in GROUP2]
    g1_col  = [get_color(l) for l in g1_lbls]
    g2_col  = [get_color(l) for l in g2_lbls]
 
    print(f'Loaded {len(labels)} runs: {labels}')
    print(f'Ideal path: {IDEAL_LEN:.2f}m')
 
    # ── 01: Distance Error — ALL algorithms ──────────────────────
    fig,ax=plt.subplots(figsize=(15,6))
    fig.suptitle('Distance Error to Waypoint Over Time — All Algorithms',fontsize=14,fontweight='bold')
    for l in labels:
        d=all_data[l]
        ax.plot(d['time'],d['distance_error'],color=get_color(l),label=l,lw=1.8,alpha=0.85)
    ax.axhline(y=0.3,color='k',ls='--',alpha=0.4,label='Goal threshold (0.3m)')
    ax.set_xlabel('Time (s)'); ax.set_ylabel('Distance Error (m)')
    ax.legend(fontsize=9,ncol=3); ax.grid(alpha=0.3)
    plt.tight_layout()
    plt.savefig(os.path.join(LOG_DIR,'01_error_all.png'),dpi=150,bbox_inches='tight')
    print('Saved: 01_error_all.png'); plt.close()
 
    # ── 02: Distance Error — Comparison 1 (PID family) ───────────
    if g1_lbls:
        fig,ax=plt.subplots(figsize=(14,6))
        fig.suptitle('Comparison 1 — Distance Error: PID Family',fontsize=14,fontweight='bold')
        for l in g1_lbls:
            d=all_data[l]
            ax.plot(d['time'],d['distance_error'],color=get_color(l),label=l,lw=2,alpha=0.9)
        ax.axhline(y=0.3,color='k',ls='--',alpha=0.4,label='Goal threshold')
        ax.set_xlabel('Time (s)'); ax.set_ylabel('Distance Error (m)')
        ax.legend(fontsize=10); ax.grid(alpha=0.3)
        plt.tight_layout()
        plt.savefig(os.path.join(LOG_DIR,'02_error_comp1.png'),dpi=150,bbox_inches='tight')
        print('Saved: 02_error_comp1.png'); plt.close()
 
    # ── 03: Distance Error — Comparison 2 (Advanced) ─────────────
    if g2_lbls:
        fig,ax=plt.subplots(figsize=(14,6))
        fig.suptitle('Comparison 2 — Distance Error: Advanced Algorithms',fontsize=14,fontweight='bold')
        for l in g2_lbls:
            d=all_data[l]
            ax.plot(d['time'],d['distance_error'],color=get_color(l),label=l,lw=2,alpha=0.9)
        ax.axhline(y=0.3,color='k',ls='--',alpha=0.4,label='Goal threshold')
        ax.set_xlabel('Time (s)'); ax.set_ylabel('Distance Error (m)')
        ax.legend(fontsize=10); ax.grid(alpha=0.3)
        plt.tight_layout()
        plt.savefig(os.path.join(LOG_DIR,'03_error_comp2.png'),dpi=150,bbox_inches='tight')
        print('Saved: 03_error_comp2.png'); plt.close()
 
    # ── 04: Time to Goal — ALL ────────────────────────────────────
    fig,ax=plt.subplots(figsize=(13,6))
    ttgs=[all_metrics[l]['time_to_goal'] for l in labels]
    bars=ax.bar(labels,ttgs,color=colors,alpha=0.88,edgecolor='k',lw=0.5)
    ax.set_title('Time to Reach Final Goal — All Algorithms',fontsize=13,fontweight='bold')
    ax.set_xlabel('Algorithm'); ax.set_ylabel('Time (s)'); ax.grid(alpha=0.3,axis='y')
    for b,v in zip(bars,ttgs): ax.text(b.get_x()+b.get_width()/2,b.get_height()+1,f'{v:.1f}s',ha='center',fontsize=9,fontweight='bold')
    if g1_lbls and g2_lbls: ax.axvline(x=len(g1_lbls)-0.5,color='gray',ls='--',alpha=0.5)
    plt.xticks(rotation=20); plt.tight_layout()
    plt.savefig(os.path.join(LOG_DIR,'04_time_all.png'),dpi=150,bbox_inches='tight')
    print('Saved: 04_time_all.png'); plt.close()
 
    # ── 05: Path Efficiency — ALL ─────────────────────────────────
    fig,ax=plt.subplots(figsize=(13,6))
    effs=[all_metrics[l]['efficiency'] for l in labels]
    bars=ax.bar(labels,effs,color=colors,alpha=0.88,edgecolor='k',lw=0.5)
    ax.axhline(y=100,color='green',ls='--',alpha=0.6,label=f'Ideal={IDEAL_LEN:.1f}m (100%)')
    ax.set_title('Path Efficiency — All Algorithms',fontsize=13,fontweight='bold')
    ax.set_xlabel('Algorithm'); ax.set_ylabel('Efficiency %'); ax.set_ylim(0,115)
    ax.legend(); ax.grid(alpha=0.3,axis='y')
    for b,v in zip(bars,effs): ax.text(b.get_x()+b.get_width()/2,b.get_height()+0.5,f'{v:.1f}%',ha='center',fontsize=9,fontweight='bold')
    if g1_lbls and g2_lbls: ax.axvline(x=len(g1_lbls)-0.5,color='gray',ls='--',alpha=0.5)
    plt.xticks(rotation=20); plt.tight_layout()
    plt.savefig(os.path.join(LOG_DIR,'05_efficiency_all.png'),dpi=150,bbox_inches='tight')
    print('Saved: 05_efficiency_all.png'); plt.close()
 
    # ── 06: Velocity Profiles — ALL ───────────────────────────────
    fig,axes=plt.subplots(2,1,figsize=(15,10))
    fig.suptitle('Velocity Profiles — All Algorithms',fontsize=14,fontweight='bold')
    for l in labels:
        d=all_data[l]
        axes[0].plot(d['time'],d['linear_vel'],color=get_color(l),label=l,lw=1.5,alpha=0.8)
        axes[1].plot(d['time'],d['angular_vel'],color=get_color(l),label=l,lw=1.2,alpha=0.7)
    for ax,title,ylabel in zip(axes,['Linear Velocity','Angular Velocity'],['m/s','rad/s']):
        ax.set_title(title); ax.set_xlabel('Time (s)'); ax.set_ylabel(ylabel)
        ax.legend(fontsize=9,ncol=3); ax.grid(alpha=0.3)
    plt.tight_layout()
    plt.savefig(os.path.join(LOG_DIR,'06_velocity_all.png'),dpi=150,bbox_inches='tight')
    print('Saved: 06_velocity_all.png'); plt.close()
 
    # ── 07: Velocity Smoothness ───────────────────────────────────
    fig,axes=plt.subplots(1,2,figsize=(14,6))
    fig.suptitle('Motion Smoothness (Velocity Variance — Lower = Smoother)',fontsize=13,fontweight='bold')
    for ax,(key,title) in zip(axes,[
        ('linear_smooth','Linear Velocity Variance'),
        ('angular_smooth','Angular Velocity Variance')]):
        vals=[all_metrics[l][key] for l in labels]
        bars=ax.bar(labels,vals,color=colors,alpha=0.88,edgecolor='k',lw=0.5)
        ax.set_title(title); ax.grid(alpha=0.3,axis='y'); ax.tick_params(axis='x',rotation=20)
        for b,v in zip(bars,vals): ax.text(b.get_x()+b.get_width()/2,b.get_height(),f'{v:.4f}',ha='center',fontsize=8,fontweight='bold',va='bottom')
    plt.tight_layout()
    plt.savefig(os.path.join(LOG_DIR,'07_smoothness.png'),dpi=150,bbox_inches='tight')
    print('Saved: 07_smoothness.png'); plt.close()
 
    # ── 08: Obstacle Encounters + Stability ──────────────────────
    fig,axes=plt.subplots(1,2,figsize=(14,6))
    fig.suptitle('Obstacle Avoidance & Trajectory Stability',fontsize=13,fontweight='bold')
    for ax,(key,title,fmt) in zip(axes,[
        ('obstacle_count','Obstacle Encounters (Lower = Safer)','{:.0f}'),
        ('stability','Trajectory Stability — StdDev (Lower = Smoother)','{:.3f}')]):
        vals=[all_metrics[l][key] for l in labels]
        bars=ax.bar(labels,vals,color=colors,alpha=0.88,edgecolor='k',lw=0.5)
        ax.set_title(title,fontsize=11); ax.grid(alpha=0.3,axis='y'); ax.tick_params(axis='x',rotation=20)
        for b,v in zip(bars,vals): ax.text(b.get_x()+b.get_width()/2,b.get_height(),fmt.format(v),ha='center',fontsize=9,fontweight='bold',va='bottom')
    plt.tight_layout()
    plt.savefig(os.path.join(LOG_DIR,'08_avoidance.png'),dpi=150,bbox_inches='tight')
    print('Saved: 08_avoidance.png'); plt.close()
 
    # ── 09: Stability Metrics ─────────────────────────────────────
    fig,axes=plt.subplots(1,3,figsize=(16,6))
    fig.suptitle('Stability Metrics — All Algorithms',fontsize=13,fontweight='bold')
    for ax,(key,title) in zip(axes,[
        ('oscillations','Heading Oscillations\n(Lower = Smoother)'),
        ('overshoot','Average Overshoot (m)\n(Lower = More Precise)'),
        ('sse','Steady State Error (m)\n(Lower = More Accurate)')]):
        vals=[all_metrics[l][key] for l in labels]
        ax.bar(labels,vals,color=colors,alpha=0.88,edgecolor='k',lw=0.5)
        ax.set_title(title,fontsize=11); ax.grid(alpha=0.3,axis='y'); ax.tick_params(axis='x',rotation=20)
        for i,(v) in enumerate(vals): ax.text(i,v,f'{v:.3f}',ha='center',fontsize=8,fontweight='bold',va='bottom')
    plt.tight_layout()
    plt.savefig(os.path.join(LOG_DIR,'09_stability.png'),dpi=150,bbox_inches='tight')
    print('Saved: 09_stability.png'); plt.close()
 
    # ── 10: Heading Error Over Time ───────────────────────────────
    fig,ax=plt.subplots(figsize=(15,5))
    for l in labels:
        d=all_data[l]
        ax.plot(d['time'],d['heading_error'],color=get_color(l),label=l,lw=1.2,alpha=0.75)
    ax.set_title('Heading Error Over Time — All Algorithms',fontsize=13,fontweight='bold')
    ax.set_xlabel('Time (s)'); ax.set_ylabel('Heading Error (rad)')
    ax.legend(fontsize=9,ncol=3); ax.grid(alpha=0.3); ax.axhline(0,color='k',lw=0.8,alpha=0.4)
    plt.tight_layout()
    plt.savefig(os.path.join(LOG_DIR,'10_heading_error.png'),dpi=150,bbox_inches='tight')
    print('Saved: 10_heading_error.png'); plt.close()
 
    # ── 11: Avg Speed Comparison ──────────────────────────────────
    fig,ax=plt.subplots(figsize=(13,6))
    speeds=[all_metrics[l]['avg_speed'] for l in labels]
    bars=ax.bar(labels,speeds,color=colors,alpha=0.88,edgecolor='k',lw=0.5)
    ax.set_title('Average Navigation Speed — All Algorithms',fontsize=13,fontweight='bold')
    ax.set_xlabel('Algorithm'); ax.set_ylabel('Avg Speed (m/s)'); ax.grid(alpha=0.3,axis='y')
    for b,v in zip(bars,speeds): ax.text(b.get_x()+b.get_width()/2,b.get_height()+0.002,f'{v:.3f}',ha='center',fontsize=9,fontweight='bold')
    plt.xticks(rotation=20); plt.tight_layout()
    plt.savefig(os.path.join(LOG_DIR,'11_avg_speed.png'),dpi=150,bbox_inches='tight')
    print('Saved: 11_avg_speed.png'); plt.close()
 
    # ── 12: Comp 1 — Combined bar chart (time + efficiency) ───────
    if len(g1_lbls) >= 2:
        fig,axes=plt.subplots(1,2,figsize=(14,6))
        fig.suptitle('Comparison 1 — PID Family: Time vs Efficiency',fontsize=13,fontweight='bold')
        bar_chart(axes[0],g1_lbls,[all_metrics[l]['time_to_goal'] for l in g1_lbls],
                  'Time to Goal (s)','Time (s)',g1_col)
        bar_chart(axes[1],g1_lbls,[all_metrics[l]['efficiency'] for l in g1_lbls],
                  'Path Efficiency (%)','%',g1_col,fmt='{:.1f}%')
        axes[1].axhline(y=100,color='green',ls='--',alpha=0.5)
        plt.tight_layout()
        plt.savefig(os.path.join(LOG_DIR,'12_comp1_summary.png'),dpi=150,bbox_inches='tight')
        print('Saved: 12_comp1_summary.png'); plt.close()
 
    # ── 13: Comp 2 — Combined bar chart ───────────────────────────
    if len(g2_lbls) >= 2:
        fig,axes=plt.subplots(1,2,figsize=(14,6))
        fig.suptitle('Comparison 2 — Advanced Algorithms: Time vs Efficiency',fontsize=13,fontweight='bold')
        bar_chart(axes[0],g2_lbls,[all_metrics[l]['time_to_goal'] for l in g2_lbls],
                  'Time to Goal (s)','Time (s)',g2_col)
        bar_chart(axes[1],g2_lbls,[all_metrics[l]['efficiency'] for l in g2_lbls],
                  'Path Efficiency (%)','%',g2_col,fmt='{:.1f}%')
        axes[1].axhline(y=100,color='green',ls='--',alpha=0.5)
        plt.tight_layout()
        plt.savefig(os.path.join(LOG_DIR,'13_comp2_summary.png'),dpi=150,bbox_inches='tight')
        print('Saved: 13_comp2_summary.png'); plt.close()
 
    # ── 14: Radar / Spider Chart ──────────────────────────────────
    try:
        cats = ['Efficiency','Speed','Smoothness','Obs Safety','Accuracy']
        n_cats = len(cats)
        angles = [n/float(n_cats)*2*np.pi for n in range(n_cats)] + [0]
        fig,ax = plt.subplots(figsize=(10,10), subplot_kw=dict(polar=True))
        ax.set_theta_offset(np.pi/2); ax.set_theta_direction(-1)
        ax.set_thetagrids(np.degrees(angles[:-1]), cats, fontsize=12)
 
        for l in labels:
            m=all_metrics[l]
            if not m: continue
            max_eff=120; max_spd=0.5; max_osc=500; max_obs=20; max_sse=5
            vals=[
                min(m['efficiency']/max_eff,1.0),
                min(m['avg_speed']/max_spd,1.0),
                max(0,1-m['angular_smooth']/0.5),
                max(0,1-m['obstacle_count']/max_obs),
                max(0,1-m['sse']/max_sse),
            ]
            vals += [vals[0]]
            ax.plot(angles, vals, color=get_color(l), lw=2, label=l)
            ax.fill(angles, vals, color=get_color(l), alpha=0.08)
 
        ax.set_ylim(0,1); ax.set_yticks([0.25,0.5,0.75,1.0])
        ax.set_yticklabels(['25%','50%','75%','100%'],fontsize=8)
        ax.set_title('Algorithm Performance Radar Chart\n(Higher = Better)',
                     fontsize=13,fontweight='bold',pad=20)
        ax.legend(loc='upper right',bbox_to_anchor=(1.35,1.15),fontsize=10)
        plt.tight_layout()
        plt.savefig(os.path.join(LOG_DIR,'14_radar.png'),dpi=150,bbox_inches='tight')
        print('Saved: 14_radar.png'); plt.close()
    except Exception as e:
        print(f'Radar chart skipped: {e}')
 
    # ── 15: Summary Table ─────────────────────────────────────────
    fig,ax=plt.subplots(figsize=(20,max(4,len(labels)*0.75+2)))
    ax.axis('off')
    cols=['Algorithm','Time(s)','Path(m)','Eff%','Obstacles','Rise(s)',
          'Settle(s)','SSE','Ang.Var','AvgSpd','Goal']
    rows=[]
    for l in labels:
        m=all_metrics[l]
        if not m: continue
        rows.append([
            l, m['time_to_goal'], m['actual_path'], f"{m['efficiency']:.1f}%",
            m['obstacle_count'], m['rise_time'], m['settling_time'],
            f"{m['sse']:.4f}", f"{m['angular_smooth']:.4f}",
            f"{m['avg_speed']:.3f}", '✓' if m['sse']<0.5 else '✗'
        ])
    t=ax.table(cellText=rows,colLabels=cols,loc='center',cellLoc='center')
    t.auto_set_font_size(False); t.set_fontsize(10); t.scale(1.1,2.0)
    for j in range(len(cols)):
        t[0,j].set_facecolor('#1565C0'); t[0,j].set_text_props(color='white',fontweight='bold')
    for i in range(1,len(rows)+1):
        fc='#E3F2FD' if i%2==0 else 'white'
        for j in range(len(cols)): t[i,j].set_facecolor(fc)
    ax.set_title(f'Complete Performance Summary Table  |  Ideal Path: {IDEAL_LEN:.2f}m',
                 fontsize=13,fontweight='bold',pad=15)
    plt.tight_layout()
    plt.savefig(os.path.join(LOG_DIR,'15_summary_table.png'),dpi=150,bbox_inches='tight')
    print('Saved: 15_summary_table.png'); plt.close()
 
    # Terminal summary
    print(f'\nIdeal path: {IDEAL_LEN:.2f}m')
    print(f'{"Algorithm":<16} {"Time":>7} {"Path":>7} {"Eff%":>6} {"Obs":>5} {"AngVar":>8} {"SSE":>7}')
    print('-'*65)
    for l in labels:
        m=all_metrics.get(l,{})
        if not m: continue
        print(f'{l:<16} {m["time_to_goal"]:>6.1f}s {m["actual_path"]:>6.1f}m '
              f'{m["efficiency"]:>5.1f}% {m["obstacle_count"]:>5} '
              f'{m["angular_smooth"]:>8.4f} {m["sse"]:>7.4f}')
    print(f'\nAll graphs saved to: {LOG_DIR}')
 
if __name__=='__main__': plot_all()
