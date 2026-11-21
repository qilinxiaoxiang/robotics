import json, collections, sys
rows=[json.loads(l) for l in open(sys.argv[1])]
print(len(rows), "rows; errors:", sum('err' in r for r in rows), [r['err'][-150:] for r in rows if 'err' in r][:2])
T=collections.defaultdict(dict)
for r in rows:
    if 'err' in r: continue
    T[(r['policy'],r['k'],r['b'])][('R' if r['vtheta']<0 else 'L', r['walk_s'])]=r
tgt=dict(R2=-40,R6=-43,L2=33,L6=65)
for pol in ("walk61","t3bt_a"):
    print("\n==",pol,"  k     b   | R2s   R6s  back | L2s   L6s  back | fell  jumps(max) tilt(max) | fit err")
    for (p,k,b),c in sorted(T.items()):
        if p!=pol or len(c)<4: continue
        g=lambda d,s,f: c[(d,s)][f]
        back=lambda d: g(d,6,'yaw_end')-g(d,6,'yaw_walk')
        err=max(abs(g('R',2,'yaw_walk')-tgt['R2']),abs(g('R',6,'yaw_walk')-tgt['R6']),abs(g('L',2,'yaw_walk')-tgt['L2']),abs(g('L',6,'yaw_walk')-tgt['L6']))
        fell=[x for x in c if c[x]['fell'] is not None]
        print(f"   {k:.3f} {b:.3f} | {g('R',2,'yaw_walk'):5.0f} {g('R',6,'yaw_walk'):5.0f} {back('R'):+5.0f} | {g('L',2,'yaw_walk'):5.0f} {g('L',6,'yaw_walk'):5.0f} {back('L'):+5.0f} | {len(fell)}   {max(c[x]['jumps'] for x in c):3d}  {max(c[x]['tilt'] for x in c):5.1f} | {err:5.0f}")
