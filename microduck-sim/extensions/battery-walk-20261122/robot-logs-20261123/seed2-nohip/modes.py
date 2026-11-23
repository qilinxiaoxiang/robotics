import json,sys,time,math
prev=None
for l in open(sys.argv[1],'rb'):
    try:r=json.loads(l)
    except: continue
    c=r.get('cmd') or {}
    key=(r.get('mode'),c.get('mode'),round(float(c.get('vx') or 0),2),round(float(c.get('vtheta') or 0),2),bool(r.get('torque')))
    if key!=prev:
        gb=r.get('gb') or [0,0,-1]
        tl=math.degrees(math.atan2(math.hypot(gb[0],gb[1]),-gb[2])) if gb[2] else 90
        print(time.strftime('%H:%M:%S',time.localtime(r['t']))+'.%02d'%int((r['t']%1)*100),key,'tilt %.0f'%tl,'V',r.get('battery_dv'),'age %.2f'%(r.get('imu_age') or 0))
        prev=key
