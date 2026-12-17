"""Synthetic closed-loop tests. No ROS, DDS or hardware."""
import bench as b
b.boxes=[]
for name,options in [('clear',{}),('stall',{'lost':True}),('sudden',{'obstacle':True}),('box',{})]:
    if name=='box':
        b.boxes=[(.515,-.10,.715,.10)]
    result=b.run(goal=1.4 if name=='box' else 1.,noise=.002 if name=="box" else 0.,**options)
    print('RESULT',name,result)
    if name=='clear':assert result['stop']=='scan_goal_estimate'
    if name=='stall':assert result['stop']=='motion_mismatch'
    if name=='sudden':assert result['stop']=='proximity_hard'
    if name=='box':assert result['stop']=='scan_goal_estimate'
