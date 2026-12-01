from print_probes import *
d,e,u=load('piper')
S.C_POSE_SAMPLES=64;S.C_POS_ROBOT_SAMPLES=16;S.C_DEVICE_SAMPLES=64;S.C_TASK_SAMPLES=0
for key in ['control','home','offgrid','foreign_plate_buried']:
 base=json.loads(Path(__file__).with_name(key+'.json').read_text());m=S.Model(base,u,e);r3=S.rule3(base,m,u); w=S.Workspace(m,u,e,r3).run()
 print(key,'C_pose_cf',w['C_pose_cf'], 'pass', w['C_pose_cf']>=.95,'CPU or wall',w['time_s'], flush=True)
