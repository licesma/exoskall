from bench import obj, s, g
sp=obj('franka_panda')
jj,bc=g.parse_urdf(sp['urdf']); pos=g.joint_world_pose(sp['origin_at'],jj,bc)[0]
c={'A7':-1}
sl=s.end_slide_max(sp,jj,bc,c);f=s.seed_frames(sp,jj,bc,pos,signs=c,slides=sl)[0]
signs=s._signs_of(sp,jj,bc,f); st=s.joint_stops(sp,jj,s.spec_links(sp),signs)
end=s.end_link(sp,jj,bc,pos,f,signs,st);em=end['end_mount'];u=em['face_normal_world'];v=[r[2] for r in em['R']]
print('A7 slide',sl['A7'],'refused',end['refused'],'flange in module',end['tip_local'],'face normal.dot(flange z)',sum(a*b for a,b in zip(u,v)),'block z',end['mount_z'])
