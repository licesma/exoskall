from coverage_ind import *
from robot_tri import Robot
p=pickle.loads((work/'results/yam-claim.pkl').read_bytes());a=setup(p)
r=Robot('/tmp/exo535_yam_meshes_dl',a)
q=list(map(math.radians,(-77.155,136.863,4.917,13.4,-14.639,-6.728)))
print('known q',a.clear(q),r.collides(q),r.last_pair)
