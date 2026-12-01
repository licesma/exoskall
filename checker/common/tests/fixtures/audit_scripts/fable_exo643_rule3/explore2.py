import sys; sys.path.insert(0, '/tmp/exo643_fable/scripts')
from h import *
import json
c = json.load(open(DEFAULT_CORPUS))
for e in c['arms']:
    k = e['key']
    try:
        a = stored_arm(k)
    except Exception as ex:
        print(k, 'LOAD ERR', ex); continue
    types = [a.urdf.joints[j]['type'] for j in e['arm_joints']]
    lims = [(a.urdf.joints[j]['lower'], a.urdf.joints[j]['upper']) for j in e['arm_joints']]
    odd = [(j, a.urdf.joints[j]['type'], a.urdf.joints[j]['lower']) for j in e['arm_joints'] if (a.urdf.joints[j]['type'] != 'continuous') == (a.urdf.joints[j]['lower'] is None) or a.urdf.joints[j]['type'] not in ('revolute','continuous')]
    try:
        r = judge(a)
        print('%-20s %-5s status=%-9s pass %s/%s codes=%s odd=%s' % (k, r.verdict, a.dump.get('status'), r.numbers['joints_passing'], r.numbers['joints_total'], sorted(set(r.codes)), odd))
        for j in r.information['joints']:
            if j['code'] not in (None, C.NO_STOP_LAST) or (j['contacts_deg'] and j['urdf_limits_deg'] and (j['contacts_measured_from_deg'] != (j['urdf_limits_deg'][0]+j['urdf_limits_deg'][1])/2.0)):
                print('     ', j['module'], j['joint'], j['urdf_limits_deg'], j['contacts_deg'], 'from', j['contacts_measured_from_deg'], j['code'], j['carrier_status'])
    except Exception as ex:
        import traceback; traceback.print_exc()
        print(k, 'CHECK ERR', type(ex).__name__, ex)
