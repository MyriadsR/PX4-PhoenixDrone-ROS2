from pyulog import ULog
import sys, numpy as np
for name in sys.argv[1:]:
    u=ULog(name+'/flight.ulg',['vehicle_status','failsafe_flags','vehicle_control_mode','vehicle_land_detected'])
    v=u.get_dataset('vehicle_status').data
    t=v['timestamp'][np.argmax(v['arming_state']==2)]
    print(name,'t0', t)
    for ds in u.data_list:
        data=ds.data
        print(ds.name,len(data['timestamp']))
        for k,val in data.items():
            if k not in ('nav_state','failsafe','arming_state','flag_control_offboard_enabled','flag_control_allocation_enabled','landed') and (ds.name!='failsafe_flags' or not np.any(val) or k=='timestamp'):continue
            idx=np.r_[0,np.flatnonzero(np.diff(val))+1]
            print(k, list(zip(((data['timestamp'][idx].astype(float)-t)/1e6).round(3),val[idx]))[:7])
