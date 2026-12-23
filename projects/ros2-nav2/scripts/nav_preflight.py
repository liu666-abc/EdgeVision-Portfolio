"""Static checks only. Never opens devices or starts ROS nodes."""
import argparse
import json
import math
import os
from pathlib import Path
import yaml
from map_preflight import check

BINS={'evi_velocity_arbiter':'arbiter','evi_safety_supervisor':'supervisor',
      'evi_output_guard':'guard','turn_on_wheeltec_robot':'wheeltec_robot_node'}
INPUT_ERRORS=(KeyError,TypeError,ValueError,AttributeError,OSError,yaml.YAMLError)


def limits(cfg,guard):
    errors=[]
    c=cfg['controller_server']['ros__parameters']
    p=cfg['planner_server']['ros__parameters']
    if c['controller_plugins']!=['FollowPath'] or p['planner_plugins']!=['GridBased']:
        return ['unsupported controller/planner list']
    ctrl=c['FollowPath']
    planner=p['GridBased']
    for field,limit,cap in [('vx_max','max_linear',.12),('wz_max','max_angular',.45)]:
        v,g=ctrl[field],guard[limit]
        if any(type(x) not in (int,float) or not math.isfinite(x) for x in (v,g)) or not 0<v<=g<=cap:
            errors.append(f'{field}={v} incompatible with {limit}={g}, cap={cap}')
    if ctrl['vx_min']!=0 or ctrl['vy_max']!=0:
        errors.append('require zero vx_min and vy_max')
    if ctrl['motion_model']!='Ackermann' or planner['motion_model_for_search']!='DUBIN':
        errors.append('forward-only chain requires Ackermann and DUBIN')
    r=ctrl['AckermannConstraints']['min_turning_r']
    if not 0<r<=planner['minimum_turning_radius']:
        errors.append('turning radius conflict')
    if not 1<=guard['period_ms']<guard['timeout_ms']<=1000:
        errors.append('invalid guard timer settings')
    return errors


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('map',type=Path)
    cli.add_argument('params',type=Path)
    cli.add_argument('base',type=Path)
    args=cli.parse_args()
    errors=[]
    report={'errors':errors,'scope':'static only'}
    try:
        report['map']=check(args.map,args.params)
        errors.extend(report['map']['errors'])
    except INPUT_ERRORS as exc:
        errors.append('map: '+str(exc))
    from ament_index_python.packages import get_package_prefix, PackageNotFoundError
    folders={}
    for pkg in [*BINS,'wheeltec_nav2','nav2_bringup']:
        try:
            prefix=Path(get_package_prefix(pkg))
            folders[pkg]=prefix/'share'/pkg
            if pkg in BINS:
                binary=prefix/'lib'/pkg/BINS[pkg]
                if not binary.is_file() or not os.access(binary,os.X_OK):
                    errors.append('missing executable '+str(binary))
            else:
                name='bringup_launch.py' if pkg=='wheeltec_nav2' else 'navigation_launch.py'
                if not (folders[pkg]/'launch'/name).is_file():
                    errors.append('missing '+name)
        except PackageNotFoundError:
            errors.append('missing package '+pkg)
    report['packages']={k:str(v) for k,v in folders.items()}
    guard=dict(max_linear=.12,max_angular=.45,period_ms=20,timeout_ms=150)
    try:
        if 'evi_output_guard' in folders:
            f=folders['evi_output_guard']/'config/guard.yaml'
            guard=yaml.safe_load(f.read_text())['/**']['ros__parameters']
        errors.extend(limits(yaml.safe_load(args.params.read_text()),guard))
    except INPUT_ERRORS as exc:
        errors.append('parameters: '+str(exc))
    lidar=Path('/dev/wheeltec_lidar')
    for path in (args.base,lidar):
        if not path.is_char_device() or not os.access(path,os.R_OK|os.W_OK):
            errors.append('missing or inaccessible device '+str(path))
    if args.base.resolve()==lidar.resolve():
        errors.append('base and lidar share a device')
    print(json.dumps(report))
    return int(bool(errors))


if __name__=='__main__':
    raise SystemExit(main())
