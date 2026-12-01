"""Exact nonlinear joint coordinates; use directly without reapplying linear mimic."""
from pathlib import Path
import argparse,json,math
P=json.loads((Path(__file__).resolve().parents[1]/'snu_gom_description/config/belly_parameters.json').read_text(encoding='utf-8'))

def solve(travel):
    h=P['h0']+travel;dr=P['RC']-P['R'];d=math.hypot(dr,h)
    a=(P['AB']**2-P['BC']**2+d*d)/(2*d);off=math.sqrt(P['AB']**2-a*a)
    br=P['R']+a*dr/d-off*h/d;bx=a*h/d+off*dr/d
    rib=math.atan2(bx,br-P['R']);mint=math.atan2(h-bx,P['RC']-br)
    x=P['core_x']+travel;z=P['z0']+P['drive_offset_z'];dx=x-P['servo_x'];dz=z-P['servo_z'];distance=math.hypot(dx,dz)
    arg=(P['crank_radius']**2+distance**2-P['rod_length']**2)/(2*P['crank_radius']*distance)
    crank=math.atan2(dz,dx)+math.acos(arg)
    rod=math.atan2(z-P['servo_z']-P['crank_radius']*math.sin(crank),x-P['servo_x']-P['crank_radius']*math.cos(crank))
    return rib,mint,crank,rod

def joint_states(travel_mm):
    if not 0<=travel_mm<=P['stroke']:raise ValueError('Travel outside the configured stroke')
    r,m,c,d=solve(travel_mm);r0,m0,c0,d0=solve(0)
    q={'belly_slider':travel_mm*.001,'belly_crank':c-c0,'belly_drive_rod':(d-c)-(d0-c0)}
    for i in range(1,P['count']+1):q[f'belly_rib_{i:02}']=r-r0;q[f'belly_link_{i:02}']=(m-r)-(m0-r0)
    return q

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--travel-mm',type=float,default=2.5);args=parser.parse_args()
    print(json.dumps(joint_states(args.travel_mm),indent=2))
