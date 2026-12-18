"""Offline test (no ROS, no Gazebo) of aruco_localizer: renders the panels of room_aruco.sdf
seen from random robot poses with a pinhole camera (width W, default 640), detects the markers
and compares the estimated pose with the true one. Usage (from the repository root): W=960 python3 tools/test_aruco_offline.py"""
import os
import sys, types, math, re, xml.etree.ElementTree as ET
import numpy as np, cv2, yaml
for m in ['rclpy','rclpy.node','rclpy.qos','rclpy.time','ament_index_python','ament_index_python.packages',
          'geometry_msgs','geometry_msgs.msg','sensor_msgs','sensor_msgs.msg','tf2_ros']:
    mod = types.ModuleType(m); sys.modules[m] = mod
sys.modules['rclpy.node'].Node = object
for n in ['DurabilityPolicy','QoSProfile','ReliabilityPolicy','qos_profile_sensor_data']: setattr(sys.modules['rclpy.qos'], n, None)
sys.modules['rclpy.time'].Time=None; sys.modules['ament_index_python.packages'].get_package_share_directory=None
sys.modules['geometry_msgs.msg'].PoseWithCovarianceStamped=None
sys.modules['sensor_msgs.msg'].CameraInfo=None; sys.modules['sensor_msgs.msg'].Image=None
sys.modules['tf2_ros'].Buffer=None; sys.modules['tf2_ros'].TransformListener=None
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))) + '/'  # repository root
sys.path.insert(0, ROOT + 'robot_localizer')
import aruco_localizer as A

D = os.path.dirname(os.path.abspath(__file__)) + '/'
cfg = yaml.safe_load(open(ROOT+'config/aruco_markers.yaml'))
markers = {int(k): A.marker_in_map(*v) for k,v in cfg['markers'].items()}
import os; W=int(os.environ.get("W",640)); H=W*3//4; hfov=1.047
f = W/(2*math.tan(hfov/2)); K = np.array([[f,0,W/2],[0,f,H/2],[0,0,1.]]); Dd=np.zeros(5)
# URDF: camera_rgb_optical_frame in base_footprint
R_opt = np.array([[0,0,1],[-1,0,0],[0,-1,0]],float)  # columns: optical x,y,z in base
T_base_cam = A.transform(R_opt, (0.069,-0.047,0.117))

def pose_mat(s):
    v=[float(a) for a in s.split()]; R=A.rot_z(v[5]); return A.transform(R, v[:3])
quads=[]
root=ET.parse(ROOT+'worlds/room_aruco.sdf').getroot()
for mdl in root.iter('model'):
    if not mdl.get('name').startswith('aruco'): continue
    Tm=pose_mat(mdl.find('pose').text)
    for vis in mdl.iter('visual'):
        p=vis.find('pose'); Tv=pose_mat(p.text) if p is not None else np.eye(4)
        sx,sy,sz=[float(a) for a in vis.find('.//size').text.split()]
        col = 255 if vis.get('name')=='white' else 0
        pts=[(sx/2,a*sy/2,b*sz/2,1) for a,b in [(-1,-1),(1,-1),(1,1),(-1,1)]]
        quads.append((col,[(Tm@Tv@np.array(q))[:3] for q in pts],Tm[:3,3]))

def render(x,y,yaw):
    T_map_cam = A.transform(A.rot_z(yaw),(x,y,0)) @ T_base_cam
    Tinv=np.linalg.inv(T_map_cam)
    img=np.full((H,W),110,np.uint8)
    # draw far first: sort by depth
    items=[]
    for col,pts,mc in quads:
        pc=[(Tinv@np.append(p,1))[:3] for p in pts]
        if min(p[2] for p in pc)<0.05: continue
        uv=np.array([[f*p[0]/p[2]+W/2, f*p[1]/p[2]+H/2] for p in pc])
        items.append((np.linalg.norm((Tinv@np.append(mc,1))[:3]), col, uv))
    items.sort(key=lambda t:(-t[0], -t[1]))  # far first, white before black
    for _,col,uv in items:
        cv2.fillPoly(img,[np.round(uv*16).astype(np.int32)],int(col),lineType=cv2.LINE_AA,shift=4)
    return img

det=A.make_detector('DICT_4X4_50')
rng=np.random.default_rng(1)
rej=[]; errs=[]; nodet=0; wrong=0
for trial in range(1000):
    x,y=rng.uniform(-2.6,2.6,2); yaw=rng.uniform(-math.pi,math.pi)
    img=render(x,y,yaw)
    corners,ids=det(img)
    if ids is None: nodet+=1; continue
    for c,mid in zip(corners,ids.ravel()):
        if int(mid) not in markers: wrong+=1; continue
        (ex,ey,eyaw),rms,dist=A.estimate_robot_pose(c.reshape(4,2),cfg['marker_length'],K,Dd,markers[int(mid)],T_base_cam)
        if rms>float(os.environ.get("RMS",1.5)) or dist>float(os.environ.get("MAXD",6)): rej.append(rms); continue
        errs.append((dist, math.hypot(ex-x,ey-y), abs(A.angle_diff(eyaw,yaw))))
e=np.array(errs)
print('rejected',len(rej)); print('trials 1000, no marker seen:',nodet,' unknown ids:',wrong,' estimates:',len(e))
for lo,hi in [(0,2),(2,4),(4,6)]:
    s=e[(e[:,0]>=lo)&(e[:,0]<hi)]
    if len(s): print(f'dist {lo}-{hi} m: n={len(s)} pos err mean {s[:,1].mean():.3f} max {s[:,1].max():.3f}  yaw mean {np.degrees(s[:,2]).mean():.1f} max {np.degrees(s[:,2]).max():.1f}')
cv2.imwrite('/tmp/t/sample.png', render(-1.0,-1.0,math.radians(45)))

# detection rate as a function of distance (marker in the centre of the image)
print('--- marker ahead, robot looking at it from distance d along the diagonal and 30 deg to the side')
for d in [1,2,3,4,5,6,7,8]:
  for side in [0, 30]:
    mx,my=cfg['markers'][0][:2]; n=cfg['markers'][0][3]
    a=n+math.radians(side); x=mx+d*math.cos(a); y=my+d*math.sin(a)
    if abs(x)>2.65 or abs(y)>2.65: continue
    yaw=math.atan2(my-y,mx-x)
    c,ids=det(render(x,y,yaw))
    res='NO'
    if ids is not None and len(ids):
        (ex,ey,eyaw),rms,dist=A.estimate_robot_pose(c[0].reshape(4,2),cfg['marker_length'],K,Dd,markers[int(ids.ravel()[0])],T_base_cam)
        res=f'id {ids.ravel()[0]} err {math.hypot(ex-x,ey-y):.2f} m yaw {math.degrees(A.angle_diff(eyaw,yaw)):.1f} rms {rms:.2f}px'
    print(f'd={d} side {side}: {res}')
