"""Independent planar geometry; angles in radians, distances in metres."""
import math
import numpy as np

def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))

def rotation(a):
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])

def relative(start, end):
    d = rotation(-start[2]) @ (np.asarray(end[:2])-start[:2])
    return np.array([*d, wrap(end[2]-start[2])])

def integrate(p, v, w, t):
    x,y,a = p
    if abs(w)<1e-10:
        return np.array([x+v*t*math.cos(a),y+v*t*math.sin(a),a])
    b=a+w*t
    return np.array([x+v/w*(math.sin(b)-math.sin(a)),y+v/w*(math.cos(a)-math.cos(b)),b])

def mean_pose(poses):
    p=np.asarray(poses,float)
    return np.array([*p[:,:2].mean(axis=0), math.atan2(np.sin(p[:,2]).mean(),np.cos(p[:,2]).mean())])

def marker_pose(corners, front='top', offset=(0.,0.)):
    """World-plane corners in canonical ArUco order TL, TR, BR, BL.
    offset: marker centre relative to axle midpoint, expressed in robot axes.
    """
    p=np.asarray(corners,float).reshape(4,2)
    edges={'top':(0,1),'right':(1,2),'bottom':(2,3),'left':(3,0)}
    i,j=edges[front]
    centre=p.mean(axis=0)
    forward=(p[i]+p[j])/2-centre
    yaw=math.atan2(forward[1],forward[0])
    axle=centre-rotation(yaw)@np.asarray(offset)
    return np.array([*axle,yaw])

def plans(distance, speed, omega):
    f=(speed,0.,distance/speed); b=(-speed,0.,distance/speed)
    l=(0.,omega,math.pi/2/omega); r=(0.,-omega,math.pi/2/omega)
    return {'stationary':[(0.,0.,3.)], 'forward':[f], 'reverse':[b],
            'left90':[l], 'right90':[r], 'left360':[(0.,omega,2*math.pi/omega)],
            'right360':[(0.,-omega,2*math.pi/omega)], 'out_back':[f,b],
            'square_left':[f,l]*4, 'square_right':[f,r]*4,
            'arc_left':[(speed,omega,math.pi/2/omega)],
            'arc_right':[(speed,-omega,math.pi/2/omega)]}
