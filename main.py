import sim
import matplotlib.pyplot as plt
import time
import cv2
import numpy as np
import math
import imutils
from pynput import keyboard
from scipy.spatial.transform import Rotation as R

from a_star import AStarPlanner
from d_star import Dstar
# from stanley_controller import State


def sensor_ir(idcam):
    if(activate == False):
        return
    _, resolution, image = sim.simxGetVisionSensorImage(
        clientID, idcam, 1, sim.simx_opmode_streaming)
    if(len(resolution) == 0):
        print("No sensor data {}".format(idcam))
        return None
    img = np.array(image, dtype=np.uint8)
    return np.mean(img)


def get_image(idcam):
    if(activate == False):
        return
    _, resolution, image = sim.simxGetVisionSensorImage(
        clientID, idcam, 0, sim.simx_opmode_streaming)
    if(len(resolution) == 0):
        print("No Front Cam")
        return None
    img = np.array(image, dtype=np.uint8)
    img.resize([resolution[0], resolution[1], 3])
    img = np.fliplr(img)
    img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    return img


def key_press(key):
    global statuskey
    statuskey = str(key)


def euler_to_rotVec(self, yaw, pitch, roll):
    # compute the rotation matrix
    Rmat = self.euler_to_rotMat(yaw, pitch, roll)

    theta = math.acos(((Rmat[0, 0] + Rmat[1, 1] + Rmat[2, 2]) - 1) / 2)
    sin_theta = math.sin(theta)
    if sin_theta == 0:
        rx, ry, rz = 0.0, 0.0, 0.0
    else:
        multi = 1 / (2 * math.sin(theta))
        rx = multi * (Rmat[2, 1] - Rmat[1, 2]) * theta
        ry = multi * (Rmat[0, 2] - Rmat[2, 0]) * theta
        rz = multi * (Rmat[1, 0] - Rmat[0, 1]) * theta
    return rx, ry, rz


def euler_to_rotMat(self, yaw, pitch, roll):
    Rz_yaw = np.array([
        [np.cos(yaw), -np.sin(yaw), 0],
        [np.sin(yaw),  np.cos(yaw), 0],
        [0,            0, 1]])
    Ry_pitch = np.array([
        [np.cos(pitch), 0, np.sin(pitch)],
        [0, 1,             0],
        [-np.sin(pitch), 0, np.cos(pitch)]])
    Rx_roll = np.array([
        [1,            0,             0],
        [0, np.cos(roll), -np.sin(roll)],
        [0, np.sin(roll),  np.cos(roll)]])
    # R = RzRyRx
    rotMat = np.dot(Rz_yaw, np.dot(Ry_pitch, Rx_roll))
    return rotMat


def rotate_vector(data, angle):
    # make rotation matrix
    theta = np.radians(angle)
    co = np.cos(theta)
    si = np.sin(theta)
    rotation_matrix = np.array(((co, -si), (si, co)))
    # rotate data vector
    rotated_vector = data.dot(rotation_matrix)
    # return index of elbow
    return rotated_vector


ip = "127.0.0.1"
port = 19999

dmax = 0.35  # sensor max distance
dmin = 0.2  # sensor min distance to object

# v = 0.6
# vL = v
# vR = v

enew = 0
eint = 0
eold = 0
v = 0.6

ku = 2.5
tu = 8.35

kp, ki, kd = 0.8*ku, 0.4*ku/tu, 0.66*ku*tu
vL = v
vR = v


print('Connecting')
sim.simxFinish(-1)
clientID = sim.simxStart(ip, port, True, True, 5000, 5)
activate = True
if(clientID == -1):
    print("Not connected")
    activate = False
print("Connected")
_, camLeft = sim.simxGetObjectHandle(
    clientID, "LeftSensor", sim.simx_opmode_oneshot_wait)
_, camMid = sim.simxGetObjectHandle(
    clientID, "MiddleSensor", sim.simx_opmode_oneshot_wait)
_, camRight = sim.simxGetObjectHandle(
    clientID, "RightSensor", sim.simx_opmode_oneshot_wait)
_, motorRight = sim.simxGetObjectHandle(
    clientID, "DynamicRightJoint", sim.simx_opmode_oneshot_wait)
_, motorLeft = sim.simxGetObjectHandle(
    clientID, "DynamicLeftJoint", sim.simx_opmode_oneshot_wait)
_, vsensor = sim.simxGetObjectHandle(
    clientID, "Vision_sensor", sim.simx_opmode_oneshot_wait)
_, ultra = sim.simxGetObjectHandle(
    clientID, "Proximity_sensor", sim.simx_opmode_oneshot_wait)
_, linetracer = sim.simxGetObjectHandle(
    clientID, "LineTracer", sim.simx_opmode_oneshot_wait)
_, hokuyo = sim.simxGetObjectHandle(
    clientID, "fastHokuyo", sim.simx_opmode_oneshot_wait)

_, laserF = sim.simxGetObjectHandle(
    clientID, "LaserFront", sim.simx_opmode_oneshot_wait)
_, laserB = sim.simxGetObjectHandle(
    clientID, "LaserBack", sim.simx_opmode_oneshot_wait)

_, start_obj = sim.simxGetObjectHandle(
    clientID, "Start_Obj", sim.simx_opmode_oneshot_wait)
print("start obj: ", start_obj)

_, end_obj= sim.simxGetObjectHandle(
    clientID, "End_Obj", sim.simx_opmode_oneshot_wait)
print("end obj: ", end_obj)



px = []
py = []

statuskey = ""


print('Camera Initializing')
imgL = sensor_ir(camLeft)
imgM = sensor_ir(camMid)
imgR = sensor_ir(camRight)

listener = keyboard.Listener(on_press=key_press)
listener.start()

time.sleep(1)

lidarmap = []



if(activate):
    print("begin")
    plt.close('all')
    plt.ion()
    # fig=plt.figure()
    
    # get start and end positions of path
    _, start_obj_pos = sim.simxGetObjectPosition(clientID, start_obj, -1, sim.simx_opmode_blocking)
    # print("start object position (x,y,z): ", start_obj_pos)
    _, end_obj_pos = sim.simxGetObjectPosition(clientID, end_obj, -1, sim.simx_opmode_blocking)
    # print("end object position: (x,y,z)", end_obj_pos)
    
    # get obstacle positions arg value 3 is for object positions. positions will be stored in float_data (x,y,z)
    _, obstacles_handles, _, obstacles_float_data, _ = sim.simxGetObjectGroupData(clientID, sim.sim_object_shape_type, 3, sim.simx_opmode_blocking)
    # print(f"obstacles_float_data: {obstacles_float_data}")
    
    # a* asks for get list of x positions and y positions
    obstacles_x_pos = []
    for i in range(0, len(obstacles_float_data), 3):
        obstacles_x_pos.append(obstacles_float_data[i])
    
    obstacles_y_pos= []
    for i in range(1, len(obstacles_float_data), 3):
        obstacles_y_pos.append(obstacles_float_data[i])
        
    a_star = AStarPlanner(obstacles_x_pos, obstacles_y_pos, 2.0, 1.0)
    rx, ry = a_star.planning(start_obj_pos[0], start_obj_pos[1], end_obj_pos[0], end_obj_pos[1])
    
    # this is working but unable to do multiple plots
    # plt.subplot(2,1,1)
    # plt.plot(obstacles_x_pos, obstacles_y_pos, ".k")
    # plt.plot(start_obj_pos[0], start_obj_pos[1], "og")
    # plt.plot(end_obj_pos[0], end_obj_pos[1], "xb")
    # plt.grid(True)
    # plt.axis("equal")
    # plt.plot(rx, ry, "-r")
    # plt.pause(0.001)
    # plt.show()




    while(1):
        # A star plot
        plt.subplot(2,2,1)
        plt.plot(obstacles_x_pos, obstacles_y_pos, ".k")
        plt.plot(start_obj_pos[0], start_obj_pos[1], "og")
        plt.plot(end_obj_pos[0], end_obj_pos[1], "xb")
        plt.grid(True)
        plt.axis("equal")
        plt.plot(rx, ry, "-r")
        
        ep, pos = sim.simxGetObjectPosition(
            clientID, hokuyo, -1, sim.simx_opmode_streaming)
        #ep,ang=sim.simxGetObjectOrientation(clientID,hokuyo,-1, sim.simx_opmode_streaming)

        ep, pos_dir = sim.simxGetObjectPosition(
            clientID, vsensor, -1, sim.simx_opmode_streaming)

        dr_x = pos_dir[0]-pos[0]
        dr_y = pos_dir[1]-pos[1]
        dangle = math.atan2(dr_y, dr_x)*180/np.pi
        print(dangle)

        px.append(pos[0])
        py.append(pos[1])
        if (px[0] == 0) and (py[0] == 0):
            px.pop(0)
            py.pop(0)
        data = sim.simxGetStringSignal(
            clientID, "measuredDataAtThisTime", sim.simx_opmode_streaming)

        if len(data) > 0:
            
            plt.subplot(2,2,4)
            # plt.clf()
            measuredData = sim.simxUnpackFloats(data[1])

            lx = np.array(measuredData[1::3])
            ly = np.array(measuredData[0::3])
            ldata = np.vstack((lx, ly)).T
            rotated_data = rotate_vector(ldata, dangle)+[pos[1], pos[0]]
            try:
                for r in rotated_data:
                    if r.tolist() not in lidarmap:
                        lidarmap.append(r.tolist())
                lmnp = np.array(lidarmap)
                plt.scatter(lmnp[:, 1], lmnp[:, 0], alpha=0.5, label="lidar")
            except:
                print("map not appended")

            
            plt.scatter(px, py, c="r", alpha=0.5, label="robot")
            plt.arrow(x=pos[0], y=pos[1], dx=dr_x, dy=dr_y, width=.005)
            plt.xlim([-3, 3])
            plt.ylim([-3, 3])

            plt.xlabel("X axis")
            plt.ylabel("Y axis")
            plt.title('Initial Lidar Map')
            plt.grid()
            plt.legend()

        # plt.grid()
        plt.show()
        plt.pause(0.0001)

        # try to move robot from start to end positions
        #sim.simxSetJointTargetPosition(clientID, motorRight, end_obj_pos, sim.simx_opmode_oneshot )
        #sim.simxSetJointTargetPosition(clientID, motorLeft, end_obj_pos, sim.simx_opmode_oneshot )
        
        wR = 0
        wL = 0
        
        
        if statuskey == "Key.esc":
            break
        elif statuskey == "Key.up":
            wR = 0.9
            wL = 0.9
        elif statuskey == "Key.left":
            wR = 0.25
            wL = -0.25
        elif statuskey == "Key.right":
            wR = -0.25
            wL = 0.25
        elif statuskey == "Key.down":
            wR = -0.9
            wL = -0.9
        elif statuskey == "Key.enter":
            wR = 0
            wL = 0
        statuskey = ""

        sim.simxSetJointTargetVelocity(
            clientID, motorRight, wR, sim.simx_opmode_oneshot)
        sim.simxSetJointTargetVelocity(
            clientID, motorLeft, wL, sim.simx_opmode_oneshot)

    sim.simxFinish(clientID)
