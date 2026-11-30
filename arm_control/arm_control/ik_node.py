import rclpy
from rclpy.node import Node

from rosbot_msgs.msg import ArmPosition, ObjectPosition
from rosbot_msgs.srv import IK
 
import numpy as np

##  Joint Links ##
# l0 refers to the height of the arm base wrt base_link
l0 = 0.05 + 0.0654868 + 0.0338648 + 0.0772047
l1 = 0.130
l2 = 0.130
l3 = 0.055
tool_link = 0.117

lengths = [l0, l1, l2, l3+tool_link, 0]


arm_ids = [1, 2, 3, 4, 5]

# Only joint 2 is limited to protect the screen
min_pulses = [0, 125, 0, 0, 0]
max_pulses = [1000, 775, 1000, 1000, 1000]
min_angles = [-120, -90, -120, -120, -120]
max_angles = [120, 66, 120, 120, 120]

# Direction of each servo relative to the IK angles (joints 1-4).
# If a joint moves the opposite way on the robot, flip its sign to -1.
joint_signs = [1, 1, 1, 1]



# All joints operate in the range -120 to 120 with a pulse width range of 0 to 1000

def angle_to_pulse(angle):
    
    pulse = [0, 0, 0, 0]
   
    for i in range(len(angle)):
        print(angle[i])
        pulse[i] = abs(int((((180.0/np.pi) * (angle[i]) - max_angles[i]) / (min_angles[i] - max_angles[i]) * (min_pulses[i] - max_pulses[i])) + max_pulses[i]))
    
    print(pulse)
    return pulse

def pulse_to_angle(pulse):
    # TODO
    
    
    
    return pulse

class IKNode(Node):
    def __init__(self):
        super().__init__('ik_node')
        
        self.subscription = self.create_subscription(
        ObjectPosition,
        'position_topic',
        self.listener_callback,
        10
        )
        
        self.publisher = self.create_publisher(
        ArmPosition,
        'angle_topic',
        10
        )

        self.ik_service = self.create_service(IK, 'ik_service', self.ik_service_callback)

    def ik_service_callback(self, request, response):
        p = request.position
        angle = self.ik_calc(p.x, p.y, p.z, p.phi, p.psi)
        if angle is None:
            response.success = False
            return response

        pulse = angle_to_pulse(angle)
        response.position.pos1 = pulse[0]
        response.position.pos2 = pulse[1]
        response.position.pos3 = pulse[2]
        response.position.pos4 = pulse[3]
        response.position.pos5 = 500
        response.position.pos10 = 500
        response.success = True
        return response

    def listener_callback(self, msg):
    
        x = msg.x
        y = msg.y
        z = msg.z
        phi = msg.phi
        psi = msg.psi
        
        angle = self.ik_calc(x, y, z, phi, psi)
        if angle is None:
            return

        pulse = angle_to_pulse(angle)
    
        msg_out = ArmPosition()
        msg_out.pos1 = pulse[0]
        msg_out.pos2 = pulse[1]
        msg_out.pos3 = pulse[2]
        msg_out.pos4 = pulse[3]
        msg_out.pos5 = 500;
        msg_out.pos10 = 500;
    	
        self.publisher.publish(msg_out)
    # TODO: Write inverse kinematics node
    
    def ik_calc(self, x, y, z, phi, psi):
        # phi, psi describe the object's orientation, not the gripper's.
        # The gripper always points straight down (pitch = -90 deg).
        p = -np.pi/2.0
        L = lengths[3]

        base = np.arctan2(y, x)
        r = np.hypot(x, y)

        # Wrist centre relative to the shoulder (tool hangs straight down from it)
        rw = r
        zw = z - l0 + L

        # Law of cosines for the elbow
        c = (rw**2 + zw**2 - l1**2 - l2**2) / (2.0 * l1 * l2)
        if abs(c) > 1.0:
            self.get_logger().warn(f'Target ({x}, {y}, {z}) is out of reach')
            return None

        t2 = -np.arccos(c)  # elbow-up solution
        t1 = np.arctan2(zw, rw) - np.arctan2(l2 * np.sin(t2), l1 + l2 * np.cos(t2))
        t3 = p - t1 - t2

        # Convert to servo frame: 0 rad = link straight up / in line with the previous link
        angle = [base, t1 - np.pi/2.0, t2, t3]
        return [joint_signs[i] * angle[i] for i in range(len(angle))]
    	

def main():
    rclpy.init()
    ik_node = IKNode()
    rclpy.spin(ik_node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
