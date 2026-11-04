import time, threading, json, rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import Float32
from custom_interfaces.action import Manipulate
rclpy.init(); n = Node('cancel_tester'); cli = ActionClient(n, Manipulate, 'manipulate')
states=[]; n.create_subscription(Float32,'/gripper/state',lambda m: states.append(m.data),10)
threading.Thread(target=rclpy.spin,args=(n,),daemon=True).start()
def goal(op,x,y,z,s,r=0.05):
    g=Manipulate.Goal(); g.operation=op; g.retract_dist=r; g.strength_percent=s
    g.target_pose.header.frame_id='base'; p=g.target_pose.pose
    p.position.x,p.position.y,p.position.z=x,y,z; p.orientation.x=1.0; p.orientation.w=0.0; return g
cli.wait_for_server()
def send(g):
    f=cli.send_goal_async(g)
    while not f.done(): time.sleep(0.02)
    return f.result()
# 1. cancel a PLACE mid-motion while holding at 70%
gh=send(goal(2,-0.30,-0.40,0.20,70.0)); time.sleep(4)
cf=gh.cancel_goal_async()
while not cf.done(): time.sleep(0.02)
rf=gh.get_result_async()
while not rf.done(): time.sleep(0.05)
r=rf.result(); time.sleep(1.5)
print(json.dumps(dict(test='cancel PLACE mid-move', status=r.status, success=r.result.success, msg=r.result.message, magnet_now=states[-1] if states else None)))
# 2. busy check: second goal while first running
gh1=send(goal(0,-0.40,-0.20,0.40,0.0,0.0)); time.sleep(0.5)
gh2=send(goal(0,-0.30,-0.30,0.40,0.0,0.0))
print(json.dumps(dict(test='second goal while busy', accepted=gh2.accepted)))
rf=gh1.get_result_async()
while not rf.done(): time.sleep(0.05)
print(json.dumps(dict(test='first goal after busy test', success=rf.result().result.success)))
rclpy.shutdown()
