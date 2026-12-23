"""Never launch a base. Kill only supervisor children made by this fixture."""
import os, signal, time, json, subprocess
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from pathlib import Path
os.environ.update(ROS_DOMAIN_ID='103', ROS_LOCALHOST_ONLY='1')
import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from rclpy.qos import qos_profile_sensor_data

def test_chain(tmp_path):
    ns='/guard_trial_'+str(os.getpid())
    rclpy.init()
    n=rclpy.create_node('fixture',namespace=ns)
    laser=n.create_publisher(LaserScan,'scan',qos_profile_sensor_data)
    pub=n.create_publisher(Twist,'cmd_vel_nav',1)
    zero=Twist()
    move=Twist()
    move.linear.x,move.angular.z=.08,.1
    request=zero
    scan=LaserScan()
    scan.angle_increment,scan.range_min,scan.range_max=.01,.05,10.
    scan.ranges=[1.]
    events=[]
    start=time.monotonic()
    def log(key,*args):
        events.append([round(time.monotonic()-start,6),key,*args])
    def send():
        scan.header.stamp=n.get_clock().now().to_msg()
        laser.publish(scan)
        pub.publish(request)
        log('in',request.linear.x,request.angular.z)
    n.create_timer(.04,send)
    for key in ('guarded','observed'):
        n.create_subscription(Twist,key,lambda m,k=key:log(k,m.linear.x,m.angular.z),10)
    n.create_subscription(String,'guard_state',lambda m:log('state',m.data),10)
    arm=n.create_client(Trigger,'arm')
    def enable(ok):
        f=arm.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(n,f,timeout_sec=2)
        assert f.done() and f.result().success==ok
        log('arm',ok)
    def spin(dt):
        until=time.monotonic()+dt
        while time.monotonic()<until:
            rclpy.spin_once(n,timeout_sec=.005)
    def rows(key,since=-1):
        return [e for e in events if e[1]==key and e[0]>=since]
    def stable(key,pair):
        assert [e[2:] for e in rows(key)[-5:]]==[pair]*5,key
    processes=[]
    def launch(command,*remaps):
        proc=subprocess.Popen([*command,'--ros-args','-r','__ns:='+ns,*remaps])
        processes.append(proc)
        return proc
    def binary(pkg,exe):
        return str(Path(get_package_prefix(pkg))/'lib'/pkg/exe)
    def trigger(name):
        client=n.create_client(Trigger,name)
        assert client.wait_for_service(timeout_sec=3)
        f=client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(n,f,timeout_sec=2)
        assert f.done() and f.result().success
    def supervisor():
        return launch([binary('evi_safety_supervisor','supervisor')],
                      '-r','cmd_vel:=guarded')
    try:
        launch([binary('evi_velocity_arbiter','arbiter')])
        params=Path(get_package_share_directory('evi_output_guard'))/'config/guard.yaml'
        launch([binary('evi_output_guard','guard')],'-r','guard_output:=observed','--params-file',str(params))
        gate=supervisor()
        spin(3)
        assert not n.count_publishers('/cmd_vel') and not n.count_subscribers('/cmd_vel')
        assert n.count_subscribers(ns+'/observed')==1 and n.count_publishers(ns+'/guarded')==1
        stable('observed',[0.,0.])
        assert rows('state')[-1][2]=='LOCKED'
        trigger('evi/enable_nav')
        for trial in range(3):
            request=zero
            spin(.6)
            enable(True)
            request=move
            spin(.7)
            stable('guarded',[.08,.1])
            stable('observed',[.08,.1])
            log('kill',trial+1)
            killed=events[-1][0]
            gate.kill()
            assert gate.wait(timeout=2)==-signal.SIGKILL
            spin(.75)
            last=rows('guarded')[-1]
            assert last[2:]==[.08,.1]
            first=next(e[0] for e in rows('observed',killed) if e[2:]==[0.,0.])
            assert rows('state')[-1][2]=='LOST'
            assert first-killed<.30
            restarted = time.monotonic()-start
            gate=supervisor()
            # Discovery varies on the board. Require five new samples, never pre-crash history.
            deadline = time.monotonic()+5
            while time.monotonic()<deadline:
                spin(.05)
                fresh = rows('guarded', restarted)
                if [e[2:] for e in fresh[-5:]] == [[.08,.1]]*5:
                    break
            else:
                raise AssertionError(('restart did not converge', fresh[-5:]))
            print('five fresh samples after restart (s)', round(fresh[-1][0]-restarted,3),flush=True)
            stable('guarded',[.08,.1])
            enable(False)
            spin(.3)
            held=rows('observed',first)
            assert len(held)>70 and all(e[2:]==[0.,0.] for e in held)
            assert rows('state')[-1][2]=='LOST'
            print(trial+1,round(1000*(first-killed),1),round(1000*(first-last[0]),1),len(held),flush=True)
        request=zero
        spin(.5)
        enable(True)
        spin(.3)
        assert rows('state')[-1][2]=='ARMED'
        stable('observed',[0.,0.])
        request=move
        spin(.5)
        stable('observed',[.08,.1])
        trigger('disarm')
        spin(.4)
        stable('observed',[0.,0.])
        assert rows('state')[-1][2]=='LOCKED'
    finally:
        for p in reversed(processes):
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
                p.wait(timeout=4)
        (tmp_path/'loss_events.json').write_text(json.dumps(events))
        n.destroy_node()
        rclpy.try_shutdown()
