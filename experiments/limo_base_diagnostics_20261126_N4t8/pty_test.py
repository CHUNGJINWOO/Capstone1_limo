"""Isolated PTY only; never connects a physical serial device or publishes velocity."""
import os, pty, sys, time, signal, subprocess, tempfile
from pathlib import Path
import rclpy
from limo_msgs.msg import LimoStatus
assert os.environ['ROS_DOMAIN_ID'] == '231' and os.environ['ROS_LOCALHOST_ONLY'] == '1'
root=Path(__file__).resolve().parent
binary=Path(sys.argv[1]).resolve(); name=sys.argv[2]; mode=sys.argv[3]
master, slave=pty.openpty(); target=Path(os.ttyname(slave)); assert str(target).startswith('/dev/pts/')
dir=Path(tempfile.mkdtemp(prefix='limo_pty_n4t8_')); link=dir/'tty_fixture'; link.symlink_to(target); port='pts/../..'+str(link)
assert (Path('/dev')/port).resolve()==target
os.environ['ROS_LOG_DIR']=str(dir)
rclpy.init(); node=rclpy.create_node('limo_isolated_diag_n4t8'); statuses=[]
node.create_subscription(LimoStatus,'/limo_status',lambda m: statuses.append((m.header.stamp.sec,m.header.stamp.nanosec,time.time())),20)
def frame():
 data=bytes([0,1,0,107,0,0,0,0]); return bytes([0x55,0x0e])+bytes.fromhex('0211')+data+bytes([0,sum(data)%256])
with (root/(name+'_'+mode+'.log')).open('x') as log:
 driver=subprocess.Popen([str(binary),'--ros-args','-p',f'port_name:={port}','-r','/cmd_vel:=/n4t8_no_velocity_writer'],stdout=log,stderr=log)
 try:
  end=time.monotonic()+3.0
  while time.monotonic()<end:
   if mode=='stream': os.write(master,frame())
   rclpy.spin_once(node,timeout_sec=.03)
  if mode=='disconnected': os.close(master); master=None; time.sleep(.3)
  t=time.monotonic(); driver.send_signal(signal.SIGINT)
  try: code=driver.wait(timeout=4); timedout=False
  except subprocess.TimeoutExpired: driver.kill(); code=driver.wait(); timedout=True
  result=f'{name} mode={mode} exit={code} timeout={timedout} elapsed={time.monotonic()-t:.3f} samples={len(statuses)}'
  if statuses:
   sec,nsec,wall=statuses[-1]; result+=f' stamp_sec={sec} stamp_nanosec={nsec} wall={wall:.3f} age={wall-(sec+nsec/1e9):.3f}'
  print(result,flush=True)
 finally:
  if driver.poll() is None: driver.kill(); driver.wait()
  node.destroy_node(); rclpy.shutdown()
  if master is not None: os.close(master)
  os.close(slave)
