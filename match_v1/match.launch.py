"""Official-layout scene: red TR (robot1) and red BR (robot2), all blocks per Rulebook V1.1."""
import os,sys,tempfile
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription,OpaqueFunction,RegisterEventHandler,SetEnvironmentVariable,TimerAction
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT))
MODELS=(ROOT/'../match_v2/src/robocon2027_competition_simulator/models').resolve()      # the field is shared with version 2
import field as F
CTRL=['joint_state_broadcaster','diff_drive_controller','lift_position_controller','gripper_position_controller','gripper_slide_controller','pad_controller','upper_controller']

def block(name,x,y,z,size,mass,yaw=0.,halves=False):
    i=mass*size**2/6;vis=''
    mat=lambda c:f'<material><ambient>{c}</ambient><diffuse>{c}</diffuse></material>'
    if halves:
        for k,sx,c in (('r',size/4,'0.9 0.02 0.02 1'),('b',-size/4,'0.02 0.05 0.9 1')):vis+=f'<visual name="{k}"><pose>{sx} 0 0 0 0 0</pose><geometry><box><size>{size/2} {size} {size}</size></box></geometry>{mat(c)}</visual>'
    else:vis=f'<visual name="v"><geometry><box><size>{size} {size} {size}</size></box></geometry>{mat("0.75 0.04 0.04 1")}</visual>'
    return f'''<model name="{name}"><pose>{x} {y} {z} 0 0 {yaw}</pose><link name="block"><inertial><mass>{mass}</mass><inertia><ixx>{i}</ixx><iyy>{i}</iyy><izz>{i}</izz></inertia></inertial>
    <collision name="c"><geometry><box><size>{size} {size} {size}</size></box></geometry><surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction></surface></collision>{vis}</link></model>'''

def world():
    s=(ROOT/'world/robocon2027_arena.sdf').read_text();m=''
    for i,(x,y) in enumerate(F.COLUMNS):
        if i==0 and F.SKY5:x,y=-2.72,-2.72
        for k in (0,1):m+=block(f'earth_{2*i+k+1:02d}',x,y,F.level_z((x,y))+F.E*(k+.5)+.001*(k+1),F.E,.6)
    for i,(x,y,side) in enumerate(F.SKY):m+=block(f'sky_{i+1:02d}',x,y,F.level_z((x,y))+F.S/2+.001,F.S,.22,F.RED_YAW[side],True)
    for n,pose,fov in (('wide','-9.0 -1.0 6.2 0 0.62 0.08','0.95'),('l1','-5.6 -4.6 3.2 0 0.62 0.72','0.95')):
        m+=f'<model name="cam_{n}"><static>true</static><pose>{pose}</pose><link name="l"><sensor name="c" type="camera"><topic>/match/cam_{n}</topic><always_on>true</always_on><update_rate>10</update_rate><camera><horizontal_fov>{fov}</horizontal_fov><image><width>960</width><height>540</height><format>R8G8B8</format></image><clip><near>0.1</near><far>30</far></clip></camera></sensor></link></model>'
    s=s.replace('</physics>',os.environ.get('MATCH_DART','')+'</physics>').replace('<max_step_size>0.01','<max_step_size>'+os.environ.get('MATCH_STEP','0.01')).replace('<real_time_update_rate>100<','<real_time_update_rate>%d<'%round(1/float(os.environ.get('MATCH_STEP','0.01'))))
    s=s.replace('<real_time_factor>1<','<real_time_factor>%s<'%os.environ.get('SPEED','1'))
    f=Path(tempfile.mkdtemp(prefix='robocon_match_'))/'world.sdf';f.write_text(s.replace('</world>',m+'</world>'));return str(f)

def robot(ns,pose,color):
    cf=Path(tempfile.mkdtemp(prefix='robocon_ctrl_'))/f'{ns}.yaml'
    t=(ROOT/'config/controllers.yaml').read_text().replace('robot1',ns)
    t=t.replace('    gripper_slide_controller: {','    pad_controller: {type: forward_command_controller/ForwardCommandController}\n    upper_controller: {type: forward_command_controller/ForwardCommandController}\n    gripper_slide_controller: {',1)
    cf.write_text(t+f'\n"/{ns}/pad_controller":\n  ros__parameters:\n    joints: [{ns}/left_pad_joint, {ns}/right_pad_joint]\n    interface_name: position\n"/{ns}/upper_controller":\n  ros__parameters:\n    joints: [{ns}/left_upper_joint, {ns}/right_upper_joint]\n    interface_name: position\n')
    urdf=xacro.process_file(str(ROOT/'urdf/robot_4wheel.urdf.xacro'),mappings={'prefix':ns+'/','robot_ns':ns,'robot_color':color,'controllers_file':str(cf),'enable_rgbd':'true'}).toxml()
    rsp=Node(package='robot_state_publisher',executable='robot_state_publisher',namespace=ns,parameters=[{'robot_description':ParameterValue(urdf,value_type=str),'use_sim_time':True}],remappings=[('/tf','tf'),('/tf_static','tf_static')])
    x,y,yaw=pose;spawn=Node(package='ros_gz_sim',executable='create',arguments=['-name',ns,'-topic',f'/{ns}/robot_description','-x',str(x),'-y',str(y),'-z',str(F.level_z(pose)),'-Y',str(yaw)],output='screen')
    bridge=Node(package='ros_gz_bridge',executable='parameter_bridge',name=ns+'_bridge',arguments=[f'/{ns}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',f'/{ns}/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',f'/{ns}/rgbd/image@sensor_msgs/msg/Image[gz.msgs.Image'])
    ctl=Node(package='controller_manager',executable='spawner',namespace=ns,arguments=[*CTRL,'--controller-manager',f'/{ns}/controller_manager','--param-file',str(cf),'--controller-manager-timeout','120'],output='screen')
    return [rsp,bridge,TimerAction(period=3.,actions=[spawn]),RegisterEventHandler(OnProcessExit(target_action=spawn,on_exit=[TimerAction(period=1.,actions=[ctl])]))]

def setup(ctx):
    res=str(MODELS)
    head='-s --headless-rendering ' if LaunchConfiguration('headless').perform(ctx)=='true' else ''
    gz=IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'),'launch','gz_sim.launch.py')),launch_arguments={'gz_args':f'-r -v 2 {head}{world()}'}.items())
    br=Node(package='ros_gz_bridge',executable='parameter_bridge',name='world_bridge',arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock','/match/cam_wide@sensor_msgs/msg/Image[gz.msgs.Image','/match/cam_l1@sensor_msgs/msg/Image[gz.msgs.Image'])
    return [SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',res+':'+os.environ.get('GZ_SIM_RESOURCE_PATH','')),gz,br,*robot('robot1',F.TR_START,'red'),*robot('robot2',F.BR_START,'red')]

def generate_launch_description():return LaunchDescription([DeclareLaunchArgument('headless',default_value='false'),OpaqueFunction(function=setup)])
