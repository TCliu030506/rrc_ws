from setuptools import find_packages, setup
from glob import glob

package_name = 'ur5_rtde_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='liutiancheng',
    maintainer_email='14011673+liu-tiancheng0506@user.noreply.gitee.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'ur5_rtde_control = ur5_rtde_control.ur5_rtde_control:main',
            'teleoperation_control = ur5_rtde_control.teleoperation_control:main',
            'teleoperation_control_ui = ur5_rtde_control.teleoperation_control_ui:main',
            'teleoperation_control_ui_pub = ur5_rtde_control.teleoperation_control_ui_pub:main',
            'teleoperation_control_ui_executor = ur5_rtde_control.teleoperation_control_ui_executor:main',
            'my_demo = ur5_rtde_control.my_demo:main',
            'io_demo = ur5_rtde_control.io_demo:main',
            'periodic_tool_io_demo = ur5_rtde_control.periodic_tool_io_demo:main',
            'periodic_tool_io_demo_urscript = ur5_rtde_control.periodic_tool_io_demo_urscript:main',
            'frequency_tool_do_trigger_node = ur5_rtde_control.frequency_tool_do_trigger_node:main',
            'omni_pub_test_node = ur5_rtde_control.omni_pub_test_node:main',
            'rtde_velocity_publisher_node = ur5_rtde_control.rtde_velocity_publisher_node:main',
            'rtde_servol_pose_controller_node = ur5_rtde_control.rtde_servol_pose_controller_node:main',
            'cooperative_servo = ur5_rtde_control.cooperative_servo:main',
            'rtde_servol_frame_pose_controller_node = ur5_rtde_control.rtde_servol_frame_pose_controller_node:main',
            'test_rtde_performance_node = ur5_rtde_control.test_rtde_performance_node:main',
            'tool_do_pose_trigger_node = ur5_rtde_control.tool_do_pose_trigger_node:main',
        ],
    },
)
