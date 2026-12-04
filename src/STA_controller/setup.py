from glob import glob
from setuptools import setup

setup(
    name='sta_controller', version='0.1.0', packages=['sta_controller'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/sta_controller']),
        ('share/sta_controller', ['package.xml', 'README.md']),
        ('share/sta_controller/launch', glob('launch/*.launch.py')),
        ('share/sta_controller/config', glob('config/*.yaml')),
        ('share/sta_controller/scripts', glob('scripts/*.py')),
        ('share/sta_controller/plot_tools', [
            '../../plot_tools/plot_tracking.py', '../../plot_tools/experiment_report.py',
            '../../plot_tools/export_results.py']),
    ],
    install_requires=['setuptools'], zip_safe=True,
    package_data={'sta_controller': ['jet_mesh_sampler.cpp']},
    maintainer='uhreed', maintainer_email='ureedhussain214@gmail.com',
    description='Super-twisting unicycle trajectory tracking', license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'sta_controller = sta_controller.turtlebot3_controller:main',
        'sta_phase2_controller = sta_controller.simulation_interfaces:controller_main',
        'sta_simulation_interfaces = sta_controller.simulation_interfaces:interfaces_main',
        'sta_experiments = sta_controller.experiments:main',
        'sta_blower = sta_controller.standalone_blower:main',
        'sta_gazebo_disturbance = sta_controller.gazebo_disturbance:main',
        'sta_makita_sweep = sta_controller.makita_sweep:main',
        'sta_hardware = sta_controller.hardware:main',
    ]},
)
