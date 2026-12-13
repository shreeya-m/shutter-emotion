from glob import glob

from setuptools import setup

package_name = 'shutter_emotion'

setup(
    name=package_name,
    version='0.1.0',
    packages=['behavior', 'perception'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/models', glob('models/*.pth')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='shutter-emotion team',
    maintainer_email='noreply@example.com',
    description='Shutter mirrors human affect with 9 scripted behaviors.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'fake_affect = behavior.fake_affect:main',
            'behavior_controller = behavior.behavior_controller:main',
            'wait_for_controllers = behavior.wait_for_controllers:main',
            'visual = perception.visual:main',
            'audio = perception.audio:main',
            'webcam_pub = perception.webcam_pub:main',
            'calibration = behavior.calibration:main',
        ],
    },
)
