import glob

from setuptools import setup

package_name = 'bag_scrubber_gui'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob.glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tomson784',
    maintainer_email='tomohitokawabe@gmail.com',
    description=(
        'ros2 bag play を子プロセスとして起動し、GUI スライダーで '
        'pause/resume/seek/set_rate を操作するツール'
    ),
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'bag_scrubber_gui = bag_scrubber_gui.bag_scrubber_gui:main',
        ],
    },
)
