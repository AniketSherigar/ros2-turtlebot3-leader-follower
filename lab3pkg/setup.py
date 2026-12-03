from setuptools import find_packages, setup

package_name = 'lab3pkg'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Aniket Anil Sherigar',
    maintainer_email='aniket.sherigar@users.noreply.github.com',
    description='ROS 2 Humble TurtleBot3 Burger leader-follower navigation using LiDAR JDA clustering and odometry breadcrumbs.',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'follower = lab3pkg.follower:main',
            'breadcrumb_follower = lab3pkg.breadcrumb_follower:main',
        ],
    },
)