from setuptools import find_packages, setup

package_name = 'cram_my_beginner_tutorial'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yohannes Tadesse',
    maintainer_email='yohatad000@gmail.com',
    description='CRAM beginner tutorial on turtlesim, ported from Common Lisp to Python (ROS 2 Jazzy)',
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'turtle_tutorial = cram_my_beginner_tutorial.turtle_tutorial:main',
        ],
    },
)
