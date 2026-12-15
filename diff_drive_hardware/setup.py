from setuptools import find_packages, setup

package_name = 'diff_drive_hardware'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),

        ('share/' + package_name,
            ['package.xml']),

        ('share/' + package_name + '/launch',
            ['launch/bringup.launch.py']),

        ('share/' + package_name + '/config',
            ['config/diff_drive_controller.yaml']),
    ],

    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kamal',
    maintainer_email='ka9865490@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'arduino_interface = diff_drive_hardware.arduino_interface:main',
            'twist_converter = diff_drive_hardware.twist_converter:main',


        ],
    },
)
