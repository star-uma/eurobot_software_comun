from setuptools import find_packages, setup

package_name = 'eurobot_software_keyboard'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/keyboard.launch.py']),
        ('share/' + package_name + '/config', ['config/keyboard_teleop.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Equipo',
    maintainer_email='tu@email.com',
    description='Paquete de control por mando teclado para Eurobot 2027',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'keyboard_teleop_node = eurobot_software_keyboard.keyboard_teleop:main',
            'suction_controller = eurobot_software_keyboard.suction_controller:main'
        ],
    },
)