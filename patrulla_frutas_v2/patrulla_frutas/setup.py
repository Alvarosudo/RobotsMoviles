from glob import glob

from setuptools import find_packages, setup

package_name = 'patrulla_frutas'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robots Móviles - UA',
    maintainer_email='alumno@alu.ua.es',
    description='Patrulla de frutas con YOLO, YASMIN y py_trees_ros',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'detector_frutas = patrulla_frutas.detector_frutas:main',
            'detector_simulado = patrulla_frutas.detector_simulado:main',
            'fotografo = patrulla_frutas.fotografo:main',
            'pose_inicial = patrulla_frutas.pose_inicial:main',
            'fsm_yasmin = patrulla_frutas.fsm_yasmin:main',
            'bt_pytrees = patrulla_frutas.bt_pytrees:main',
        ],
    },
)
