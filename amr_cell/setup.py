from glob import glob

from setuptools import find_packages, setup

package_name = 'amr_cell'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'CELL_CONTRACT.md']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools', 'paho-mqtt>=1.6,<3'],
    zip_safe=True,
    maintainer='Omrover',
    maintainer_email='sanduich13@gmail.com',
    description='Celda con FactoryTalk Optix por MQTT (rutina mandada por Optix).',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'optix_bridge = amr_cell.optix_bridge:main',
        'optix_sim = amr_cell.optix_sim:main',
        'cell_teach = amr_cell.teach:main',
        'cell_monitor = amr_cell.monitor:main',
    ]},
)
