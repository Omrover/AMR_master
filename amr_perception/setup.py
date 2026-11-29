from glob import glob

from setuptools import find_packages, setup

package_name = 'amr_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Omrover',
    maintainer_email='sanduich13@gmail.com',
    description='Calibración hand-eye, prueba PnP y object_localizer de la cámara eye-in-hand.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'handeye = amr_perception.handeye_node:main',
        'handeye_sequence = amr_perception.handeye_sequence:main',
        'object_localizer = amr_perception.object_localizer_node:main',
        'make_board = amr_perception.make_board:main',
    ]},
)
