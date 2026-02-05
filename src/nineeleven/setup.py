from setuptools import setup
import os
from glob import glob

package_name = 'nineeleven'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),


        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'),
         glob('urdf/*.urdf')),
    ],
     
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='reet',
    maintainer_email='reet@todo.todo',
    description='Depth camera based DWA navigation',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pythonnode = nineeleven.pythonnode:main',
            'pythonnodetwo = nineeleven.pythonnodetwo:main',
            'dwa = nineeleven.dwaish:main' ,
            'gogo= nineeleven.gogo:main'
        ],
    },
)

