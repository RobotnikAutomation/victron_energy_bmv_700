from glob import glob
from setuptools import find_packages, setup

package_name = 'victron_energy_bmv_700'
setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Raquel Julia, Jose Luis Galán Avilés',
    maintainer_email='rjulia@robotnik.es, jlgalan@robotnik.es',
    author='Raquel Julia, Jose Luis Galán Avilés',
    author_email='rjulia@robotnik.es, jlgalan@robotnik.es',
    description='Read Victron VE.Direct battery monitors in ROS 2',
    license='BSD-3-Clause',
    entry_points={'console_scripts': ['battery_monitor = victron_energy_bmv_700.node:main']},
)
