from setuptools import find_packages, setup

package_name = 'lunar_rover_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='harish',
    maintainer_email='user@example.com',
    description='Rover safety nodes',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'tip_guard = lunar_rover_control.tip_guard:main',
    ]},
)
