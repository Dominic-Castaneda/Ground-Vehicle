from setuptools import setup

name = 'ground_vehicle_route'
setup(
    name=name, version='1.0.0', packages=[name],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + name]),
                ('share/' + name, ['package.xml']), ('share/' + name + '/config', ['config/vehicle.yaml'])],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Dominic Castaneda', maintainer_email='maintainer@example.com',
    description='Teach-and-repeat route following with lidar obstacle handling.', license='All rights reserved',
    entry_points={'console_scripts': [
        'base_driver = ground_vehicle_route.base_driver:main',
        'localizer = ground_vehicle_route.localizer:main',
        'route_node = ground_vehicle_route.route_node:main']})
