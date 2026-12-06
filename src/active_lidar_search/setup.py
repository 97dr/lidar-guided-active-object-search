from setuptools import find_packages, setup

package = 'active_lidar_search'
setup(
    name=package,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package]),
        ('share/' + package, ['package.xml']),
        ('share/' + package + '/launch', ['launch/search.launch.py']),
        ('share/' + package + '/config', ['config/search.rviz', 'config/presentation.rviz',
                                         'config/presentation.config']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kecheng',
    maintainer_email='kecheng@users.noreply.github.com',
    description='Active LiDAR search for a known small cylindrical target.',
    license='UNLICENSED',
    entry_points={'console_scripts': [
        'search = active_lidar_search.node:main',
        'presentation_search = active_lidar_search.presentation:main',
        'demo = active_lidar_search.dashboard:main',
    ]},
)
