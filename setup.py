from setuptools import find_packages, setup

package_name = 'astar_nav'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
    	('share/ament_index/resource_index/packages',
        	['resource/astar_nav']),
    	('share/astar_nav', ['package.xml']),
    	('share/astar_nav/launch', ['launch/demo.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
       		'map_server_simple = astar_nav.map_server_simple:main',
        	'astar_planner_node = astar_nav.astar_planner_node:main',
	        'path_follower_node = astar_nav.path_follower_node:main',
        ],
    },
)
