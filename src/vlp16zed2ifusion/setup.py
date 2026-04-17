from setuptools import find_packages, setup


package_name = 'vlp16zed2ifusion'


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/fusion_overlay_params.yaml']),
        ('share/' + package_name + '/rviz', ['rviz/fusion_visualization.rviz']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gvb',
    maintainer_email='gvb@local',
    description='Static TF and LiDAR-to-ZED image overlay for a VLP16 + ZED2i rig.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fusion_overlay_node = vlp16zed2ifusion.fusion_overlay_node:main',
        ],
    },
)
