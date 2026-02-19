from setuptools import find_packages, setup

package_name = 'usv_bridge_pkg_py'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jakob',
    maintainer_email='jakob.odenwald@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'bridge_prototype = usv_bridge_pkg_py.bridge_prototype:main',
            'ardu_bridge = usv_bridge_pkg_py.ardu_bridge:main',
        ],
    },
)
