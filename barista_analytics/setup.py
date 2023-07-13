from setuptools import setup

package_name = 'barista_analytics'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='theconstruct',
    maintainer_email='roalgoal@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'create3_cpu_monitor_exe = barista_analytics.create3_cpu_monitor:main',
            'rpi_create3_action_bridge_exe = barista_analytics.rpi_create3_action_bridge:main'
        ],
    },
)
