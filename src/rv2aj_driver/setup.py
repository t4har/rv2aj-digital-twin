from glob import glob
from setuptools import setup

package_name = 'rv2aj_driver'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='t4har',
    maintainer_email='218482208+t4har@users.noreply.github.com',
    description='Serial driver for the Mitsubishi RV-2AJ (CR1 controller) and a fake controller for testing',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'driver = rv2aj_driver.driver_node:main',
            'fake_cr1 = rv2aj_driver.fake_cr1:main',
        ],
    },
)
