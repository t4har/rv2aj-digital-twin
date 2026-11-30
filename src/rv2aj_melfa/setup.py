from glob import glob
from setuptools import setup

package_name = 'rv2aj_melfa'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/examples', glob('examples/*.mb4')),
        ('share/' + package_name + '/examples/themalaland', glob('examples/themalaland/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='t4har',
    maintainer_email='218482208+t4har@users.noreply.github.com',
    description='Check and play MELFA BASIC programs and position files on the RV-2AJ digital twin',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['melfa_run = rv2aj_melfa.runner:main',
                                      'workspace_map = rv2aj_melfa.workspace_map:main']},
)
